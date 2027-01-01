#include "wimble/physics/events.h"

#include "wimble/physics/sort.h"
#include "wimble/physics/world.h"

#include <bit>
#include <cmath>
#include <cstring>

namespace wimble::physics {

namespace {

constexpr u32 gather_grain = 128;
constexpr u32 gather_ahead = 8;
constexpr u32 fill_grain = 32;

constexpr f32 min_approach_speed = 0.5f;
constexpr f32 min_impact_energy = 0.05f;
constexpr f32 min_normal_force = 1.0f;
constexpr f32 min_slide_speed = 0.1f;
constexpr f32 min_rolling_speed = 0.3f;

f32 sign_of(f32 value) {
    return value < 0.0f ? -1.0f : 1.0f;
}

u32 pack_unit(f32 value) {
    const f32 scaled = value * 32767.0f;
    return static_cast<u32>(static_cast<i32>(scaled + 0.5f * sign_of(scaled)) + 32768);
}

f32 unpack_unit(u32 value) {
    return static_cast<f32>(static_cast<i32>(value) - 32768) / 32767.0f;
}

struct BodyMotion {
    Vec3 velocity{};
    Vec3 angular_velocity{};
};

BodyMotion motion_of(const BodyRecord& record, bool is_still) {
    return is_still ? BodyMotion{} : BodyMotion{record.velocity, record.angular_velocity};
}

Vec3 velocity_at(const BodyMotion& body, const Vec3& arm) {
    return body.velocity + cross(body.angular_velocity, arm);
}

Vec3 along_surface(const Vec3& velocity, const Vec3& normal) {
    return velocity - normal * dot(normal, velocity);
}

// The stronger is larger, on a tie the pair with the smaller number is larger.
u64 candidate_key(f32 strength, u32 pair) {
    return (static_cast<u64>(std::bit_cast<u32>(strength)) << 32) | (pair ^ 0xFFFFFFFFu);
}

// Brings the largest limit keys to the front, unordered; count must be larger than limit. Sorting all of them on one
// core would be several times this work: only the bucket the limit falls in is sorted.
void keep_strongest(u64* keys, u64* scratch, u32 count, u32 limit) {
    constexpr u32 shift = 52; // the sign of the strength (always 0), its exponent and the first three fraction bits
    u32 sizes[4096] = {};
    for (u32 i = 0; i < count; ++i) {
        ++sizes[keys[i] >> shift];
    }
    u32 border = 4095;
    u32 above = 0;
    while (above + sizes[border] < limit) {
        above += sizes[border];
        --border;
    }
    u32 kept = 0;
    u32 tied = 0;
    for (u32 i = 0; i < count; ++i) {
        const u64 key = keys[i];
        const u32 bucket = static_cast<u32>(key >> shift);
        if (bucket > border) {
            keys[kept++] = key;
        } else if (bucket == border) {
            scratch[tied++] = key;
        }
    }
    const u32 missing = limit - kept;
    sort_keys(scratch, keys + kept, tied, 0);
    std::memcpy(keys + kept, scratch + (tied - missing), missing * sizeof(u64));
}

} // namespace

// The unfolding of the octahedron.
u32 pack_direction(const Vec3& direction) {
    const f32 sum = std::abs(direction.x) + std::abs(direction.y) + std::abs(direction.z);
    if (!(sum > 0.0f)) {
        return pack_unit(0.0f) | (pack_unit(0.0f) << 16);
    }
    f32 x = direction.x / sum;
    f32 y = direction.y / sum;
    if (direction.z < 0.0f) {
        const f32 folded = (1.0f - std::abs(y)) * sign_of(x);
        y = (1.0f - std::abs(x)) * sign_of(y);
        x = folded;
    }
    return pack_unit(x) | (pack_unit(y) << 16);
}

Vec3 unpack_direction(u32 packed) {
    f32 x = unpack_unit(packed & 0xFFFF);
    f32 y = unpack_unit(packed >> 16);
    const f32 z = 1.0f - std::abs(x) - std::abs(y);
    if (z < 0.0f) {
        const f32 folded = (1.0f - std::abs(y)) * sign_of(x);
        y = (1.0f - std::abs(x)) * sign_of(y);
        x = folded;
    }
    const Vec3 direction{x, y, z};
    return direction * (1.0f / length(direction));
}

void World::init_events(u32 body_count) {
    impacts_ = require_array<ImpactEvent>(memory_, max_impact_events);
    for (u32 side = 0; side < 2; ++side) {
        frictions_[side] = require_array<FrictionEvent>(memory_, max_friction_events);
        friction_sources_[side] = require_array<FrictionSource>(memory_, max_friction_events);
    }
    impact_candidates_.keys = require_array<u64>(memory_, event_candidates);
    friction_candidates_.keys = require_array<u64>(memory_, event_candidates);
    event_scratch_ = require_array<u64>(memory_, event_candidates);
    lively_.init(memory_, body_count);
    friction_side_ = 0;
    previous_friction_count_ = 0;
    events_ = {};
}

void World::begin_events() {
    // The previous one's list stays: the duration of ongoing friction is read from there.
    friction_side_ ^= 1;
    previous_friction_count_ = events_.friction_count;
    events_ = {};
    events_.impacts = impacts_;
    events_.frictions = frictions_[friction_side_];
}

// After finish_bodies and before the trees: the memory of the groups is the workspace of the tree build.
void World::add_event_stages() {
    impact_candidates_.count.store(0, std::memory_order_relaxed);
    friction_candidates_.count.store(0, std::memory_order_relaxed);
    runner_.set_phase(phase_events);
    runner_.add(&World::stage<&World::gather_events>, this, contacts_.live_count(), gather_grain);
    runner_.set_phase(phase_event_lists);
    runner_.add(&World::stage<&World::select_events>, this, 1, 1);
}

bool World::measure_contact(const ContactPair& pair, ContactMeasure& result) const {
    if (pair.point_count == 0 || !(lively_.test(pair.body_a) || lively_.test(pair.body_b))) {
        return false;
    }
    // The reference solver's groups have the same layout.
    const auto* const batches = static_cast<const ContactBatch<f32x8>*>(batches_);
    u32 strongest = no_index;
    f32 most = 0.0f;
    f32 impulse = 0.0f;
    f32 friction = 0.0f;
    contacts_.for_each_manifold(pair, [&](u32 index) {
        const Manifold& surface = contacts_.manifold(index);
        if (surface.slot == no_index || surface.point_count == 0) {
            return;
        }
        const u32 place = ContactSet::slot_place(surface.slot);
        const ContactBatch<f32x8>& batch =
            batches[color_first_batch_[ContactSet::slot_color(surface.slot)] + place / 8];
        const f32 pushed = as_floats(batch.total_impulse)[place % 8];
        impulse += pushed;
        friction += std::sqrt(surface.friction_impulse[0] * surface.friction_impulse[0] +
                              surface.friction_impulse[1] * surface.friction_impulse[1]);
        if (pushed > most) {
            most = pushed;
            strongest = index;
        }
    });
    if (strongest == no_index) {
        return false;
    }

    const Manifold& surface = contacts_.manifold(strongest);
    f32 weight = 0.0f;
    u32 loaded = 0; // the point carrying the most load
    for (u32 i = 0; i < surface.point_count; ++i) {
        weight += surface.points[i].normal_impulse;
        loaded = surface.points[i].normal_impulse > surface.points[loaded].normal_impulse ? i : loaded;
    }
    // A bouncing body is no longer pushed in the last substep, then the points count as equal.
    const bool pressed = weight > 0.0f;
    weight = pressed ? weight : static_cast<f32>(surface.point_count);
    Vec3 local{};
    for (u32 i = 0; i < surface.point_count; ++i) {
        const ManifoldPoint& point = surface.points[i];
        local = local + point.anchor_a * ((pressed ? point.normal_impulse : 1.0f) / weight);
    }

    const BodyRecord& a = records()[pair.body_a];
    const BodyRecord& b = records()[pair.body_b];
    const Vec3 arm_a = rotate(a.rotation, local);
    const DVec3 position = a.position + arm_a;
    const Vec3 arm_b = to_vec3(position - b.position);
    const Vec3 normal = rotate(a.rotation, surface.normal);
    // The solver keeps a suspended body and one waiting for space to wake in place, and the velocity in the record is
    // stored for later.
    const auto stays = [this](u32 body) { return solver_index_[body] == 0 || bodies_[body].suspended; };
    const bool a_stays = stays(pair.body_a);
    const bool b_stays = stays(pair.body_b);
    const Vec3 before = velocity_at(motion_of(b, b_stays), arm_b) - velocity_at(motion_of(a, a_stays), arm_a);

    const BodyRecord* const after = records_[(current_ + 1) % 3];
    const BodyMotion a_after = motion_of(after[pair.body_a], a_stays);
    const BodyMotion b_after = motion_of(after[pair.body_b], b_stays);
    const Vec3 slide = along_surface(velocity_at(b_after, arm_b) - velocity_at(a_after, arm_a), normal);
    // How fast the contact place moves with the rolling body. Bodies turning together do not roll, so the difference of
    // the rotations counts. If both move it is unknown which one rolls and the slower is taken: the other looks fast
    // because of its long arm.
    const Vec3 turn = b_after.angular_velocity - a_after.angular_velocity;
    const Vec3 a_advance = slide - along_surface(cross(turn, arm_a), normal);
    const Vec3 b_advance = slide - along_surface(cross(turn, arm_b), normal);
    const bool a_rolls = !a_stays && is_dynamic(pair.body_a);
    const bool b_rolls = !b_stays && is_dynamic(pair.body_b);
    const bool takes_a = a_rolls && (!b_rolls || dot(a_advance, a_advance) < dot(b_advance, b_advance));

    result.material_a = surface.materials_a[loaded];
    result.material_b = surface.material_b;
    result.position = position;
    result.normal = normal;
    result.impulse = impulse;
    result.approach_speed = -dot(normal, before);
    result.energy = 0.5f * impulse * result.approach_speed;
    result.impact_slide = along_surface(before, normal);
    result.normal_force = impulse / step_dt;
    result.friction_force = friction / substep_dt_;
    result.slide = slide;
    result.slide_speed = length(slide);
    result.advance = takes_a ? a_advance : (b_rolls ? b_advance : slide);
    result.rolling_speed = length(result.advance);
    return true;
}

bool World::ContactMeasure::is_impact() const {
    return approach_speed >= min_approach_speed && energy >= min_impact_energy;
}

bool World::ContactMeasure::is_friction() const {
    return normal_force >= min_normal_force && (slide_speed >= min_slide_speed || rolling_speed >= min_rolling_speed);
}

f32 World::ContactMeasure::friction_power() const {
    return normal_force * (slide_speed > rolling_speed ? slide_speed : rolling_speed);
}

// With a single worker the whole list arrives as one part.
void World::gather_events(u32 begin, u32 end, u32) {
    for (u32 from = begin; from < end; from += gather_grain) {
        gather_event_block(from, end - from < gather_grain ? end : from + gather_grain);
    }
}

void World::gather_event_block(u32 begin, u32 end) {
    const auto push = [](EventCandidates& list, u64 key) {
        const u32 place = list.count.fetch_add(1, std::memory_order_relaxed);
        if (place < event_candidates) {
            list.keys[place] = key;
        }
    };
    // A measurement reads about ten cache lines from as many places. They are asked for a few pairs ahead, first the
    // pair, then what it points to.
    u32 numbers[gather_grain];
    u32 count = 0;
    WIMBLE_ASSERT(end - begin <= gather_grain);
    for (u32 i = begin; i < end; ++i) {
        const u32 number = contacts_.live_pairs()[i];
        WIMBLE_ASSERT(with_points_.test(number) || contacts_.pair(number).point_count == 0);
        if (with_points_.test(number)) {
            numbers[count++] = number;
            prefetch(&contacts_.pair(number));
        }
    }
    const BodyRecord* const before = records();
    const BodyRecord* const after = records_[(current_ + 1) % 3];
    const auto fetch_ahead = [&](u32 number) {
        const ContactPair& pair = contacts_.pair(number);
        const auto* const surface = reinterpret_cast<const std::byte*>(&contacts_.manifold(pair.manifold));
        prefetch(surface);
        prefetch(surface + 64);
        prefetch(surface + 128);
        prefetch(&before[pair.body_a]);
        prefetch(&before[pair.body_b]);
        prefetch(&after[pair.body_a]);
        prefetch(&after[pair.body_b]);
    };
    for (u32 i = 0; i < count && i < gather_ahead; ++i) {
        fetch_ahead(numbers[i]);
    }
    for (u32 i = 0; i < count; ++i) {
        if (i + gather_ahead < count) {
            fetch_ahead(numbers[i + gather_ahead]);
        }
        const u32 number = numbers[i];
        ContactMeasure measure;
        if (!measure_contact(contacts_.pair(number), measure)) {
            continue;
        }
        if (measure.is_impact()) {
            push(impact_candidates_, candidate_key(measure.energy, number));
        }
        if (measure.is_friction()) {
            push(friction_candidates_, candidate_key(measure.friction_power(), number));
        }
    }
}

// The numbers of the limit strongest pairs stay in the list, in order. Returns how many there are.
u32 World::choose_events(EventCandidates& list, bool impacts, u32 limit, u32& dropped) {
    u64* const keys = list.keys;
    u32 found = list.count.load(std::memory_order_relaxed);
    u32 kept = found;
    if (found > event_candidates) {
        // Which ones fit depended on timing. Again on one core, in a fixed order.
        found = 0;
        kept = 0;
        for (u32 i = 0; i < contacts_.live_count(); ++i) {
            const u32 number = contacts_.live_pairs()[i];
            ContactMeasure measure;
            if (!measure_contact(contacts_.pair(number), measure) ||
                !(impacts ? measure.is_impact() : measure.is_friction())) {
                continue;
            }
            if (kept == event_candidates) {
                keep_strongest(keys, event_scratch_, kept, limit);
                kept = limit;
            }
            keys[kept++] = candidate_key(impacts ? measure.energy : measure.friction_power(), number);
            ++found;
        }
    }
    if (kept > limit) {
        keep_strongest(keys, event_scratch_, kept, limit);
        kept = limit;
    }
    dropped = found - kept;
    // The number is moved to the upper half: the sort only looks at those four bytes.
    for (u32 i = 0; i < kept; ++i) {
        keys[i] = ~keys[i] << 32;
    }
    sort_keys(keys, event_scratch_, kept, 4);
    for (u32 i = 0; i < kept; ++i) {
        keys[i] >>= 32;
    }
    return kept;
}

void World::select_events(u32, u32, u32) {
    events_.impact_count = choose_events(impact_candidates_, true, max_impact_events, events_.dropped_impacts);
    events_.friction_count = choose_events(friction_candidates_, false, max_friction_events, events_.dropped_frictions);
    if (events_.impact_count + events_.friction_count == 0) {
        end_step(0, 1, 0);
        return;
    }
    // There may be no awake body at the start of the step, so the origin is the moving body of the first record.
    const u64 first = events_.impact_count != 0 ? impact_candidates_.keys[0] : friction_candidates_.keys[0];
    const ContactPair& pair = contacts_.pair(static_cast<u32>(first));
    events_.origin = records()[is_dynamic(pair.body_a) ? pair.body_a : pair.body_b].position;
    runner_.set_phase(phase_events);
    runner_.add(&World::stage<&World::fill_impacts>, this, events_.impact_count, fill_grain);
    runner_.add(&World::stage<&World::fill_frictions>, this, events_.friction_count, fill_grain);
    runner_.set_phase(phase_event_lists);
    runner_.add(&World::stage<&World::end_step>, this, 1, 1);
}

void World::fill_impacts(u32 begin, u32 end, u32) {
    for (u32 i = begin; i < end; ++i) {
        const ContactPair& pair = contacts_.pair(static_cast<u32>(impact_candidates_.keys[i]));
        ContactMeasure measure;
        (void)measure_contact(pair, measure);
        ImpactEvent& event = impacts_[i];
        event.user_a = users_[pair.body_a];
        event.user_b = users_[pair.body_b];
        event.position = to_vec3(measure.position - events_.origin);
        event.normal = pack_direction(measure.normal);
        event.impulse = measure.impulse;
        event.approach_speed = measure.approach_speed;
        event.energy = measure.energy;
        event.slide_speed = length(measure.impact_slide);
        event.slide_direction = pack_direction(measure.impact_slide);
        event.part_a = pair.shape_a;
        event.part_b = pair.shape_b;
        event.material_a = measure.material_a;
        event.material_b = measure.material_b;
        event.flags = is_tile_shape(pair.shape_a) || is_tile_shape(pair.shape_b) ? event_on_tile : u16{0};
    }
}

void World::fill_frictions(u32 begin, u32 end, u32) {
    const FrictionSource* const old_sources = friction_sources_[friction_side_ ^ 1];
    const FrictionEvent* const old_events = frictions_[friction_side_ ^ 1];
    for (u32 i = begin; i < end; ++i) {
        const u32 number = static_cast<u32>(friction_candidates_.keys[i]);
        const ContactPair& pair = contacts_.pair(number);
        ContactMeasure measure;
        (void)measure_contact(pair, measure);

        u32 lower = 0;
        u32 upper = previous_friction_count_;
        while (lower < upper) {
            const u32 middle = (lower + upper) / 2;
            if (old_sources[middle].pair < number) {
                lower = middle + 1;
            } else {
                upper = middle;
            }
        }
        const u64 contact = pair_key(pair.shape_a, pair.shape_b);
        const FrictionSource source{number,
                                    {pair.body_a, bodies_[pair.body_a].generation},
                                    {pair.body_b, bodies_[pair.body_b].generation}};
        const auto same_body = [](const BodyId& a, const BodyId& b) {
            return a.index == b.index && a.generation == b.generation;
        };
        // The numbers of the pair, the shapes and the bodies may have passed to others meanwhile.
        const bool lasts = lower < previous_friction_count_ && old_sources[lower].pair == number &&
                           old_events[lower].contact == contact && same_body(old_sources[lower].body_a, source.body_a) &&
                           same_body(old_sources[lower].body_b, source.body_b);

        friction_sources_[friction_side_][i] = source;
        FrictionEvent& event = frictions_[friction_side_][i];
        event.contact = contact;
        event.user_a = users_[pair.body_a];
        event.user_b = users_[pair.body_b];
        event.position = to_vec3(measure.position - events_.origin);
        event.normal_force = measure.normal_force;
        event.friction_force = measure.friction_force;
        event.slide_speed = measure.slide_speed;
        event.rolling_speed = measure.rolling_speed;
        event.direction = pack_direction(measure.slide_speed >= min_slide_speed ? measure.slide : measure.advance);
        event.material_a = measure.material_a;
        event.material_b = measure.material_b;
        event.flags = is_tile_shape(pair.shape_a) || is_tile_shape(pair.shape_b) ? event_on_tile : u16{0};
        event.duration = (lasts ? old_events[lower].duration : 0.0f) + step_dt;
    }
}

} // namespace wimble::physics
