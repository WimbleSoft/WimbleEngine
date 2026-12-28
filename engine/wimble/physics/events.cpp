#include "wimble/physics/events.h"

#include "wimble/physics/sort.h"
#include "wimble/physics/world.h"

#include <bit>
#include <cmath>
#include <cstring>

namespace wimble::physics {

namespace {

constexpr u32 gather_grain = 128;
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

// Güçlü olan büyük, eşitlikte küçük numaralı çift büyük.
u64 candidate_key(f32 strength, u32 pair) {
    return (static_cast<u64>(std::bit_cast<u32>(strength)) << 32) | (pair ^ 0xFFFFFFFFu);
}

// En büyük limit anahtarı başa alır, sırasız; count limit'ten büyük olmalı. Hepsini sıralamak tek çekirdekte bunun birkaç
// katı iş olurdu: yalnızca sınırın düştüğü kova sıralanır.
void keep_strongest(u64* keys, u64* scratch, u32 count, u32 limit) {
    constexpr u32 shift = 52; // gücün işareti (hep 0), üssü ve ilk üç kesir biti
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

u8 material_at(const Shape& shape, const Vec3& point) {
    if (shape.type != ShapeType::terrain) {
        return shape.material.id;
    }
    const u8* const materials = shape.terrain->materials;
    if (materials == nullptr) {
        return 0;
    }
    const auto cell = [](f32 value) {
        constexpr i32 last = static_cast<i32>(tile_size) - 1;
        const i32 found = static_cast<i32>(value);
        return static_cast<u32>(found < 0 ? 0 : (found > last ? last : found));
    };
    return materials[(cell(point.z) + 1) * static_cast<u32>(tile_cells) + cell(point.x) + 1];
}

} // namespace

// Sekizyüzlünün açılımı.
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
    // Öncekinin listesi durur: süren sürtünmenin süresi oradan okunur.
    friction_side_ ^= 1;
    previous_friction_count_ = events_.friction_count;
    events_ = {};
    events_.impacts = impacts_;
    events_.frictions = frictions_[friction_side_];
}

// finish_bodies'ten sonra ve ağaçlardan önce: grupların belleği ağaç kurulumunun çalışma alanıdır.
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
    // Referans çözücünün grupları da aynı düzendedir.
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
    for (u32 i = 0; i < surface.point_count; ++i) {
        weight += surface.points[i].normal_impulse;
    }
    // Seken cisim son alt adımda artık itilmiyordur, o zaman noktalar eşit sayılır.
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
    // Askıdaki ve uyanmaya yer bekleyen gövdeyi çözücü yerinde tutar, kayıttaki hız ise sonrası için saklanmıştır.
    const auto stays = [this](u32 body) { return solver_index_[body] == 0 || bodies_[body].suspended; };
    const bool a_stays = stays(pair.body_a);
    const bool b_stays = stays(pair.body_b);
    const Vec3 before = velocity_at(motion_of(b, b_stays), arm_b) - velocity_at(motion_of(a, a_stays), arm_a);

    const BodyRecord* const after = records_[(current_ + 1) % 3];
    const BodyMotion a_after = motion_of(after[pair.body_a], a_stays);
    const BodyMotion b_after = motion_of(after[pair.body_b], b_stays);
    const Vec3 slide = along_surface(velocity_at(b_after, arm_b) - velocity_at(a_after, arm_a), normal);
    // Temas yerinin yuvarlanan cisimle ilerlemesi. Birlikte dönenler yuvarlanmaz, bu yüzden dönüşlerin farkı sayılır.
    // İkisi de hareketliyse hangisinin yuvarlandığı bilinmez, yavaşı alınır: öbürü uzun kolu yüzünden hızlı görünür.
    const Vec3 turn = b_after.angular_velocity - a_after.angular_velocity;
    const Vec3 a_advance = slide - along_surface(cross(turn, arm_a), normal);
    const Vec3 b_advance = slide - along_surface(cross(turn, arm_b), normal);
    const bool a_rolls = !a_stays && is_dynamic(pair.body_a);
    const bool b_rolls = !b_stays && is_dynamic(pair.body_b);
    const bool takes_a = a_rolls && (!b_rolls || dot(a_advance, a_advance) < dot(b_advance, b_advance));

    result.local = local;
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

void World::gather_events(u32 begin, u32 end, u32) {
    const auto push = [](EventCandidates& list, u64 key) {
        const u32 place = list.count.fetch_add(1, std::memory_order_relaxed);
        if (place < event_candidates) {
            list.keys[place] = key;
        }
    };
    for (u32 i = begin; i < end; ++i) {
        const u32 number = contacts_.live_pairs()[i];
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

// Listede en güçlü limit çiftin numarası kalır, sırayla. Dönen, onların sayısıdır.
u32 World::choose_events(EventCandidates& list, bool impacts, u32 limit, u32& dropped) {
    u64* const keys = list.keys;
    u32 found = list.count.load(std::memory_order_relaxed);
    u32 kept = found;
    if (found > event_candidates) {
        // Hangilerinin sığdığı zamanlamaya bağlı kaldı. Tek çekirdekte, sabit sırayla yeniden.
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
    // Numara üst yarıya alınır: sıralama yalnızca o dört bayta bakar.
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
    // Adımın başında uyanık cisim olmayabilir, bu yüzden başlangıç ilk kaydın hareketli gövdesidir.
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
        event.material_a = material_at(all_shapes_[pair.shape_a], measure.local);
        event.material_b = all_shapes_[pair.shape_b].material.id; // arazi hep A'dır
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
        // Çiftin, şekillerin ve gövdelerin numaraları bu arada başkalarına geçmiş olabilir.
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
        event.material_a = material_at(all_shapes_[pair.shape_a], measure.local);
        event.material_b = all_shapes_[pair.shape_b].material.id;
        event.flags = is_tile_shape(pair.shape_a) || is_tile_shape(pair.shape_b) ? event_on_tile : u16{0};
        event.duration = (lasts ? old_events[lower].duration : 0.0f) + step_dt;
    }
}

} // namespace wimble::physics
