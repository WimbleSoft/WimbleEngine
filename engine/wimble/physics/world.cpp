#include "wimble/physics/world.h"

#include "wimble/core/assert.h"
#include "wimble/core/platform.h"
#include "wimble/core/simd.h"
#include "wimble/math/mat3.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/mass.h"
#include "wimble/physics/sort.h"

#include <cmath>
#include <cstring>

namespace wimble::physics {

namespace {

constexpr usize reserve_bytes = 1024 * mib; // yalnızca adres, commit bütçeyle sınırlı
constexpr u32 new_pair_block = 64;
constexpr u64 no_key = ~u64{0};

constexpr u32 find_grain = 16;
constexpr u32 pair_grain = 64;
constexpr u32 body_grain = 64;

constexpr f32 max_speed = 400.0f;
constexpr f32 max_substep_angle = 0.785398163f; // 45 derece
constexpr f32 min_box_margin = 0.02f;
constexpr f32 max_box_margin = 0.10f;

bool is_finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool is_unit(const Quat& q) {
    return std::abs(length(q) - 1.0f) <= 0.01f; // NaN'da yanlış
}

void check_shape(const ShapeDesc& shape) {
    WIMBLE_CHECK(shape.type == ShapeType::hull, "sphere and capsule bodies are not supported yet, use a hull");
    WIMBLE_CHECK(shape.hull != nullptr, "shape has no hull");
    const Hull& hull = *shape.hull;
    WIMBLE_CHECK(hull.inner_radius > 0.0f && hull.volume > 0.0f && std::isfinite(hull.volume) &&
                     std::isfinite(hull.radius),
                 "hull has no volume: inner radius %g, volume %g", static_cast<f64>(hull.inner_radius),
                 static_cast<f64>(hull.volume));
    WIMBLE_CHECK(is_finite(shape.offset), "shape offset is not finite");
    WIMBLE_CHECK(is_unit(shape.rotation), "shape rotation is not a unit quaternion");
    WIMBLE_CHECK(shape.density > 0.0f && std::isfinite(shape.density), "shape density must be positive: %g",
                 static_cast<f64>(shape.density));
    WIMBLE_CHECK(shape.material.friction >= 0.0f && shape.material.restitution >= 0.0f,
                 "friction and restitution cannot be negative");
}

void check_body(const BodyDesc& desc) {
    WIMBLE_CHECK(std::isfinite(desc.position.x) && std::isfinite(desc.position.y) && std::isfinite(desc.position.z),
                 "body position is not finite");
    WIMBLE_CHECK(is_unit(desc.rotation), "body rotation is not a unit quaternion");
    WIMBLE_CHECK(is_finite(desc.velocity) && is_finite(desc.angular_velocity), "body velocity is not finite");
    WIMBLE_CHECK(desc.shapes != nullptr && desc.shape_count >= 1 && desc.shape_count <= max_shapes_per_body,
                 "body needs 1 to %u shapes, got %u", max_shapes_per_body, desc.shape_count);
    for (u32 i = 0; i < desc.shape_count; ++i) {
        check_shape(desc.shapes[i]);
    }
}

// Merkezden çok uzakta f32 santimetrelerce yuvarlanır. Kutu hep dışarı yuvarlanır ki çift kaçmasın.
f32 round_down(f64 value) {
    const f32 rounded = static_cast<f32>(value);
    return rounded - std::abs(rounded) * 0x1p-23f;
}
f32 round_up(f64 value) {
    const f32 rounded = static_cast<f32>(value);
    return rounded + std::abs(rounded) * 0x1p-23f;
}

// Cisim bu kutudan çıkana kadar çift aranmaz.
Aabb grow_box(const Aabb& box, f32 radius, const Vec3& velocity) {
    f32 margin = 0.25f * radius;
    margin = margin < min_box_margin ? min_box_margin : margin;
    margin = margin > max_box_margin ? max_box_margin : margin;
    const Vec3 ahead = velocity * (2.0f * step_dt);
    Aabb result = box;
    result.lower.x += (ahead.x < 0.0f ? ahead.x : 0.0f) - margin;
    result.lower.y += (ahead.y < 0.0f ? ahead.y : 0.0f) - margin;
    result.lower.z += (ahead.z < 0.0f ? ahead.z : 0.0f) - margin;
    result.upper.x += (ahead.x > 0.0f ? ahead.x : 0.0f) + margin;
    result.upper.y += (ahead.y > 0.0f ? ahead.y : 0.0f) + margin;
    result.upper.z += (ahead.z > 0.0f ? ahead.z : 0.0f) + margin;
    return result;
}

Vec3 limit_length(const Vec3& v, f32 limit) {
    const f32 square = dot(v, v);
    return square > limit * limit ? v * (limit / std::sqrt(square)) : v;
}

} // namespace

void World::init(const WorldDesc& desc) {
    WIMBLE_CHECK(bodies_ == nullptr, "physics world is already initialized");
    check_cpu_features();
    WIMBLE_CHECK(desc.max_bodies != 0 && desc.max_awake != 0 && desc.max_shapes != 0 && desc.max_pairs != 0 &&
                     desc.max_manifolds != 0,
                 "physics world limits must not be zero");
    WIMBLE_CHECK(desc.substeps >= 1 && desc.substeps <= 64, "substep count %u is out of range", desc.substeps);
    WIMBLE_CHECK(std::isfinite(desc.gravity), "gravity is not finite");

    desc_ = desc;
    substep_dt_ = step_dt / static_cast<f32>(desc.substeps);
    check_memory(memory_.init({.tag = MemoryTag::physics, .reserve_bytes = reserve_bytes}), MemoryTag::physics,
                 reserve_bytes);

    for (BodyRecord*& copy : records_) {
        copy = require_array<BodyRecord>(memory_, desc.max_bodies);
    }
    current_ = 0;
    bodies_ = require_array<Body>(memory_, desc.max_bodies);
    for (u32 i = 0; i < desc.max_bodies; ++i) {
        bodies_[i].generation = 0;
    }
    body_pool_.init(memory_, desc.max_bodies);
    shapes_ = require_array<Shape>(memory_, desc.max_shapes);
    fat_boxes_ = require_array<Aabb>(memory_, desc.max_shapes);
    shape_pool_.init(memory_, desc.max_shapes);
    awake_bodies_ = require_array<u32>(memory_, desc.max_awake);
    awake_count_ = 0;
    solver_bodies_ = require_array<SolverBody>(memory_, static_cast<usize>(desc.max_awake) + 1);
    solver_bodies_[0] = {};
    solver_bodies_[0].delta_rotation.w = 1.0f;

    static_tree_.init(memory_, desc.max_shapes);
    moving_tree_.init(memory_, desc.max_shapes);
    static_tree_dirty_ = false;
    moving_tree_dirty_ = false;
    moved_since_build_ = 0;

    contacts_.init(memory_, desc.max_pairs, desc.max_manifolds, desc.max_bodies);
    moved_.init(memory_, desc.max_shapes);
    ended_.init(memory_, desc.max_pairs);
    shape_list_ = require_array<u32>(memory_, desc.max_shapes);
    // Her worker'ın son parçası yarım kalabilir, max_pairs yine de sığsın.
    new_pair_capacity_ =
        ((desc.max_pairs + new_pair_block - 1) / new_pair_block + JobSystem::max_workers) * new_pair_block;
    const usize key_count = new_pair_capacity_ > desc.max_shapes ? new_pair_capacity_ : desc.max_shapes;
    new_pairs_ = require_array<u64>(memory_, key_count);
    sort_scratch_ = require_array<u64>(memory_, key_count);
    workers_ = require_array<WorkerData>(memory_, JobSystem::max_workers);
    stats_ = {};
}

void World::destroy() {
    memory_.destroy();
    bodies_ = nullptr;
}

// --- Gövdeler ---

BodyId World::create_body(const BodyDesc& desc) {
    WIMBLE_CHECK(bodies_ != nullptr, "physics world is not initialized");
    check_body(desc);
    const bool moves = desc.type != BodyType::fixed;
    if (body_pool_.available() == 0 || shape_pool_.available() < desc.shape_count ||
        (moves && awake_count_ == desc_.max_awake)) {
        return {};
    }

    const u32 index = body_pool_.take();
    Body& body = bodies_[index];
    ++body.generation;
    body.type = desc.type;
    body.awake_index = no_index;
    body.first_shape = no_index;
    body.inverse_mass = 0.0f;
    body.center = {};
    for (f32& value : body.inverse_inertia) {
        value = 0.0f;
    }
    if (desc.type == BodyType::dynamic) {
        const MassProperties mass = body_mass(desc.shapes, desc.shape_count);
        const Mat3 inverse = inverse_symmetric(mass.inertia);
        body.center = mass.center;
        body.inverse_mass = 1.0f / mass.mass;
        body.inverse_inertia[0] = inverse.cx.x;
        body.inverse_inertia[1] = inverse.cy.y;
        body.inverse_inertia[2] = inverse.cz.z;
        body.inverse_inertia[3] = inverse.cy.x;
        body.inverse_inertia[4] = inverse.cz.x;
        body.inverse_inertia[5] = inverse.cz.y;
    }

    BodyRecord record{};
    record.rotation = normalize(desc.rotation);
    record.position = desc.position + rotate(record.rotation, body.center);
    if (moves) {
        record.velocity = desc.velocity;
        record.angular_velocity = desc.angular_velocity;
        body.awake_index = awake_count_;
        awake_bodies_[awake_count_++] = index;
        moving_tree_dirty_ = true;
    } else {
        static_tree_dirty_ = true;
    }
    for (BodyRecord* const copy : records_) {
        copy[index] = record;
    }

    // Zincir verilen sırada kalsın diye sondan başa.
    for (u32 i = desc.shape_count; i-- > 0;) {
        const ShapeDesc& source = desc.shapes[i];
        const u32 number = shape_pool_.take();
        Shape& shape = shapes_[number];
        shape.hull = source.hull;
        shape.offset = source.offset - body.center;
        shape.rotation = normalize(source.rotation);
        shape.body = index;
        shape.next = body.first_shape;
        shape.radius = length(shape.offset) + source.hull->radius;
        shape.material = source.material;
        body.first_shape = number;

        const Aabb box = shape_box(shape, record);
        fat_boxes_[number] = moves ? grow_box(box, source.hull->radius, record.velocity) : box;
        moved_.set(number);
    }
    return {index, body.generation};
}

void World::destroy_body(BodyId id) {
    WIMBLE_CHECK(is_valid(id), "body %u (generation %u) does not exist", id.index, id.generation);
    Body& body = bodies_[id.index];
    contacts_.remove_all_of(id.index);
    for (u32 number = body.first_shape; number != no_index;) {
        const u32 next = shapes_[number].next;
        moved_.reset(number);
        shape_pool_.give_back(number);
        number = next;
    }
    if (body.type == BodyType::fixed) {
        static_tree_dirty_ = true;
    } else {
        const u32 last = awake_bodies_[--awake_count_];
        awake_bodies_[body.awake_index] = last;
        bodies_[last].awake_index = body.awake_index;
        moving_tree_dirty_ = true;
    }
    ++body.generation;
    // Nesli başa dönen yuva yeniden kullanılmaz.
    if (body.generation != 0) {
        body_pool_.give_back(id.index);
    }
}

bool World::is_valid(BodyId id) const {
    return bodies_ != nullptr && id.index < desc_.max_bodies && (id.generation & 1) != 0 &&
           bodies_[id.index].generation == id.generation;
}

BodyState World::state(BodyId id) const {
    WIMBLE_CHECK(is_valid(id), "body %u (generation %u) does not exist", id.index, id.generation);
    const BodyRecord& record = records()[id.index];
    return {record.position + -rotate(record.rotation, bodies_[id.index].center), record.rotation, record.velocity,
            record.angular_velocity};
}

void World::set_velocity(BodyId id, Vec3 linear, Vec3 angular) {
    WIMBLE_CHECK(is_valid(id), "body %u (generation %u) does not exist", id.index, id.generation);
    WIMBLE_CHECK(bodies_[id.index].type != BodyType::fixed, "fixed body %u cannot have a velocity", id.index);
    WIMBLE_CHECK(is_finite(linear) && is_finite(angular), "body velocity is not finite");
    BodyRecord& record = records_[current_][id.index];
    record.velocity = linear;
    record.angular_velocity = angular;
}

u64 World::state_hash() const {
    u64 hash = 0xCBF29CE484222325;
    const auto mix = [&hash](u64 word) {
        hash = (hash ^ word) * 0x100000001B3;
        hash ^= hash >> 32;
    };
    for (u32 i = 0; i < body_pool_.end(); ++i) {
        if ((bodies_[i].generation & 1) == 0) {
            continue;
        }
        u64 words[sizeof(BodyRecord) / sizeof(u64)];
        std::memcpy(words, &records()[i], sizeof(words));
        mix(i);
        for (const u64 word : words) {
            mix(word);
        }
    }
    return hash;
}

// --- Adım ---

void World::run(JobSystem& jobs, u32 count, u32 grain, RangeFunction function) {
    const u64 start = platform::now_ns();
    jobs.parallel_for(count, grain, [this, function](usize begin, usize end, u32 worker) {
        (this->*function)(begin, end, worker);
    });
    parallel_ns_ += platform::now_ns() - start;
}

void World::step(JobSystem& jobs) {
    WIMBLE_CHECK(bodies_ != nullptr, "physics world is not initialized");
    const u64 start = platform::now_ns();
    stats_ = {};
    parallel_ns_ = 0;
    for (u32 i = 0; i < JobSystem::max_workers; ++i) {
        workers_[i] = {};
    }

    if (static_tree_dirty_) {
        build_static_tree();
    }
    if (moving_tree_dirty_) {
        build_moving_tree();
    }
    const u64 trees_built = platform::now_ns();
    update_pairs(jobs);
    const u64 pairs_done = platform::now_ns();
    update_contacts(jobs);
    const u64 contacts_done = platform::now_ns();
    move_bodies(jobs);
    const u64 motion_done = platform::now_ns();

    for (u32 i = 0; i < JobSystem::max_workers; ++i) {
        stats_.moved_shapes += workers_[i].moved_shapes;
        stats_.manifolds += workers_[i].manifolds;
        stats_.reused_manifolds += workers_[i].reused_manifolds;
        stats_.points += workers_[i].points;
    }
    if (stats_.moved_shapes != 0) {
        // Sayıya bakar, süreye değil: ağacın sırası her çalıştırmada aynı kalır.
        moved_since_build_ += stats_.moved_shapes;
        if (moved_since_build_ > moving_tree_.size()) {
            build_moving_tree();
        } else {
            moving_tree_.refit(fat_boxes_);
        }
    }
    const u64 end = platform::now_ns();

    stats_.awake_bodies = awake_count_;
    stats_.pairs = contacts_.count();
    stats_.pairs_ns = pairs_done - trees_built;
    stats_.contacts_ns = contacts_done - pairs_done;
    stats_.motion_ns = motion_done - contacts_done;
    stats_.tree_ns = (trees_built - start) + (end - motion_done);
    stats_.total_ns = end - start;
    stats_.serial_ns = stats_.total_ns - parallel_ns_;
}

// --- Ağaçlar ---

void World::build_static_tree() {
    u32 count = 0;
    for (u32 i = 0; i < body_pool_.end(); ++i) {
        if ((bodies_[i].generation & 1) == 0 || bodies_[i].type != BodyType::fixed) {
            continue;
        }
        for (u32 number = bodies_[i].first_shape; number != no_index; number = shapes_[number].next) {
            shape_list_[count++] = number;
        }
    }
    static_tree_.build(fat_boxes_, shape_list_, count, new_pairs_, sort_scratch_);
    static_tree_dirty_ = false;
}

void World::build_moving_tree() {
    u32 count = 0;
    for (u32 i = 0; i < awake_count_; ++i) {
        for (u32 number = bodies_[awake_bodies_[i]].first_shape; number != no_index; number = shapes_[number].next) {
            shape_list_[count++] = number;
        }
    }
    moving_tree_.build(fat_boxes_, shape_list_, count, new_pairs_, sort_scratch_);
    moving_tree_dirty_ = false;
    moved_since_build_ = 0;
}

Aabb World::shape_box(const Shape& shape, const BodyRecord& record) const {
    const Mat3 turn = mat3_from_quat(record.rotation * shape.rotation);
    const Hull& hull = *shape.hull;
    const Vec3 center = rotate(record.rotation, shape.offset) + turn * hull.bounds_center;
    const Vec3& e = hull.bounds_extent;
    // İki kutunun payı birlikte contact_margin eder: temas mesafesindeki çift hep bulunur.
    const f32 margin = 0.5f * contact_margin;
    const Vec3 extent{
        std::abs(turn.cx.x) * e.x + std::abs(turn.cy.x) * e.y + std::abs(turn.cz.x) * e.z + margin,
        std::abs(turn.cx.y) * e.x + std::abs(turn.cy.y) * e.y + std::abs(turn.cz.y) * e.z + margin,
        std::abs(turn.cx.z) * e.x + std::abs(turn.cy.z) * e.y + std::abs(turn.cz.z) * e.z + margin,
    };
    const DVec3 lower = record.position + (center - extent);
    const DVec3 upper = record.position + (center + extent);
    return {{round_down(lower.x), round_down(lower.y), round_down(lower.z)},
            0.0f,
            {round_up(upper.x), round_up(upper.y), round_up(upper.z)},
            0.0f};
}

// --- Çift arama ---

void World::push_new_pair(WorkerData& data, u64 key) {
    if (data.new_pair_next == data.new_pair_end) {
        const u32 begin = new_pair_cursor_.fetch_add(new_pair_block, std::memory_order_relaxed);
        if (begin >= new_pair_capacity_) {
            new_pair_overflow_.store(1, std::memory_order_relaxed);
            return;
        }
        data.new_pair_next = begin;
        data.new_pair_end = begin + new_pair_block;
    }
    new_pairs_[data.new_pair_next++] = key;
}

void World::find_pairs(usize begin, usize end, u32 worker) {
    WorkerData& data = workers_[worker];
    for (usize i = begin; i < end; ++i) {
        const u32 number = shape_list_[i];
        const u32 body = shapes_[number].body;
        const bool is_dynamic = bodies_[body].type == BodyType::dynamic;
        const auto visit = [&](u32 other) {
            const u32 other_body = shapes_[other].body;
            if (other_body == body || (!is_dynamic && bodies_[other_body].type != BodyType::dynamic)) {
                return;
            }
            // İkisi de aranıyorsa çifti küçük numaralı yazar.
            if (other < number && moved_.test(other)) {
                return;
            }
            const u64 key = pair_key(number, other);
            if (!contacts_.has(key)) {
                push_new_pair(data, key);
            }
        };
        moving_tree_.query(fat_boxes_[number], visit);
        if (is_dynamic) {
            static_tree_.query(fat_boxes_[number], visit);
        }
    }
}

void World::update_pairs(JobSystem& jobs) {
    u32 searched = 0;
    moved_.for_each(shape_pool_.end(), [&](u32 number) { shape_list_[searched++] = number; });
    if (searched == 0) {
        return;
    }

    new_pair_cursor_.store(0, std::memory_order_relaxed);
    new_pair_overflow_.store(0, std::memory_order_relaxed);
    run(jobs, searched, find_grain, &World::find_pairs);
    const bool overflowed = new_pair_overflow_.load(std::memory_order_relaxed) != 0;
    if (overflowed) {
        // Hangi çiftlerin sığdığı zamanlamaya bağlı kaldı. Tek çekirdekte, sabit sırayla yeniden.
        for (u32 i = 0; i < JobSystem::max_workers; ++i) {
            workers_[i].new_pair_next = 0;
            workers_[i].new_pair_end = 0;
        }
        new_pair_cursor_.store(0, std::memory_order_relaxed);
        find_pairs(0, searched, 0);
    }

    for (u32 i = 0; i < JobSystem::max_workers; ++i) {
        for (u32 slot = workers_[i].new_pair_next; slot < workers_[i].new_pair_end; ++slot) {
            new_pairs_[slot] = no_key;
        }
    }
    const u32 cursor = new_pair_cursor_.load(std::memory_order_relaxed);
    const u32 written = cursor < new_pair_capacity_ ? cursor : new_pair_capacity_;
    u32 count = 0;
    for (u32 i = 0; i < written; ++i) {
        if (new_pairs_[i] != no_key) {
            new_pairs_[count++] = new_pairs_[i];
        }
    }
    // Listeye sığmayan çift hangi şeklinse o yeniden aranmalı, taşmada hepsinin işareti kalır.
    if (!overflowed) {
        moved_.clear(shape_pool_.end());
    }
    if (count != 0) {
        sort_keys(new_pairs_, sort_scratch_, count, 0);
        add_new_pairs(count);
    }
}

void World::add_new_pairs(u32 count) {
    // Yer yetmeyecekse önce hareketsiz cisimle olanlar alınır: zeminden düşmek, iç içe geçmekten kötüdür.
    const bool scarce = contacts_.available() < count;
    const u32 passes = scarce ? 2 : 1;
    for (u32 pass = 0; pass < passes; ++pass) {
        for (u32 i = 0; i < count; ++i) {
            const u64 key = new_pairs_[i];
            const u32 first = static_cast<u32>(key >> 32);
            const u32 second = static_cast<u32>(key);
            if (scarce) {
                const bool both_dynamic = bodies_[shapes_[first].body].type == BodyType::dynamic &&
                                          bodies_[shapes_[second].body].type == BodyType::dynamic;
                if (both_dynamic != (pass == 1)) {
                    continue;
                }
            }
            if (contacts_.add(key, shapes_) != no_index) {
                ++stats_.new_pairs;
            } else {
                ++stats_.dropped_pairs;
                moved_.set(first);
            }
        }
    }
}

// --- Temas ---

void World::collide_pairs(usize begin, usize end, u32 worker) {
    WorkerData& data = workers_[worker];
    const BodyRecord* const from = records();
    for (usize i = begin; i < end; ++i) {
        const u32 index = static_cast<u32>(i);
        ContactPair& pair = contacts_.pair(index);
        if (pair.shape_a == no_index) {
            continue;
        }
        if (!overlaps(fat_boxes_[pair.shape_a], fat_boxes_[pair.shape_b])) {
            ended_.set(index);
            continue;
        }
        const bool reused =
            refresh_contact(pair, contacts_.manifold(pair.manifold), from[pair.body_a], from[pair.body_b], shapes_);
        if (pair.point_count != 0) {
            ++data.manifolds;
            data.reused_manifolds += reused ? 1u : 0u;
            data.points += pair.point_count;
        }
    }
}

void World::update_contacts(JobSystem& jobs) {
    const u32 end = contacts_.end();
    run(jobs, end, pair_grain, &World::collide_pairs);
    ended_.for_each(end, [this](u32 index) {
        contacts_.remove(index);
        ++stats_.ended_pairs;
    });
    if (stats_.ended_pairs != 0) {
        ended_.clear(end);
    }
}

// --- Hareket ---

void World::begin_bodies(usize begin, usize end, u32) {
    const BodyRecord* const from = records();
    for (usize i = begin; i < end; ++i) {
        const u32 index = awake_bodies_[i];
        const BodyRecord& record = from[index];
        SolverBody& body = solver_bodies_[i + 1];
        body.velocity = record.velocity;
        body.angular_velocity = record.angular_velocity;
        body.delta_position = {};
        body.flags = bodies_[index].type == BodyType::dynamic ? SolverBody::has_gravity : 0u;
        body.delta_rotation = {0.0f, 0.0f, 0.0f, 1.0f};
    }
}

void World::integrate_velocities(usize begin, usize end, u32) {
    const f32 fall = desc_.gravity * substep_dt_;
    const f32 max_spin = max_substep_angle / substep_dt_;
    for (usize i = begin; i < end; ++i) {
        SolverBody& body = solver_bodies_[i + 1];
        body.velocity.y -= (body.flags & SolverBody::has_gravity) != 0 ? fall : 0.0f;
        body.velocity = limit_length(body.velocity, max_speed);
        body.angular_velocity = limit_length(body.angular_velocity, max_spin);
    }
}

void World::integrate_positions(usize begin, usize end, u32) {
    for (usize i = begin; i < end; ++i) {
        SolverBody& body = solver_bodies_[i + 1];
        body.delta_position = body.delta_position + body.velocity * substep_dt_;
        body.delta_rotation = integrate(body.delta_rotation, body.angular_velocity, substep_dt_);
    }
}

void World::finish_bodies(usize begin, usize end, u32 worker) {
    const BodyRecord* const from = records();
    BodyRecord* const to = records_[(current_ + 1) % 3];
    u32 moved = 0;
    for (usize i = begin; i < end; ++i) {
        const u32 index = awake_bodies_[i];
        const SolverBody& body = solver_bodies_[i + 1];
        BodyRecord& record = to[index];
        record.position = from[index].position + body.delta_position;
        record.rotation = normalize(body.delta_rotation * from[index].rotation);
        record.velocity = body.velocity;
        record.angular_velocity = body.angular_velocity;

        for (u32 number = bodies_[index].first_shape; number != no_index; number = shapes_[number].next) {
            const Aabb box = shape_box(shapes_[number], record);
            if (!contains(fat_boxes_[number], box)) {
                fat_boxes_[number] = grow_box(box, shapes_[number].hull->radius, record.velocity);
                moved_.set(number);
                ++moved;
            }
        }
    }
    workers_[worker].moved_shapes += moved;
}

void World::move_bodies(JobSystem& jobs) {
    run(jobs, awake_count_, body_grain, &World::begin_bodies);
    for (u32 i = 0; i < desc_.substeps; ++i) {
        run(jobs, awake_count_, body_grain, &World::integrate_velocities);
        run(jobs, awake_count_, body_grain, &World::integrate_positions);
    }
    run(jobs, awake_count_, body_grain, &World::finish_bodies);
    current_ = (current_ + 1) % 3;
}

} // namespace wimble::physics
