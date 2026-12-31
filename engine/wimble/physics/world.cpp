#include "wimble/physics/world.h"

#include "wimble/core/assert.h"
#include "wimble/core/platform.h"
#include "wimble/core/simd.h"
#include "wimble/math/mat3.h"
#include "wimble/math/trig.h"
#include "wimble/physics/collide_round.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/mass.h"
#include "wimble/physics/sort.h"
#include "wimble/physics/tuning.h"

#include <bit>
#include <cmath>
#include <cstring>
#include <limits>

namespace wimble::physics {

namespace {

constexpr usize reserve_bytes = 1024 * mib; // yalnızca adres, commit bütçeyle sınırlı
constexpr u32 new_pair_block = 64;
constexpr u64 no_key = ~u64{0};

constexpr u32 suspend_grain = 128;
constexpr u32 find_grain = 16;
constexpr u32 fill_grain = 64;
constexpr u32 pair_blocks_per_part = 8;
constexpr u32 surface_words_per_part = 4;
// Çifti düşen şekillerden bir adımda en az bu kadarı yeniden aranır, boş yer varsa daha çoğu.
constexpr u32 min_pair_retries = 64;
constexpr u32 pairs_per_shape = 32;
// Uyuyacak grup bu kadar adımda bir aranır.
constexpr u32 sleep_interval = 8;

constexpr f32 min_box_margin = 0.02f;
constexpr f32 max_box_margin = 0.10f;

bool is_finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool is_unit(const Quat& q) {
    return std::abs(length(q) - 1.0f) <= 0.01f; // NaN'da yanlış
}

// f32'ye sığmayan konum ağaca NaN sokar, ilgisiz cisimler de aramada görünmez olurdu.
void check_position(const DVec3& position) {
    WIMBLE_CHECK(std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z),
                 "body position is not finite");
    WIMBLE_CHECK(std::abs(position.x) <= max_body_position && std::abs(position.y) <= max_body_position &&
                     std::abs(position.z) <= max_body_position,
                 "body position is farther than %g m from the origin", max_body_position);
}

void check_shape(const ShapeDesc& shape) {
    f32 size = 0.0f;
    if (shape.type == ShapeType::hull) {
        WIMBLE_CHECK(shape.hull != nullptr, "shape has no hull");
        const Hull& hull = *shape.hull;
        WIMBLE_CHECK(hull.inner_radius > 0.0f && hull.volume > 0.0f && std::isfinite(hull.volume) &&
                         std::isfinite(hull.radius),
                     "hull has no volume: inner radius %g, volume %g", static_cast<f64>(hull.inner_radius),
                     static_cast<f64>(hull.volume));
        size = hull.radius;
    } else if (shape.type == ShapeType::mesh) {
        WIMBLE_CHECK(shape.mesh != nullptr && shape.mesh->triangle_count != 0, "shape has no triangle mesh");
        size = shape.mesh->radius;
    } else {
        WIMBLE_CHECK(shape.type != ShapeType::terrain, "terrain comes from a tile, not from a body");
        WIMBLE_CHECK(shape.radius > 0.0f && std::isfinite(shape.radius), "shape radius must be positive: %g",
                     static_cast<f64>(shape.radius));
        WIMBLE_CHECK(shape.type == ShapeType::sphere || (shape.half_height >= 0.0f && std::isfinite(shape.half_height)),
                     "capsule half height must be finite and not negative: %g", static_cast<f64>(shape.half_height));
        size = shape.type == ShapeType::sphere ? shape.radius : shape.radius + shape.half_height;
    }
    // Dev şekil çift aramada binlerce karo yerine baktırırdı.
    WIMBLE_CHECK(size <= max_shape_size, "shape is larger than %g m: %g", static_cast<f64>(max_shape_size),
                 static_cast<f64>(size));
    WIMBLE_CHECK(is_finite(shape.offset), "shape offset is not finite");
    WIMBLE_CHECK(length(shape.offset) <= max_shape_size, "shape offset is longer than %g m",
                 static_cast<f64>(max_shape_size));
    WIMBLE_CHECK(is_unit(shape.rotation), "shape rotation is not a unit quaternion");
    WIMBLE_CHECK(shape.density > 0.0f && std::isfinite(shape.density), "shape density must be positive: %g",
                 static_cast<f64>(shape.density));
    WIMBLE_CHECK(shape.material < max_materials, "material %u is outside the table", static_cast<u32>(shape.material));
}

void check_body(const BodyDesc& desc) {
    check_position(desc.position);
    WIMBLE_CHECK(is_unit(desc.rotation), "body rotation is not a unit quaternion");
    WIMBLE_CHECK(is_finite(desc.velocity) && is_finite(desc.angular_velocity), "body velocity is not finite");
    WIMBLE_CHECK(desc.shapes != nullptr && desc.shape_count >= 1 && desc.shape_count <= max_shapes_per_body,
                 "body needs 1 to %u shapes, got %u", max_shapes_per_body, desc.shape_count);
    for (u32 i = 0; i < desc.shape_count; ++i) {
        check_shape(desc.shapes[i]);
        WIMBLE_CHECK(desc.shapes[i].type != ShapeType::mesh || desc.type == BodyType::fixed,
                     "a triangle mesh needs a fixed body");
    }
}

constexpr f32 half_turn = 3.14159265f;
// Çözücünün hiç ulaşamayacağı açı. Sınır tam pi olsaydı eklem, açının pi'den -pi'ye atladığı yerde takılırdı.
constexpr f32 free_angle = 10.0f;

f32 angle_limit(f32 angle) {
    return angle >= half_turn ? free_angle : angle;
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

// Şeklin dar kutusu ve ortası center'da olan dar küresi.
struct ShapeBounds {
    Aabb box;
    DVec3 center;
};

ShapeBounds shape_bounds(const Shape& shape, const BodyRecord& record) {
    // İki şeklin payı birlikte contact_margin eder: temas mesafesindeki çift hep bulunur.
    constexpr f32 margin = 0.5f * contact_margin;
    const RelativeBounds relative = relative_bounds(shape, record.rotation);
    const Vec3 center = relative.center;
    const Vec3 extent = relative.extent + Vec3{margin, margin, margin};
    const DVec3 lower = record.position + (center - extent);
    const DVec3 upper = record.position + (center + extent);
    return {{{round_down(lower.x), round_down(lower.y), round_down(lower.z)},
             bounds_radius(shape) + margin,
             {round_up(upper.x), round_up(upper.y), round_up(upper.z)},
             0.0f},
            record.position + center};
}

// Kutunun ortası, spheres_overlap'in gördüğü f32 toplamdan bulunur.
f32 distance_to_center(const Aabb& box, const DVec3& point) {
    const Vec3 twice = box.lower + box.upper;
    return length(to_vec3(point - DVec3{0.5 * static_cast<f64>(twice.x), 0.5 * static_cast<f64>(twice.y),
                                        0.5 * static_cast<f64>(twice.z)}));
}

// Dar küre büyütülmüş kürenin içinde mi. Kutu dönerken küçülebildiği için, kutudan çıkmamak merkezin payını
// aşmadığını göstermez: küre ayrıca denetlenmese çift kaçardı.
bool sphere_contains(const Aabb& fat, const ShapeBounds& tight) {
    return distance_to_center(fat, tight.center) + tight.box.sphere_radius <= fat.sphere_radius;
}

// Hareket etmeyen şeklin kutusu dar kalır, küresi yalnızca kutunun yuvarlanması kadar büyür.
Aabb fixed_box(const ShapeBounds& tight) {
    Aabb result = tight.box;
    result.sphere_radius += distance_to_center(result, tight.center);
    return result;
}

// Cisim bu kutudan ya da küreden çıkana kadar çift aranmaz.
Aabb grow_box(const ShapeBounds& tight, f32 radius, const Vec3& velocity) {
    f32 margin = 0.25f * radius;
    margin = margin < min_box_margin ? min_box_margin : margin;
    margin = margin > max_box_margin ? max_box_margin : margin;
    const Vec3 ahead = velocity * (2.0f * step_dt);
    Aabb result = tight.box;
    result.lower.x += (ahead.x < 0.0f ? ahead.x : 0.0f) - margin;
    result.lower.y += (ahead.y < 0.0f ? ahead.y : 0.0f) - margin;
    result.lower.z += (ahead.z < 0.0f ? ahead.z : 0.0f) - margin;
    result.upper.x += (ahead.x > 0.0f ? ahead.x : 0.0f) + margin;
    result.upper.y += (ahead.y > 0.0f ? ahead.y : 0.0f) + margin;
    result.upper.z += (ahead.z > 0.0f ? ahead.z : 0.0f) + margin;
    result.sphere_radius += distance_to_center(result, tight.center) + margin;
    return result;
}

// Bir adımda, dar kutunun içindeki temas payından ve tahmin edilmeyen derinlikten fazla gidilecek yol.
Vec3 step_ahead(const Vec3& velocity) {
    const auto past_margin = [](f32 speed) {
        const f32 distance = std::abs(speed) * step_dt - 0.5f * (contact_margin + tuning::unpredicted_depth);
        return distance > 0.0f ? std::copysign(distance, speed) : 0.0f;
    };
    return {past_margin(velocity.x), past_margin(velocity.y), past_margin(velocity.z)};
}

// Şekil şimdi ve ahead kadar gidince büyütülmüş kutunun ve kürenin içinde mi. Temas adım içinde değecek çifti de kurar:
// o çift adımdan önce aranmış olmalı.
bool stays_inside(const Aabb& fat, const ShapeBounds& tight, const Vec3& ahead) {
    if (!contains(fat, tight.box) || !sphere_contains(fat, tight)) {
        return false;
    }
    if (ahead.x == 0.0f && ahead.y == 0.0f && ahead.z == 0.0f) {
        return true;
    }
    ShapeBounds moved = tight;
    moved.box.lower = tight.box.lower + ahead;
    moved.box.upper = tight.box.upper + ahead;
    moved.center = tight.center + ahead;
    return contains(fat, moved.box) && sphere_contains(fat, moved);
}

// Asal eylemsizlikler yaklaşık %20'den farklı mı. Özdeğer aranmaz: iki uçtakinin farkı, ortalaması çıkarılmış
// tensörün normunun 1,22 ile 1,41 katı arasındadır.
bool has_gyroscopic_torque(const Mat3& inertia) {
    const f32 mean = (inertia.cx.x + inertia.cy.y + inertia.cz.z) / 3.0f;
    const Vec3 diagonal{inertia.cx.x - mean, inertia.cy.y - mean, inertia.cz.z - mean};
    const Vec3 off{inertia.cy.x, inertia.cz.x, inertia.cz.y};
    const f32 norm_square = dot(diagonal, diagonal) + 2.0f * dot(off, off);
    return 2.0f * norm_square > 0.04f * mean * mean;
}

// Şeklin süpürülen noktası, gövdenin kaydına göre ve onun eksenlerinde.
Vec3 middle_of(const Shape& shape) {
    return shape.type == ShapeType::hull ? shape.offset + rotate(shape.rotation, shape.hull->center) : shape.offset;
}

// Gövdenin ağırlık merkezi şeklin içinde mi. İki şeklin ortak yüzündeki merkez de sayılsın diye 1 mm payla.
bool covers_center(const Shape& shape) {
    constexpr f32 slack = 0.001f;
    const Vec3 center = rotate(conjugate(shape.rotation), -shape.offset);
    if (shape.type == ShapeType::hull) {
        for (u32 i = 0; i < shape.hull->face_count; ++i) {
            if (dot(get_lane(shape.hull->normals, i), center) > shape.hull->offsets[i] + slack) {
                return false;
            }
        }
        return true;
    }
    const f32 half = shape.round.half_height;
    const f32 along = center.y > half ? half : (center.y < -half ? -half : center.y);
    return length(Vec3{center.x, center.y - along, center.z}) <= shape.round.radius + slack;
}

f32 limit_hertz(f32 hertz) {
    return hertz < tuning::min_hertz ? tuning::min_hertz : (hertz > tuning::max_hertz ? tuning::max_hertz : hertz);
}

f32 angle_of(const Quat& turn) {
    return 2.0f * atan2_approx(length(Vec3{turn.x, turn.y, turn.z}), turn.w);
}

constexpr i32 max_tile = 1 << 20;

u32 tile_slot(i32 x, i32 z) {
    return (static_cast<u32>(x) & 15u) | ((static_cast<u32>(z) & 15u) << 4);
}
f64 tile_corner(i32 tile) {
    return static_cast<f64>(tile) * tile_size;
}
// Konulabilecek en uzak karonun ötesi, hiç karosu olmayan iki numaraya sıkışır.
i32 tile_coordinate(f64 position) {
    constexpr f64 most = max_tile + 2;
    const f64 tile = std::floor(position / tile_size);
    return static_cast<i32>(tile > -most ? (tile < most ? tile : most) : -most);
}

} // namespace

void World::init(const WorldDesc& desc) {
    WIMBLE_CHECK(bodies_ == nullptr, "physics world is already initialized");
    check_cpu_features();
    WIMBLE_CHECK(desc.max_bodies != 0 && desc.max_awake != 0 && desc.max_shapes != 0 && desc.max_pairs != 0 &&
                     desc.max_manifolds != 0 && desc.max_joints != 0,
                 "physics world limits must not be zero");
    WIMBLE_CHECK(desc.substeps >= 1 && desc.substeps <= 64, "substep count %u is out of range", desc.substeps);
    WIMBLE_CHECK(std::isfinite(desc.gravity), "gravity is not finite");

    desc_ = desc;
    for (Material& entry : materials_) {
        entry = Material{};
    }
    substep_dt_ = step_dt / static_cast<f32>(desc.substeps);
    check_memory(memory_.init({.tag = MemoryTag::physics, .reserve_bytes = reserve_bytes}), MemoryTag::physics,
                 reserve_bytes);

    const u32 body_count = desc.max_bodies + (desc.has_tiles ? tile_slots : 0u);
    for (BodyRecord*& copy : records_) {
        copy = require_array<BodyRecord>(memory_, body_count);
    }
    current_ = 0;
    bodies_ = require_array<Body>(memory_, body_count);
    for (u32 i = 0; i < desc.max_bodies; ++i) {
        bodies_[i].generation = 0;
    }
    for (u32 i = desc.max_bodies; i < body_count; ++i) {
        bodies_[i] = Body{}; // sabit
    }
    body_pool_.init(memory_, desc.max_bodies);
    shapes_ = require_array<Shape>(memory_, desc.max_shapes);
    fat_boxes_ = require_array<Aabb>(memory_, desc.max_shapes);
    shape_pool_.init(memory_, desc.max_shapes);
    awake_bodies_ = require_array<u32>(memory_, desc.max_awake);
    awake_count_ = 0;
    solver_index_ = require_array<u32>(memory_, body_count);
    for (u32 i = 0; i < body_count; ++i) {
        solver_index_[i] = 0;
    }
    for (const Tile*& tile : tiles_) {
        tile = nullptr;
    }
    tile_count_ = 0;
    tile_change_count_ = 0;
    new_tile_count_ = 0;
    all_shapes_ = {shapes_, tiles_, desc.max_bodies};

    // 0. gövde ve son sekizlinin boş yuvaları.
    const usize solver_bodies = static_cast<usize>(desc.max_awake) + 8;
    solver_bodies_ = require_array<SolverBody>(memory_, solver_bodies);
    solver_bodies_[0] = {};
    solver_bodies_[0].delta_rotation.w = 1.0f;
    inertias_ = require_array<BodyInertia>(memory_, solver_bodies);
    inertias_[0] = {};
    gyroscopic_inertias_ = require_array<WorldInertia>(memory_, solver_bodies / 8);
    gyroscopic_lanes_ = require_array<u8>(memory_, solver_bodies / 8);

    static_tree_.init(memory_, desc.max_shapes);
    moving_tree_.init(memory_, desc.max_shapes);
    sleeping_tree_.init(memory_, desc.max_shapes);

    step_index_ = 0;
    sleeping_count_ = 0;
    rest_timers_ = require_array<RestTimer>(memory_, desc.max_bodies);
    island_links_ = require_array<IslandLink>(memory_, desc.max_bodies);
    sleeping_islands_ = require_array<SleepingIsland>(memory_, desc.max_bodies);
    sleeping_island_pool_.init(memory_, desc.max_bodies);
    islands_.init(memory_, desc.max_awake);
    restless_.init(memory_, desc.max_awake);
    wake_requests_.init(memory_, desc.max_bodies);
    changing_pairs_.init(memory_, desc.max_pairs);
    changing_shapes_.init(memory_, desc.max_shapes);
    sleepers_ = require_array<u32>(memory_, desc.max_awake);
    sleeper_count_ = 0;
    settle_steps_ = 0;

    contacts_.init(memory_, desc.max_pairs, desc.max_manifolds, body_count, desc.max_awake);
    // Her worker'ın son parçası yarım kalabilir, max_pairs yine de sığsın.
    new_pair_capacity_ =
        ((desc.max_pairs + new_pair_block - 1) / new_pair_block + JobSystem::max_workers) * new_pair_block;
    const usize key_count = new_pair_capacity_ > desc.max_shapes ? new_pair_capacity_ : desc.max_shapes;
    const usize scratch_bytes = 2 * key_count * sizeof(u64) + desc.max_manifolds * sizeof(ColorRequest);
    const usize solver_bytes = contacts_.batch_capacity() * sizeof(ContactBatch<f32x8>);
    // Çift arama, ağaç kurulumu ve renk dağıtımı çözücüyle hiç aynı anda çalışmaz.
    const usize batch_bytes = solver_bytes > scratch_bytes ? solver_bytes : scratch_bytes;
    static_assert(alignof(Manifold) >= alignof(ContactBatch<f32x8>));
    batches_ = memory_.alloc(batch_bytes, alignof(Manifold));
    check_memory(batches_ != nullptr, MemoryTag::physics, batch_bytes);
    new_pairs_ = static_cast<u64*>(batches_);
    sort_scratch_ = new_pairs_ + key_count;
    color_changes_ = reinterpret_cast<ColorRequest*>(sort_scratch_ + key_count);
    staged_ = static_cast<Manifold*>(batches_);
    staged_capacity_ = static_cast<u32>(batch_bytes / sizeof(Manifold));
    overflow_cursor_ = 0;
    joints_.init(memory_, desc.max_joints);
    const usize joint_batch_bytes = joints_.group_capacity() * sizeof(JointBatch<f32x8>);
    joint_batches_ = memory_.alloc(joint_batch_bytes, alignof(JointBatch<f32x8>));
    check_memory(joint_batches_ != nullptr, MemoryTag::physics, joint_batch_bytes);
    seen_ = require_array<SeenMotion>(memory_, solver_bodies);
    deflected_.init(memory_, desc.max_awake);
    late_found_ = require_array<LateContact>(memory_, late_capacity);
    const usize late_batch_bytes = late_batch_capacity * sizeof(ContactBatch<f32x8>);
    late_batches_ = memory_.alloc(late_batch_bytes, alignof(ContactBatch<f32x8>));
    check_memory(late_batches_ != nullptr, MemoryTag::physics, late_batch_bytes);
    late_batch_count_ = 0;
    late_extra_count_ = 0;
    any_quick_ = false;
    // Alt adımda iki gövde aşaması, yoldan sapanlar için altı ve en çok üç tur renk. Dışında başta üç, sonda iki ağaç
    // kurulumu, askıdakiler, çift, temas, iki uyandırma, hazırlama, iki sekme, bitirme, kayıtlar ve uyutma.
    constexpr u32 solver_colors = ContactSet::color_count + JointSet::color_count;
    runner_.init(memory_, 45 + 5 * BoxTree::max_build_stages + KeySort::max_stages + 2 * solver_colors +
                              desc.substeps * (8 + 3 * solver_colors));

    moved_.init(memory_, desc.max_shapes);
    searched_.init(memory_, desc.max_shapes);
    ended_.init(memory_, desc.max_pairs);
    waiting_.init(memory_, desc.max_shapes);
    waiting_count_ = 0;
    waiting_cursor_ = 0;
    grown_.init(memory_, desc.max_pairs);
    touched_.init(memory_, desc.max_pairs);
    changed_.init(memory_, desc.max_manifolds);
    // Uyandırma ve yeni değenler aynı diziyi çiftler için kullanır.
    color_change_first_ = require_array<u32>(
        memory_,
        AtomicBits::words_for(desc.max_pairs > desc.max_manifolds ? desc.max_pairs : desc.max_manifolds));
    mesh_shape_count_ = 0;
    shape_list_ = require_array<u32>(memory_, desc.max_shapes);
    workers_ = require_array<WorkerData>(memory_, JobSystem::max_workers);
    users_ = require_array<u64>(memory_, body_count);
    for (u32 i = 0; i < body_count; ++i) {
        users_[i] = 0;
    }
    requests_.init(memory_);
    placed_.init(memory_, desc.max_bodies);
    has_placed_ = false;
    init_events(body_count);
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
    body.gyroscopic = false;
    body.debris = desc.debris;
    body.suspended = false;
    body.sweeps = desc.sweeps;
    body.radius = 0.0f;
    rest_timers_[index] = {};
    users_[index] = desc.user;
    body.first_shape = no_index;
    body.first_joint = no_index;
    body.joint_colors = 0;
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
        body.gyroscopic = has_gyroscopic_torque(mass.inertia);
    }

    BodyRecord record{};
    record.rotation = normalize(desc.rotation);
    record.position = desc.position + rotate(record.rotation, body.center);
    if (moves) {
        record.velocity = desc.velocity;
        record.angular_velocity = desc.angular_velocity;
        awake_bodies_[awake_count_++] = index;
        solver_index_[index] = awake_count_;
        any_quick_ = true;
    } else {
        solver_index_[index] = 0;
    }
    for (BodyRecord* const copy : records_) {
        copy[index] = record;
    }

    // Zincir verilen sırada kalsın diye sondan başa.
    for (u32 i = desc.shape_count; i-- > 0;) {
        const ShapeDesc& source = desc.shapes[i];
        const u32 number = shape_pool_.take();
        Shape& shape = shapes_[number];
        shape.type = source.type;
        if (source.type == ShapeType::hull) {
            shape.hull = source.hull;
        } else if (source.type == ShapeType::mesh) {
            shape.mesh = source.mesh;
            ++mesh_shape_count_;
        } else {
            shape.round = {source.radius, source.type == ShapeType::capsule ? source.half_height : 0.0f};
        }
        shape.offset = source.offset - body.center;
        shape.rotation = normalize(source.rotation);
        shape.body = index;
        shape.next = body.first_shape;
        shape.radius = length(shape.offset) + outer_radius(shape);
        shape.material = source.material;
        body.radius = shape.radius > body.radius ? shape.radius : body.radius;
        body.first_shape = number;

        const ShapeBounds bounds = shape_bounds(shape, record);
        fat_boxes_[number] = moves ? grow_box(bounds, outer_radius(shape), record.velocity) : fixed_box(bounds);
        (moves ? moving_tree_ : static_tree_).insert(number);
        moved_.set(number);
    }
    return {index, body.generation};
}

void World::destroy_body(BodyId id) {
    WIMBLE_CHECK(is_valid(id), "body %u (generation %u) does not exist", id.index, id.generation);
    Body& body = bodies_[id.index];
    const bool sleeps = is_asleep(id.index);
    joints_.for_each_of(bodies_, id.index, [this](u32, u32 other) { request_wake(other); });
    contacts_.for_each_of(id.index, [this, id](u32 index) {
        const ContactPair& pair = contacts_.pair(index);
        if (pair.point_count != 0) {
            request_wake(pair.body_a == id.index ? pair.body_b : pair.body_a);
        }
    });
    while (body.first_joint != no_index) {
        joints_.remove(body.first_joint / 2, bodies_);
    }
    contacts_.remove_all_of(id.index);
    BoxTree& tree = body.type == BodyType::fixed ? static_tree_ : sleeps ? sleeping_tree_ : moving_tree_;
    for (u32 number = body.first_shape; number != no_index;) {
        const u32 next = shapes_[number].next;
        mesh_shape_count_ -= shapes_[number].type == ShapeType::mesh ? 1u : 0u;
        tree.remove(number);
        moved_.reset(number);
        if (waiting_.test(number)) {
            waiting_.reset(number);
            --waiting_count_;
        }
        shape_pool_.give_back(number);
        number = next;
    }
    if (sleeps) {
        // Halkadan çıkar. Tek başına uyuyorsa kendisine bağlıdır.
        const IslandLink link = island_links_[id.index];
        island_links_[link.previous].next = link.next;
        island_links_[link.next].previous = link.previous;
        SleepingIsland& island = sleeping_islands_[link.island];
        if (island.waiting == id.index) {
            island.waiting = no_index;
        }
        if (--island.size == 0) {
            sleeping_island_pool_.give_back(link.island);
        }
        request_wake(link.next);
        wake_requests_.reset(id.index);
        --sleeping_count_;
    } else if (body.type != BodyType::fixed) {
        const u32 place = solver_index_[id.index];
        const u32 last = awake_bodies_[--awake_count_];
        awake_bodies_[place - 1] = last;
        solver_index_[last] = place;
    }
    ++body.generation;
    // Nesli başa dönen yuva yeniden kullanılmaz.
    if (body.generation != 0) {
        body_pool_.give_back(id.index);
    }
}

JointId World::create_joint(const SphericalDesc& desc) {
    WIMBLE_CHECK(desc.cone >= 0.0f && desc.cone <= half_turn && desc.twist >= 0.0f && desc.twist <= half_turn,
                 "joint limits must be between 0 and pi: %g, %g", static_cast<f64>(desc.cone),
                 static_cast<f64>(desc.twist));
    Joint joint{};
    joint.type = JointType::spherical;
    joint.anchor_a = desc.anchor_a;
    joint.anchor_b = desc.anchor_b;
    joint.frame_a = desc.frame_a;
    joint.frame_b = desc.frame_b;
    joint.cone = angle_limit(desc.cone);
    joint.lower = -angle_limit(desc.twist);
    joint.upper = angle_limit(desc.twist);
    joint.friction_torque = desc.friction_torque;
    return add_joint(joint, desc.a, desc.b);
}

JointId World::create_joint(const HingeDesc& desc) {
    WIMBLE_CHECK(desc.lower >= -half_turn && desc.lower <= desc.upper && desc.upper <= half_turn,
                 "hinge limits must be ordered and between -pi and pi: %g, %g", static_cast<f64>(desc.lower),
                 static_cast<f64>(desc.upper));
    Joint joint{};
    joint.type = JointType::hinge;
    joint.anchor_a = desc.anchor_a;
    joint.anchor_b = desc.anchor_b;
    // Açı, aralığın ortasından ölçülür: pi'den -pi'ye atladığı yer yasak bölgenin ortasına düşer. Yoksa pi'yi biraz
    // aşan kapak, yasak yarıdan geçerek alt sınıra savrulurdu.
    const SinCos turn = sin_cos(0.25f * (desc.lower + desc.upper));
    joint.frame_a = desc.frame_a * Quat{0.0f, turn.sin, 0.0f, turn.cos};
    joint.frame_b = desc.frame_b;
    const bool turns_freely = desc.lower <= -half_turn && desc.upper >= half_turn;
    joint.upper = turns_freely ? free_angle : 0.5f * (desc.upper - desc.lower);
    joint.lower = -joint.upper;
    joint.friction_torque = desc.friction_torque;
    return add_joint(joint, desc.a, desc.b);
}

JointId World::add_joint(Joint& joint, BodyId a, BodyId b) {
    WIMBLE_CHECK(is_valid(a) && is_valid(b), "joint needs two bodies that exist");
    WIMBLE_CHECK(a.index != b.index && (is_dynamic(a.index) || is_dynamic(b.index)),
                 "joint needs two different bodies, at least one of them dynamic");
    WIMBLE_CHECK(is_finite(joint.anchor_a) && is_finite(joint.anchor_b), "joint anchor is not finite");
    WIMBLE_CHECK(is_unit(joint.frame_a) && is_unit(joint.frame_b), "joint frame is not a unit quaternion");
    WIMBLE_CHECK(joint.friction_torque >= 0.0f && std::isfinite(joint.friction_torque),
                 "joint friction torque must be finite and not negative: %g", static_cast<f64>(joint.friction_torque));
    joint.anchor_a = joint.anchor_a - bodies_[a.index].center;
    joint.anchor_b = joint.anchor_b - bodies_[b.index].center;
    joint.frame_a = normalize(joint.frame_a);
    joint.frame_b = normalize(joint.frame_b);
    joint.body_a = a.index;
    joint.body_b = b.index;
    const bool awake = (is_dynamic(a.index) && !is_asleep(a.index)) || (is_dynamic(b.index) && !is_asleep(b.index));
    const u32 index = joints_.add(joint, bodies_, awake);
    if (index == no_index) {
        return {};
    }
    request_wake(a.index);
    request_wake(b.index);
    contacts_.remove_between(a.index, b.index);
    return {index, joints_.joint(index).generation};
}

void World::destroy_joint(JointId id) {
    WIMBLE_CHECK(is_joint_valid(id), "joint %u (generation %u) does not exist", id.index, id.generation);
    const u32 body = joints_.joint(id.index).body_a;
    request_wake(body);
    request_wake(joints_.joint(id.index).body_b);
    joints_.remove(id.index, bodies_);
    // Artık çarpışabilirler: çift ancak kutusu yeniden aranan şekilde bulunur.
    for (u32 number = bodies_[body].first_shape; number != no_index; number = shapes_[number].next) {
        moved_.set(number);
    }
}

bool World::is_valid(BodyId id) const {
    return bodies_ != nullptr && id.index < desc_.max_bodies && (id.generation & 1) != 0 &&
           bodies_[id.index].generation == id.generation;
}

BodyState World::state(BodyId id) const {
    return state_in(records(), id);
}

BodyState World::previous_state(BodyId id) const {
    return state_in(records_[(current_ + 2) % 3], id);
}

BodyState World::state_in(const BodyRecord* copy, BodyId id) const {
    WIMBLE_CHECK(is_valid(id), "body %u (generation %u) does not exist", id.index, id.generation);
    const BodyRecord& record = copy[id.index];
    return {record.position + -rotate(record.rotation, bodies_[id.index].center), record.rotation, record.velocity,
            record.angular_velocity};
}

void World::set_velocity(BodyId id, Vec3 linear, Vec3 angular) {
    WIMBLE_CHECK(is_valid(id), "body %u (generation %u) does not exist", id.index, id.generation);
    WIMBLE_CHECK(bodies_[id.index].type != BodyType::fixed, "fixed body %u cannot have a velocity", id.index);
    WIMBLE_CHECK(is_finite(linear) && is_finite(angular), "body velocity is not finite");
    // Uyuyanı adımlar kopyalamaz: uyanması gecikirse hız hangi kopya okunursa okunsun durmalı.
    const bool sleeps = is_asleep(id.index);
    for (u32 i = 0; i < 3; ++i) {
        if (i == current_ || sleeps) {
            records_[i][id.index].velocity = linear;
            records_[i][id.index].angular_velocity = angular;
        }
    }
    any_quick_ = true;
    cover_motion(id.index);
    request_wake(id.index);
    // Değdiklerini adım uyandırır, eklemle bağlı olanlarla ise teması yoktur.
    if (!is_dynamic(id.index) && is_driven(id.index)) {
        joints_.for_each_of(bodies_, id.index, [this](u32, u32 other) { request_wake(other); });
    }
}

// Hız çift aramadan önce değişti. Büyütülmüş kutu bu adımda gidilecek yeri kapsamazsa çarpılacak cisimle çift ancak
// içine girildikten sonra bulunur. Yavaş cismin şekillerine bakılmaz: kutu şimdiki yeri zaten kapsar.
void World::cover_motion(u32 body) {
    const BodyRecord& record = records()[body];
    const Vec3 ahead = step_ahead(record.velocity);
    if (ahead.x == 0.0f && ahead.y == 0.0f && ahead.z == 0.0f) {
        return;
    }
    BoxTree& tree = is_asleep(body) ? sleeping_tree_ : moving_tree_;
    for (u32 number = bodies_[body].first_shape; number != no_index; number = shapes_[number].next) {
        const ShapeBounds bounds = shape_bounds(shapes_[number], record);
        if (!stays_inside(fat_boxes_[number], bounds, ahead)) {
            fat_boxes_[number] = grow_box(bounds, outer_radius(shapes_[number]), record.velocity);
            moved_.set(number);
            tree.mark_grown(number);
        }
    }
}

void World::set_material(u8 number, const Material& value) {
    WIMBLE_CHECK(bodies_ != nullptr, "physics world is not initialized");
    WIMBLE_CHECK(number < max_materials, "material %u is outside the table", static_cast<u32>(number));
    // Sonsuz sürtünme, yükü sıfır olan temasta NaN üretirdi.
    WIMBLE_CHECK(value.friction >= 0.0f && std::isfinite(value.friction) && value.restitution >= 0.0f &&
                     std::isfinite(value.restitution),
                 "friction and restitution must be finite and not negative: %g, %g",
                 static_cast<f64>(value.friction), static_cast<f64>(value.restitution));
    WIMBLE_CHECK(value.friction_combine <= MaterialCombine::maximum &&
                     value.restitution_combine <= MaterialCombine::maximum,
                 "material %u has an unknown combine rule", static_cast<u32>(number));
    materials_[number] = value;
}

void World::set_body_material(BodyId id, u8 number) {
    WIMBLE_CHECK(is_valid(id), "body %u (generation %u) does not exist", id.index, id.generation);
    WIMBLE_CHECK(number < max_materials, "material %u is outside the table", static_cast<u32>(number));
    for (u32 shape = bodies_[id.index].first_shape; shape != no_index; shape = shapes_[shape].next) {
        shapes_[shape].material = number;
    }
    contacts_.for_each_of(id.index, [this, id](u32 index) {
        ContactPair& pair = contacts_.pair(index);
        pair.allowed_motion = -1.0f; // yüzey numarayı ancak yeniden hesaplanınca alır
        if (pair.point_count != 0) {
            request_wake(pair.body_a == id.index ? pair.body_b : pair.body_a);
        }
    });
    request_wake(id.index);
}

void World::move_body(u32 index, const DVec3& position, const Quat& rotation) {
    check_position(position);
    WIMBLE_CHECK(is_unit(rotation), "body rotation is not a unit quaternion");
    const Body& body = bodies_[index];
    const bool moves = body.type != BodyType::fixed;
    // Eski yerinde ona yaslananlar.
    contacts_.for_each_of(index, [this, index](u32 number) {
        const ContactPair& pair = contacts_.pair(number);
        if (pair.point_count != 0) {
            request_wake(pair.body_a == index ? pair.body_b : pair.body_a);
        }
    });
    joints_.for_each_of(bodies_, index, [this](u32, u32 other) { request_wake(other); });
    request_wake(index);

    const Quat unit = normalize(rotation);
    const DVec3 center = position + rotate(unit, body.center);
    for (BodyRecord* const copy : records_) {
        copy[index].position = center;
        copy[index].rotation = unit;
    }
    const BodyRecord& record = records()[index];
    BoxTree& tree = !moves ? static_tree_ : is_asleep(index) ? sleeping_tree_ : moving_tree_;
    for (u32 number = body.first_shape; number != no_index; number = shapes_[number].next) {
        const ShapeBounds bounds = shape_bounds(shapes_[number], record);
        tree.remove(number);
        fat_boxes_[number] = moves ? grow_box(bounds, outer_radius(shapes_[number]), record.velocity) : fixed_box(bounds);
        tree.insert(number);
        moved_.set(number);
    }
    // Yeni yerinde değdikleri. Çifti olmayanı find_pairs uyandırır; çifti olan uyuyana ise orada bakılmaz, yoksa yer
    // bulamadığı için yeniden aranan zemin üstündekileri uyandırırdı.
    contacts_.for_each_of(index, [this, index](u32 number) {
        const ContactPair& pair = contacts_.pair(number);
        const u32 other = pair.body_a == index ? pair.body_b : pair.body_a;
        if (pair.point_count == 0 && is_asleep(other) &&
            are_touching(all_shapes_[pair.shape_a], all_shapes_[pair.shape_b], records()[pair.body_a],
                         records()[pair.body_b])) {
            request_wake(other);
        }
    });
    placed_.set(index);
    has_placed_ = true;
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

void World::step(JobSystem& jobs) {
    WIMBLE_CHECK(bodies_ != nullptr, "physics world is not initialized");
    const u64 start = platform::now_ns();
    stats_ = {};
    worker_count_ = jobs.worker_count();
    ++step_index_;
    for (u32 i = 0; i < worker_count_; ++i) {
        workers_[i] = {};
        workers_[i].staged_surface = no_index;
    }
    staged_cursor_.store(0, std::memory_order_relaxed);

    if (has_placed_) {
        placed_.clear(body_pool_.end());
        has_placed_ = false;
    }
    search_started_ = false;
    any_held_ = false;
    apply_requests();
    any_quick_ = any_quick_ || request_parts_ != 0;
    begin_events();
    retry_dropped_pairs();
    apply_tile_changes();

    solver_ = {records(),
               bodies_,
               awake_bodies_,
               awake_count_,
               desc_.gravity,
               substep_dt_,
               solver_bodies_,
               inertias_,
               gyroscopic_inertias_,
               gyroscopic_lanes_};
    // F yükü altındaki temas, alt adım sayısından bağımsız olarak F / (m w^2) kadar gömülü durur; m çiftin temas
    // noktasındaki etkin kütlesidir. 30 Hz'te yığının altındaki 1,7 kg'lık kolda bu 4 cm'yi bulur. Sertliğin üst sınırı
    // yığınların kararlılığıdır (tuning.h).
    const f32 substep_rate = 1.0f / substep_dt_;
    const f32 contact_hertz = limit_hertz(substep_rate * tuning::contact_hertz_ratio);
    const Softness between_dynamic = make_softness(contact_hertz, tuning::contact_damping, substep_dt_);
    f32 stiffening = substep_rate * tuning::deep_hertz_ratio / contact_hertz;
    stiffening = stiffening < 1.0f ? 1.0f : stiffening;
    stiffening = stiffening > tuning::max_deep_stiffening ? tuning::max_deep_stiffening : stiffening;
    contact_sources_ = {records(),
                        inertias_,
                        solver_index_,
                        between_dynamic,
                        make_softness(60.0f, 5.0f, substep_dt_),
                        substep_rate,
                        materials_,
                        between_dynamic.bias_rate * (stiffening * stiffening - 1.0f)};

    const f32 joint_hertz = limit_hertz(substep_rate * tuning::joint_hertz_ratio);
    joint_sources_ = {records(), inertias_, solver_index_,
                      make_softness(joint_hertz, tuning::joint_damping, substep_dt_), substep_dt_};
    joints_.update_groups();

    runner_.begin(worker_count_);
    // Adımların arasında uyandırılan cismin çiftleri bu adımda aranmalı: hızlandırılmış ya da karosu yeni gelmiş olabilir.
    if (sleeping_count_ == 0 || !wake_islands()) {
        start_search(0, 1, 0);
    }
    const u64 stages_start = platform::now_ns();
    runner_.run(jobs);
    const u64 stages_done = platform::now_ns();
    current_ = (current_ + 1) % 3;

    for (u32 i = 0; i < worker_count_; ++i) {
        stats_.manifolds += workers_[i].manifolds;
        stats_.reused_manifolds += workers_[i].reused_manifolds;
        stats_.points += workers_[i].points;
        stats_.dropped_manifolds += workers_[i].unlisted_surfaces; // yer açarken ve çözücüde düşenlere eklenir
    }
    const u64 end = platform::now_ns();

    const u64 outside_stages = (stages_start - start) + (end - stages_done);
    stats_.awake_bodies = awake_count_;
    stats_.sleeping_bodies = sleeping_count_;
    stats_.joints = joints_.awake_count();
    stats_.pairs = contacts_.live_count();
    stats_.tree_ns = outside_stages + runner_.phase_ns(phase_tree);
    stats_.pairs_ns =
        runner_.phase_ns(phase_pairs) + runner_.phase_ns(phase_new_pairs) + runner_.phase_ns(phase_fill_pairs);
    stats_.contacts_ns = runner_.phase_ns(phase_contacts);
    stats_.colors_ns = runner_.phase_ns(phase_colors) + runner_.phase_ns(phase_color_changes);
    stats_.prepare_ns = runner_.phase_ns(phase_prepare);
    stats_.joints_ns = runner_.phase_ns(phase_joints);
    stats_.solve_ns = runner_.phase_ns(phase_solve);
    stats_.finish_ns = runner_.phase_ns(phase_finish);
    stats_.events_ns = runner_.phase_ns(phase_events) + runner_.phase_ns(phase_event_lists);
    stats_.sleep_ns = runner_.phase_ns(phase_sleep) +runner_.phase_ns(phase_sleep_lists);
    stats_.total_ns = end - start;
    stats_.serial_ns = outside_stages + runner_.phase_ns(phase_new_pairs) + runner_.phase_ns(phase_colors) +
                       runner_.phase_ns(phase_sleep_lists) + runner_.phase_ns(phase_event_lists);
    stats_.yields = runner_.yields();
}

// Bundan sonraki aşamaları update_pairs ve ardından gelen tek parçalılar ekler.
void World::start_search(u32, u32, u32) {
    search_started_ = true;
    if (has_forces_) {
        apply_forces();
    }
    collect_moved_shapes();
    runner_.set_phase(phase_tree);
    if (desc_.has_tiles) {
        runner_.add(&World::stage<&World::find_suspended>, this, awake_count_, suspend_grain);
    }
    if (static_tree_.is_stale()) {
        add_tree_stages(static_tree_);
    }
    if (sleeping_tree_.needs_update()) {
        add_tree_stages(sleeping_tree_);
    }
    if (moving_tree_.needs_update()) {
        add_tree_stages(moving_tree_);
    }
    runner_.set_phase(phase_pairs);
    runner_.add(&World::stage<&World::find_pairs>, this, searched_count_, find_grain);
    runner_.set_phase(phase_new_pairs);
    runner_.add(&World::stage<&World::update_pairs>, this, 1, 1);
}

// --- Ağaçlar ---

void World::add_tree_stages(BoxTree& tree) {
    if (tree.needs_build()) {
        tree.add_build_stages(runner_, fat_boxes_, new_pairs_, sort_scratch_);
    } else {
        tree.add_refit_stages(runner_, fat_boxes_);
    }
}

// Kutular yazıldıktan sonra.
void World::finish_step(u32, u32, u32) {
    drop_extra_surfaces();
    u32 lively = 0;
    u32 quick = 0;
    for (u32 i = 0; i < worker_count_; ++i) {
        quick += workers_[i].quick_bodies;
        stats_.moved_shapes += workers_[i].moved_shapes;
        stats_.swept_bodies += workers_[i].swept_bodies;
        stats_.lifted_bodies += workers_[i].lifted_bodies;
        lively += workers_[i].lively_bodies;
    }
    any_quick_ = quick != 0; // sonraki adım için
    // Durulmuş sahne kayıt aramaz.
    if (lively != 0) {
        add_event_stages();
    } else {
        end_step(0, 1, 0);
    }
}

void World::end_step(u32, u32, u32) {
    u32 rested = 0;
    u32 lively = 0;
    for (u32 i = 0; i < worker_count_; ++i) {
        rested += workers_[i].rested_bodies;
        lively += workers_[i].lively_bodies;
    }
    if (lively != 0) {
        lively_.clear(body_pool_.end());
    }
    if (rested != 0 && step_index_ % sleep_interval == 0) {
        add_island_stages(); // ağaçları onların sonuncusu yeniler
    } else {
        update_trees();
    }
}

void World::update_trees() {
    runner_.set_phase(phase_tree);
    if (stats_.moved_shapes != 0 || moving_tree_.is_stale()) {
        moving_tree_.count_moves(stats_.moved_shapes);
        add_tree_stages(moving_tree_);
    }
    if (sleeping_tree_.is_stale()) {
        add_tree_stages(sleeping_tree_);
    }
}

// --- Karolar ---

bool World::set_tile(i32 x, i32 z, const Tile* tile) {
    WIMBLE_CHECK(bodies_ != nullptr && desc_.has_tiles, "physics world is not set up for tiles");
    WIMBLE_CHECK(x >= -max_tile && x <= max_tile && z >= -max_tile && z <= max_tile, "tile %d, %d is out of range", x,
                 z);
    const u32 slot = tile_slot(x, z);
    u32 waiting = 0;
    while (waiting < tile_change_count_ &&
           tile_slot(tile_changes_[waiting].place.x, tile_changes_[waiting].place.z) != slot) {
        ++waiting;
    }
    const bool is_waiting = waiting < tile_change_count_;
    const bool taken = (is_waiting ? tile_changes_[waiting].tile : tiles_[slot]) != nullptr;
    const TilePlace holder = is_waiting ? tile_changes_[waiting].place : tile_places_[slot];
    const bool by_other = taken && (holder.x != x || holder.z != z);
    if (tile == nullptr && (!taken || by_other)) {
        return true; // zaten yok
    }
    if (by_other) {
        return false;
    }
    // Aynı yuvanın iki isteği birleşir: uygulanan hep sonuncusudur.
    tile_changes_[waiting] = {{x, z}, tile};
    tile_change_count_ += is_waiting ? 0u : 1u;
    return true;
}

bool World::is_tile_used(const Tile* tile) const {
    if (tile == nullptr) {
        return false;
    }
    for (const Tile* const placed : tiles_) {
        if (placed == tile) {
            return true;
        }
    }
    for (u32 i = 0; i < tile_change_count_; ++i) {
        if (tile_changes_[i].tile == tile) {
            return true;
        }
    }
    return false;
}

f32 World::terrain_height(f64 x, f64 z) const {
    const i32 tile_x = tile_coordinate(x);
    const i32 tile_z = tile_coordinate(z);
    if (!has_tile(tile_x, tile_z) || !tiles_[tile_slot(tile_x, tile_z)]->has_terrain) {
        return -std::numeric_limits<f32>::infinity();
    }
    return tiles_[tile_slot(tile_x, tile_z)]->terrain.height_at(static_cast<f32>(x - tile_corner(tile_x)),
                                                                static_cast<f32>(z - tile_corner(tile_z)));
}

bool World::has_tile(i32 x, i32 z) const {
    const u32 slot = tile_slot(x, z);
    return tiles_[slot] != nullptr && tile_places_[slot].x == x && tile_places_[slot].z == z;
}

bool World::has_ground(u32 body) const {
    const DVec3& position = records()[body].position;
    return has_tile(tile_coordinate(position.x), tile_coordinate(position.z));
}

bool World::is_on_new_tile(u32 body) const {
    const f64 reach = static_cast<f64>(bodies_[body].radius + contact_margin);
    for (u32 i = 0; i < new_tile_count_; ++i) {
        const Tile& tile = *tiles_[new_tiles_[i]];
        const DVec3 p = records()[body].position - records()[desc_.max_bodies + new_tiles_[i]].position;
        if (p.x + reach >= tile.lower.x && p.x - reach <= tile.upper.x && p.y + reach >= tile.lower.y &&
            p.y - reach <= tile.upper.y && p.z + reach >= tile.lower.z && p.z - reach <= tile.upper.z) {
            return true;
        }
    }
    return false;
}

// Adımın başında, tek çekirdekte. Karo gelmeyen adımda bedeli yoktur.
void World::apply_tile_changes() {
    new_tile_count_ = 0;
    if (tile_change_count_ == 0) {
        return;
    }
    const u32 count = tile_change_count_ < tile_changes_per_step ? tile_change_count_ : tile_changes_per_step;
    for (u32 i = 0; i < count; ++i) {
        const TileChange change = tile_changes_[i];
        const u32 slot = tile_slot(change.place.x, change.place.z);
        const u32 body = desc_.max_bodies + slot;
        const bool replaced = tiles_[slot] != nullptr;
        tiles_[slot] = change.tile;
        tile_places_[slot] = change.place;
        tile_count_ += change.tile != nullptr ? 1u : 0u;
        tile_count_ -= replaced ? 1u : 0u;
        if (replaced) {
            // Merkezi başka karoda olan düşebilir, kalanı karo dönene kadar uyur.
            contacts_.for_each_of(body, [this, body](u32 index) {
                const ContactPair& pair = contacts_.pair(index);
                const u32 other = pair.body_a == body ? pair.body_b : pair.body_a;
                if (pair.point_count != 0 && has_ground(other)) {
                    request_wake(other);
                }
            });
            contacts_.remove_all_of(body);
        }
        if (change.tile != nullptr) {
            BodyRecord record{};
            record.position = {tile_corner(change.place.x), 0.0, tile_corner(change.place.z)};
            record.rotation = {0.0f, 0.0f, 0.0f, 1.0f};
            for (BodyRecord* const copy : records_) {
                copy[body] = record;
            }
            new_tiles_[new_tile_count_++] = slot;
        }
    }
    tile_change_count_ -= count;
    for (u32 i = 0; i < tile_change_count_; ++i) {
        tile_changes_[i] = tile_changes_[i + count];
    }
    if (new_tile_count_ == 0) {
        return;
    }
    for (u32 body = 0; body < body_pool_.end(); ++body) {
        if ((bodies_[body].generation & 1) != 0 && is_asleep(body) && is_on_new_tile(body)) {
            request_wake(body);
        }
    }
    // Çift ancak kutusu yeniden aranan şekilde bulunur.
    for (u32 i = 0; i < awake_count_; ++i) {
        for (u32 number = bodies_[awake_bodies_[i]].first_shape; number != no_index; number = shapes_[number].next) {
            moved_.set(number);
        }
    }
}

// Temastan önce: tahmin, kimin yerinde duracağını bilmeli.
void World::find_suspended(u32 begin, u32 end, u32 worker) {
    u32 count = 0;
    for (u32 i = begin; i < end; ++i) {
        const u32 index = awake_bodies_[i];
        if (!is_dynamic(index)) {
            continue;
        }
        const bool suspended = !has_ground(index);
        // Değişmeyene yazılmaz, gövdeyi az sonra başka çekirdekler okuyacak.
        if (bodies_[index].suspended != suspended) {
            bodies_[index].suspended = suspended;
        }
        count += suspended ? 1u : 0u;
    }
    workers_[worker].suspended_bodies += count;
}

void World::hold_suspended(u32 begin, u32 end) {
    for (u32 i = begin; i < end && i < awake_count_; ++i) {
        if (bodies_[awake_bodies_[i]].suspended) {
            solver_bodies_[i + 1].velocity = {};
            solver_bodies_[i + 1].angular_velocity = {};
            solver_bodies_[i + 1].gravity = 0.0f;
            inertias_[i + 1] = {};
        }
    }
}

// Kutu ve küre karonun köşesine göre, iki şeklin payıyla. Küre, dünyadakinin f32'ye yuvarlanmış ortasını izler.
Aabb World::box_in_tile(const Aabb& box, u32 slot) const {
    constexpr f32 pad = 0.5f * contact_margin + 1e-4f;
    const DVec3& corner = records()[desc_.max_bodies + slot].position;
    const auto shifted = [](f32 value, f64 origin) { return static_cast<f32>(static_cast<f64>(value) - origin); };
    Aabb result{};
    result.lower = {shifted(box.lower.x, corner.x) - pad, box.lower.y - pad, shifted(box.lower.z, corner.z) - pad};
    result.upper = {shifted(box.upper.x, corner.x) + pad, box.upper.y + pad, shifted(box.upper.z, corner.z) + pad};
    const Vec3 middle = (result.lower + result.upper) * 0.5f;
    result.sphere_radius = box.sphere_radius + distance_to_center(box, corner + middle) + pad;
    return result;
}

// visit(şekil numarası). Parçalar karonun dışına taşabildiği için bitişik karolara da bakılır.
template <class F>
void World::query_tiles(const Aabb& box, const F& visit) const {
    const i32 end_x = tile_coordinate(static_cast<f64>(box.upper.x)) + 1;
    const i32 end_z = tile_coordinate(static_cast<f64>(box.upper.z)) + 1;
    for (i32 z = tile_coordinate(static_cast<f64>(box.lower.z)) - 1; z <= end_z; ++z) {
        for (i32 x = tile_coordinate(static_cast<f64>(box.lower.x)) - 1; x <= end_x; ++x) {
            if (has_tile(x, z)) {
                const u32 slot = tile_slot(x, z);
                tiles_[slot]->query(box_in_tile(box, slot),
                                    [&](u32 shape) { visit(tile_shape_number(slot, shape)); });
            }
        }
    }
}

// Kutusu bu adımda değişmiş çiftin iki şekli artık ayrı mı. Karonun şekli için ölçü query_tiles'ınkiyle aynıdır.
bool World::has_left(const ContactPair& pair) const {
    const bool a_in_tile = is_tile_shape(pair.shape_a);
    if (!a_in_tile && !is_tile_shape(pair.shape_b)) {
        const Aabb& a = fat_boxes_[pair.shape_a];
        const Aabb& b = fat_boxes_[pair.shape_b];
        return (searched_.test(pair.shape_a) || searched_.test(pair.shape_b)) &&
               !(overlaps(a, b) && spheres_overlap(a, b));
    }
    const u32 number = a_in_tile ? pair.shape_b : pair.shape_a;
    const u32 other = a_in_tile ? pair.shape_a : pair.shape_b;
    const u32 slot = slot_of_tile_shape(other);
    return searched_.test(number) &&
           !tiles_[slot]->touches(place_in_tile(other), box_in_tile(fat_boxes_[number], slot));
}

// --- Çift arama ---

void World::search_later(u32 shape) {
    if (!waiting_.test(shape)) {
        waiting_.set(shape);
        ++waiting_count_;
    }
}

// Dolu dünyada bekleyenlerin hepsi her adım aranmasın diye sırayla, azar azar.
void World::retry_dropped_pairs() {
    if (waiting_count_ == 0) {
        return;
    }
    const u32 words = AtomicBits::words_for(shape_pool_.end());
    u32 left = min_pair_retries + contacts_.available() / pairs_per_shape;
    for (u32 i = 0; i < words && left != 0; ++i) {
        waiting_cursor_ = waiting_cursor_ < words ? waiting_cursor_ : 0;
        u64 shapes = waiting_.word(waiting_cursor_);
        for (; shapes != 0 && left != 0; shapes &= shapes - 1) {
            const u32 number = waiting_cursor_ * 64 + static_cast<u32>(std::countr_zero(shapes));
            waiting_.reset(number);
            moved_.set(number);
            --waiting_count_;
            --left;
        }
        if (shapes == 0) {
            ++waiting_cursor_;
        }
    }
}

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

// Bu adımın listesi baştan alınır: moved_ aynı adımın sonunda yeniden dolar.
void World::collect_moved_shapes() {
    const u32 end = shape_pool_.end();
    moved_.move_to(searched_, end);
    searched_count_ = 0;
    searched_.for_each(end, [this](u32 number) { shape_list_[searched_count_++] = number; });
    new_pair_cursor_.store(0, std::memory_order_relaxed);
    new_pair_overflow_.store(0, std::memory_order_relaxed);
}

void World::find_pairs(u32 begin, u32 end, u32 worker) {
    WorkerData& data = workers_[worker];
    for (u32 i = begin; i < end; ++i) {
        const u32 number = shape_list_[i];
        const u32 body = shapes_[number].body;
        const bool moves_freely = is_dynamic(body);
        const bool has_joints = bodies_[body].first_joint != no_index;
        const auto visit = [&](u32 other) {
            // Köşeden köşeye bakan kutular örtüşse de içlerindeki şekiller uzaktır.
            if (!spheres_overlap(fat_boxes_[number], fat_boxes_[other])) {
                return;
            }
            const u32 other_body = shapes_[other].body;
            if (other_body == body || (!moves_freely && !is_dynamic(other_body))) {
                return;
            }
            if (has_joints && joints_.connects(bodies_, body, other_body)) {
                return;
            }
            // İkisi de aranıyorsa çifti küçük numaralı yazar.
            if (other < number && searched_.test(other)) {
                return;
            }
            const u64 key = pair_key(number, other);
            if (contacts_.has(key)) {
                return;
            }
            // Uyuyanın yanına sabit cisim konmuş ya da iki uyuyanın eklemi silinmiş. Uyanık gövdesi olmayan çift
            // kurulmaz, değiyorlarsa uyanmaları istenir. Uyanan gövdenin çiftleri yeniden arandığı için bu şekil bir
            // daha aranmaz.
            if (solver_index_[body] == 0 && solver_index_[other_body] == 0) {
                if (are_touching(shapes_[number], shapes_[other], records()[body], records()[other_body])) {
                    request_wake(body);
                    request_wake(other_body);
                }
                return;
            }
            push_new_pair(data, key);
        };
        moving_tree_.query(fat_boxes_[number], visit);
        sleeping_tree_.query(fat_boxes_[number], visit);
        if (moves_freely) {
            static_tree_.query(fat_boxes_[number], visit);
        }
        if (moves_freely && tile_count_ != 0) {
            query_tiles(fat_boxes_[number], [&](u32 other) {
                const u64 key = pair_key(number, other);
                if (contacts_.has(key)) {
                    return;
                }
                if (solver_index_[body] != 0) {
                    push_new_pair(data, key);
                } else if (are_touching(shapes_[number], all_shapes_[other], records()[body],
                                        records()[all_shapes_.body_of(other)])) {
                    request_wake(body);
                }
            });
        }
    }
}

void World::update_pairs(u32, u32, u32) {
    for (u32 i = 0; i < worker_count_; ++i) {
        any_held_ = any_held_ || workers_[i].suspended_bodies != 0;
    }
    if (new_pair_overflow_.load(std::memory_order_relaxed) != 0) {
        // Hangi çiftlerin sığdığı zamanlamaya bağlı kaldı. Tek çekirdekte, sabit sırayla yeniden.
        for (u32 i = 0; i < worker_count_; ++i) {
            workers_[i].new_pair_next = 0;
            workers_[i].new_pair_end = 0;
        }
        new_pair_cursor_.store(0, std::memory_order_relaxed);
        new_pair_overflow_.store(0, std::memory_order_relaxed);
        find_pairs(0, searched_count_, 0);
        // Listeye sığmayan çift hangi şeklinse o yeniden aranmalı. İlk taşma yalnızca worker'ların yarım bıraktığı
        // parçalardan geldiyse şimdi hepsi sığmıştır: beklemeye yazılan, worker sayısına bağlı olmamalı.
        for (u32 i = 0; i < searched_count_ && new_pair_overflow_.load(std::memory_order_relaxed) != 0; ++i) {
            search_later(shape_list_[i]);
        }
    }

    for (u32 i = 0; i < worker_count_; ++i) {
        for (u32 slot = workers_[i].new_pair_next; slot < workers_[i].new_pair_end; ++slot) {
            new_pairs_[slot] = no_key;
        }
    }
    const u32 cursor = new_pair_cursor_.load(std::memory_order_relaxed);
    const u32 written = cursor < new_pair_capacity_ ? cursor : new_pair_capacity_;
    new_pair_count_ = 0;
    for (u32 i = 0; i < written; ++i) {
        if (new_pairs_[i] != no_key) {
            new_pairs_[new_pair_count_++] = new_pairs_[i];
        }
    }
    if (new_pair_count_ == 0) {
        add_contact_stages();
        return;
    }
    runner_.set_phase(phase_fill_pairs);
    new_pair_sort_.add_stages(runner_, new_pairs_, sort_scratch_, new_pair_count_);
    runner_.set_phase(phase_new_pairs);
    runner_.add(&World::stage<&World::number_new_pairs>, this, 1, 1);
}

// Numaralar tek çekirdekte, topluca ayrılır; çiftlerin kendisini bütün worker'lar doldurur.
void World::number_new_pairs(u32, u32, u32) {
    if (contacts_.available() < new_pair_count_) {
        new_pair_count_ = choose_new_pairs(new_pair_count_);
    }
    stats_.new_pairs = new_pair_count_;
    reserved_pairs_ = contacts_.reserve(new_pair_count_);
    runner_.set_phase(phase_fill_pairs);
    runner_.add(&World::stage<&World::fill_new_pairs>, this, new_pair_count_, fill_grain);
    add_contact_stages();
}

void World::fill_new_pairs(u32 begin, u32 end, u32) {
    for (u32 i = begin; i < end; ++i) {
        contacts_.fill(reserved_pairs_, i, new_pairs_[i], all_shapes_);
    }
}

// Yer yetmiyor. Zeminden düşmek iç içe geçmekten kötüdür: önce hareketsiz cisimle olanlar alınır, onlar da sığmazsa en
// büyük numaralı hareketli çiftler çıkarılır. Alınanlar new_pairs_'in başına gelir, dönen onların sayısıdır.
u32 World::choose_new_pairs(u32 count) {
    u32 kept = 0;
    u32 rest = 0;
    for (u32 i = 0; i < count; ++i) {
        const u64 key = new_pairs_[i];
        const bool both_dynamic = is_dynamic(all_shapes_.body_of(static_cast<u32>(key >> 32))) &&
                                  is_dynamic(all_shapes_.body_of(static_cast<u32>(key)));
        if (both_dynamic) {
            sort_scratch_[rest++] = key;
        } else {
            new_pairs_[kept++] = key;
        }
    }
    std::memcpy(new_pairs_ + kept, sort_scratch_, rest * sizeof(u64));

    for (u32 index = contacts_.end(); index-- > 0 && contacts_.available() < kept;) {
        const ContactPair& pair = contacts_.pair(index);
        // Uyuyanlarınki kalır: grup temaslarıyla birlikte uyanmalı.
        if (pair.shape_a == no_index || !contacts_.is_live(index) || !is_dynamic(pair.body_a) ||
            !is_dynamic(pair.body_b)) {
            continue;
        }
        search_later(pair.shape_a);
        contacts_.remove(index);
        ++stats_.dropped_pairs;
    }

    const u32 accepted = contacts_.available() < count ? contacts_.available() : count;
    for (u32 i = accepted; i < count; ++i) {
        search_later(static_cast<u32>(new_pairs_[i] >> 32));
        ++stats_.dropped_pairs;
    }
    return accepted;
}

void World::add_contact_stages() {
    runner_.set_phase(phase_contacts);
    runner_.add(&World::stage<&World::collide_pairs>, this, (contacts_.live_count() + 7) / 8, pair_blocks_per_part);
    runner_.set_phase(phase_colors);
    runner_.add(&World::stage<&World::place_new_surfaces>, this, 1, 1);
}

// --- Temas ---

void World::count_contact(WorkerData& data, const ContactPair& pair, bool reused) {
    if (pair.point_count != 0) {
        const u32 surfaces = pair.surface_count();
        data.manifolds += surfaces;
        data.reused_manifolds += reused ? surfaces : 0u;
        data.points += pair.point_count;
        if (sleeping_count_ != 0) {
            wake_touched(pair);
        }
    }
}

// Yeniden hesaplanan yüzey çözücüye girecekse ya da noktası kalmadıysa. Noktasız yuvayı update_colors geri verir.
void World::mark_surface(u32 manifold) {
    const Manifold& surface = contacts_.manifold(manifold);
    if (surface.point_count == 0 || surface.slot == no_index) {
        changed_.set(manifold);
    }
}

void World::finish_mesh_pair(WorkerData& data, ContactPair& pair, bool reused) {
    if (!reused) {
        contacts_.for_each_manifold(pair, [this](u32 index) { mark_surface(index); });
        contacts_.cut_chain(pair);
    }
    count_contact(data, pair, reused);
}

// Temas hesabının gördüğü kayıt. Yerinde tutulan gövdenin hızı sonrası için saklanır: tahmin onu görse gövde komşusuna
// varacak sanılır, uyuyan komşu her adım yeniden uyandırılırdı.
const BodyRecord& World::contact_record(u32 body, BodyRecord& copy) const {
    const BodyRecord& record = records()[body];
    if (!any_held_ || !is_held(body)) {
        return record;
    }
    copy = record;
    copy.velocity = {};
    copy.angular_velocity = {};
    return copy;
}

// Yüzeyi olmayan çift. Yer ancak değince harcanır, değmezse worker onu sonraki çifte saklar.
void World::refresh_new_pair(WorkerData& data, u32 index) {
    ContactPair& pair = contacts_.pair(index);
    BodyRecord copies[2];
    const BodyRecord& a = contact_record(pair.body_a, copies[0]);
    const BodyRecord& b = contact_record(pair.body_b, copies[1]);
    if (data.staged_surface == no_index) {
        const u32 place = staged_cursor_.fetch_add(1, std::memory_order_relaxed);
        data.staged_surface = place < staged_capacity_ ? place : no_index;
    }
    if (data.staged_surface != no_index) {
        (void)refresh_contact(pair, staged_[data.staged_surface], a, b, all_shapes_);
        if (pair.point_count != 0) {
            pair.manifold = data.staged_surface;
            data.staged_surface = no_index;
            touched_.set(index);
        }
        return;
    }
    // Yer kalmadı. Değen çifte dokunulmaz, finish_new_surfaces aynı hesabı doğrudan kendi yuvasına yapar.
    ContactPair trial = pair;
    Manifold unused{};
    (void)refresh_contact(trial, unused, a, b, all_shapes_);
    if (trial.point_count != 0) {
        touched_.set(index);
    } else {
        pair = trial;
    }
}

// Her kelimenin ilk yuvasını da yazar: yüzeyler paralel taşınır ama numaraları çift sırasında kalır.
u32 World::count_touched_pairs() {
    const u32 words = AtomicBits::words_for(contacts_.end());
    u32 count = 0;
    for (u32 i = 0; i < words; ++i) {
        color_change_first_[i] = count;
        count += static_cast<u32>(std::popcount(touched_.word(i)));
    }
    return count;
}

void World::place_new_surfaces(u32, u32, u32) {
    const u32 end = contacts_.end();
    u32 mesh_surfaces = 0;
    if (mesh_shape_count_ + tile_count_ != 0) {
        grown_.for_each(end, [&](u32 index) {
            const SatCache& chain = contacts_.pair(index).cache;
            mesh_surfaces += static_cast<u32>(chain.b) - chain.a;
        });
    }
    u32 count = count_touched_pairs();
    if (count + mesh_surfaces == 0) {
        remove_ended_pairs(0, 1, 0);
        return;
    }
    if (count + mesh_surfaces > contacts_.available_manifolds()) {
        make_room_for_surfaces(mesh_surfaces);
        count = count_touched_pairs();
    }
    new_surfaces_ = contacts_.take_manifolds(count);
    if (mesh_surfaces != 0) {
        grown_.for_each(end, [this](u32 index) { contacts_.grow(index); });
    }
    runner_.set_phase(phase_contacts);
    runner_.add(&World::stage<&World::finish_new_surfaces>, this, AtomicBits::words_for(end), surface_words_per_part);
    runner_.set_phase(phase_colors);
    runner_.add(&World::stage<&World::remove_ended_pairs>, this, 1, 1);
}

// Yüzey havuzu yetmiyor. Önce hareketsiz cisimle olanlar alır; onlara da yetmezse en büyük numaralı hareketli çiftlerin
// yüzeyi bırakılır. Sığmayan çift değmiyormuş gibi kalır ve her adım yeniden hesaplanır, ama yeniden aranmaz.
void World::make_room_for_surfaces(u32 mesh_surfaces) {
    const u32 end = contacts_.end();
    const auto both_dynamic = [this](const ContactPair& pair) {
        return is_dynamic(pair.body_a) && is_dynamic(pair.body_b);
    };
    // Çift ilk kurulduğu haline döner: staged_'de yer bulup bulmadığı zamanlamaya bağlıdır, izi kalmamalı.
    const auto drop = [this](ContactPair& pair) {
        pair.position = {};
        pair.rotation = {};
        pair.cache = {};
        pair.allowed_motion = -1.0f;
        pair.point_count = 0;
        pair.manifold = no_index;
        ++stats_.dropped_manifolds;
    };

    u32 needed = mesh_surfaces;
    touched_.for_each(end, [&](u32 index) { needed += both_dynamic(contacts_.pair(index)) ? 0u : 1u; });
    for (u32 index = end; index-- > 0 && contacts_.available_manifolds() < needed;) {
        ContactPair& pair = contacts_.pair(index);
        // Yeni değenin manifold'u henüz staged_ içindeki yeridir. Uyuyanlarınki kalır: grup temaslarıyla uyanmalı.
        if (pair.shape_a == no_index || pair.manifold == no_index || touched_.test(index) ||
            !contacts_.is_live(index) || !both_dynamic(pair)) {
            continue;
        }
        contacts_.release_manifold(pair.manifold);
        drop(pair);
    }

    const u32 available = contacts_.available_manifolds();
    u32 fixed_room = available;
    u32 dynamic_room = available > needed ? available - needed : 0;
    touched_.for_each(end, [&](u32 index) {
        ContactPair& pair = contacts_.pair(index);
        u32& room = both_dynamic(pair) ? dynamic_room : fixed_room;
        if (room != 0) {
            --room;
            return;
        }
        touched_.reset(index);
        drop(pair);
    });
}

void World::finish_new_surfaces(u32 begin, u32 end, u32 worker) {
    WorkerData& data = workers_[worker];
    const BodyRecord* const from = records();
    for (u32 word = begin; word < end; ++word) {
        u32 next = color_change_first_[word];
        for (u64 left = touched_.take_word(word); left != 0; left &= left - 1) {
            ContactPair& pair = contacts_.pair(word * 64 + static_cast<u32>(std::countr_zero(left)));
            const u32 number = new_surfaces_[next++];
            if (pair.manifold != no_index) {
                contacts_.manifold(number) = staged_[pair.manifold];
            } else {
                BodyRecord copies[2];
                (void)refresh_contact(pair, contacts_.manifold(number), contact_record(pair.body_a, copies[0]),
                                      contact_record(pair.body_b, copies[1]), all_shapes_);
            }
            pair.manifold = number;
            changed_.set(number);
            count_contact(data, pair, false);
        }
        // Zinciri kısa kalan üçgen model çiftleri yeniden hesaplanır.
        for (u64 left = grown_.take_word(word); left != 0; left &= left - 1) {
            ContactPair& pair = contacts_.pair(word * 64 + static_cast<u32>(std::countr_zero(left)));
            const u32 wanted = pair.cache.b;
            (void)refresh_mesh_contact(contacts_, pair, from[pair.body_a], from[pair.body_b], all_shapes_, true);
            data.unlisted_surfaces += wanted - pair.cache.b;
            finish_mesh_pair(data, pair, false);
        }
    }
}

void World::collide_pairs(u32 begin, u32 end, u32 worker) {
    WorkerData& data = workers_[worker];
    const BodyRecord* const from = records();
    const u32 pair_count = contacts_.live_count();
    for (u32 block = begin; block < end; ++block) {
        const u32* const numbers = contacts_.live_pairs() + static_cast<usize>(block) * 8;
        const ContactPair* pairs[8] = {};
        u32 alive = 0;
        for (u32 lane = 0; lane < 8 && block * 8 + lane < pair_count; ++lane) {
            const ContactPair& pair = contacts_.pair(numbers[lane]);
            pairs[lane] = &pair;
            // Kutusu değişmemiş iki şekil hâlâ değiyordur. Durulmuş sahnede kutulara hiç bakılmaz.
            if (searched_count_ != 0 && has_left(pair)) {
                ended_.set(numbers[lane]);
                continue;
            }
            alive |= 1u << lane;
        }
        if (alive == 0) {
            continue;
        }

        u32 still = find_still_pairs(pairs, alive, from);
        // Sekizli ölçü kayıttaki hızı kullanır. Yerinde tutulan gövdenin ayrık çiftine refresh_contact yeniden bakar.
        for (u32 left = any_held_ ? still : 0u; left != 0; left &= left - 1) {
            const u32 lane = static_cast<u32>(std::countr_zero(left));
            const ContactPair& pair = *pairs[lane];
            if (pair.point_count == 0 && (is_held(pair.body_a) || is_held(pair.body_b))) {
                still &= ~(1u << lane);
            }
        }
        for (u32 lane = 0; lane < 8; ++lane) {
            if (((alive >> lane) & 1) == 0) {
                continue;
            }
            ContactPair& pair = contacts_.pair(numbers[lane]);
            if (((still >> lane) & 1) != 0) {
                count_contact(data, pair, true);
                continue;
            }
            if (pair.has_mesh()) {
                const bool reused = refresh_mesh_contact(
                    contacts_, pair, from[pair.body_a], from[pair.body_b], all_shapes_, false);
                if (pair.cache.b > pair.cache.a) {
                    grown_.set(numbers[lane]);
                } else {
                    finish_mesh_pair(data, pair, reused);
                }
                continue;
            }
            if (pair.manifold == no_index) {
                refresh_new_pair(data, numbers[lane]);
                continue;
            }
            BodyRecord copies[2];
            const bool reused =
                refresh_contact(pair, contacts_.manifold(pair.manifold), contact_record(pair.body_a, copies[0]),
                                contact_record(pair.body_b, copies[1]), all_shapes_);
            mark_surface(pair.manifold);
            if (pair.point_count == 0) {
                pair.manifold = no_index;
            }
            count_contact(data, pair, reused);
        }
    }
}

// --- Hızlı cisimler ---

f32 World::smallest_inner_radius(u32 body) const {
    f32 smallest = inner_radius(shapes_[bodies_[body].first_shape]);
    for (u32 number = shapes_[bodies_[body].first_shape].next; number != no_index; number = shapes_[number].next) {
        const f32 radius = inner_radius(shapes_[number]);
        smallest = radius < smallest ? radius : smallest;
    }
    return smallest;
}

bool World::is_fast(u32 body, const SolverBody& moved) const {
    const f32 straight = length(moved.delta_position);
    // Birden çok şekilli gövde dönerken, merkezi dursa da şekilleri yol alır. Tek şeklin ortası ağırlık merkezidir.
    const u32 first = bodies_[body].first_shape;
    const f32 angle = shapes_[first].next != no_index ? angle_of(moved.delta_rotation) : 0.0f;
    // Durulmuş sahnede şekillere bakılmaz: milimetreden kısa yol, temas payını geçemez.
    if (straight + angle * bodies_[body].radius <= 1e-3f) {
        return false;
    }
    f32 arm = 0.0f;
    for (u32 number = angle > 0.0f ? first : no_index; number != no_index; number = shapes_[number].next) {
        const f32 distance = length(middle_of(shapes_[number]));
        arm = distance > arm ? distance : arm;
    }
    const f32 half = 0.5f * smallest_inner_radius(body);
    const f32 limit = half < 0.10f ? half : 0.10f;
    return straight + angle * arm > limit;
}

// Her şeklin ortasındaki, iç yarıçapının yarısı kadar küre eski yerinden yenisine süpürülür. Cismin kendisi değil:
// yerde kayan cisim zemine takılırdı. Cisim yüzeye biraz girmiş durur, hızını sonraki adımın teması alır.
// angle, adımdaki dönüş.
void World::stop_at_surface(u32 body, f32 angle, const BodyRecord& from, BodyRecord& to) const {
    constexpr u32 most_parts = 16;
    const auto place_at = [&from, &to](f64 fraction) {
        const f32 after = static_cast<f32>(fraction);
        const f32 before = 1.0f - after;
        const Quat& a = from.rotation;
        const Quat& b = to.rotation;
        BodyRecord place{};
        place.position = from.position + (to.position - from.position) * fraction;
        place.rotation = normalize(Quat{a.x * before + b.x * after, a.y * before + b.y * after,
                                        a.z * before + b.z * after, a.w * before + b.w * after});
        return place;
    };
    // Eklemli cisim durunca bağlı oldukları yoluna devam eder ve eklem o kadar açılır: yalnızca merkezi geçecekse durur.
    const bool has_joints = bodies_[body].first_joint != no_index;
    const f64 core = has_joints ? 0.05 : 0.5;
    f64 fraction = 1.0;
    for (u32 number = bodies_[body].first_shape; number != no_index; number = shapes_[number].next) {
        const Shape& shape = shapes_[number];
        const Vec3 middle = middle_of(shape);
        const f64 radius = core * static_cast<f64>(inner_radius(shape));
        // Merkezden uzaktaki şekil yay çizer, süpürme ise düz gider. Yol, yay ile kirişinin arası radius'un dörtte
        // birini aşmayacak kadar bölünür. Tek şekilli gövdede hep tek parçadır.
        const f64 wanted = static_cast<f64>(angle) * std::sqrt(static_cast<f64>(length(middle)) / (2.0 * radius));
        const u32 parts = wanted < most_parts - 1 ? 1 + static_cast<u32>(wanted) : most_parts;
        const f64 part_size = 1.0 / static_cast<f64>(parts);
        DVec3 start = from.position + rotate(from.rotation, middle);
        for (u32 part = 0; part < parts && static_cast<f64>(part) * part_size < fraction; ++part) {
            const BodyRecord place = part + 1 == parts ? to : place_at(static_cast<f64>(part + 1) * part_size);
            const DVec3 end = place.position + rotate(place.rotation, middle);
            const DVec3 path = end - start;
            const f64 distance = length(path);
            if (distance > 1e-6) {
                Caster caster = cast_sphere(start, path * (1.0 / distance), distance, radius);
                caster.shrinks = true;
                CastResult result;
                cast_group(&caster, &query_fixed, 1, &result, has_joints ? body : no_index);
                if (result.body != no_index) {
                    const f64 found = (static_cast<f64>(part) + result.surface.distance / distance) * part_size;
                    fraction = found < fraction ? found : fraction;
                    break;
                }
            }
            start = end;
        }
    }
    if (fraction < 1.0) {
        const BodyRecord stopped = place_at(fraction);
        to.position = stopped.position;
        to.rotation = stopped.rotation;
    }
}

// Son çare, hızlı cismi süpürme zaten durdurur. Arazi tek yüzlüdür: merkezi altına geçen cisim ona bir daha değmez,
// sonsuza kadar düşerdi. Yalnızca bu adımda yüzeyi yukarıdan geçen alınır: delikten giren ya da altta doğan cisim
// mağaradadır.
bool World::lift_above_terrain(u32 body, const BodyRecord& from, BodyRecord& record) const {
    const f64 height = static_cast<f64>(terrain_height(record.position.x, record.position.z));
    if (record.position.y >= height) {
        return false;
    }
    // Deliğin üstünden gelen, yüzeyi değil deliği geçmiştir.
    const f64 height_before = static_cast<f64>(terrain_height(from.position.x, from.position.z));
    if (!std::isfinite(height_before) || from.position.y < height_before) {
        return false;
    }
    // Merkezi boşlukta olan halka, ortasından geçen tepenin çevresinde yatabilir.
    bool is_solid = false;
    for (u32 number = bodies_[body].first_shape; number != no_index && !is_solid; number = shapes_[number].next) {
        is_solid = covers_center(shapes_[number]);
    }
    if (!is_solid) {
        return false;
    }
    record.position.y = height + static_cast<f64>(smallest_inner_radius(body));
    record.velocity.y = record.velocity.y > 0.0f ? record.velocity.y : 0.0f;
    return true;
}

// --- Sonucun yazılması ---

void World::finish_bodies(u32 begin, u32 end, u32 worker) {
    const BodyRecord* const from = records();
    BodyRecord* const to = records_[(current_ + 1) % 3];
    u32 moved = 0;
    u32 rested = 0;
    u32 swept = 0;
    u32 lifted = 0;
    u32 lively = 0;
    u32 quick = 0;
    // En hızlı noktanın hızının karesi en çok bunun iki katıdır.
    const auto motion_square = [this](u32 number, const BodyRecord& motion) {
        return dot(motion.velocity, motion.velocity) + dot(motion.angular_velocity, motion.angular_velocity) *
                                                           bodies_[number].radius * bodies_[number].radius;
    };
    // Bir çift, temas payını ve tahmin edilmeyen derinliği ancak iki cisimden biri bunun yarısı kadar giderse aşar.
    constexpr f32 quick_speed = 0.5f * (contact_margin + tuning::unpredicted_depth) / step_dt;
    for (u32 i = begin; i < end; ++i) {
        const u32 index = awake_bodies_[i];
        const SolverBody& body = solver_bodies_[i + 1];
        // NaN'lı kutu ağaçta kardeşlerini de görünmez yapar, burada durmazsa hata başka cisimlerde ortaya çıkar.
        WIMBLE_ASSERT(is_finite(body.velocity) && is_finite(body.angular_velocity) && is_finite(body.delta_position),
                      "body %u is not finite after the step", index);
        BodyRecord& record = to[index];
        if (bodies_[index].suspended) {
            record = from[index];
            quick += motion_square(index, record) >= 0.5f * quick_speed * quick_speed ? 1u : 0u; // karosu gelince gider
            if (desc_.allow_sleep && update_rest_timer(index, record)) {
                ++rested;
            }
            continue;
        }
        record.position = from[index].position + body.delta_position;
        record.rotation = normalize(body.delta_rotation * from[index].rotation);
        record.velocity = body.velocity;
        record.angular_velocity = body.angular_velocity;
        if (is_dynamic(index)) {
            if (bodies_[index].sweeps && is_fast(index, body)) {
                stop_at_surface(index, angle_of(body.delta_rotation), from[index], record);
                ++swept;
            }
            if (tile_count_ != 0 && lift_above_terrain(index, from[index], record)) {
                ++lifted;
            }
        }
        if (desc_.allow_sleep && update_rest_timer(index, record)) {
            ++rested;
        }

        // Hiçbir noktası 5 cm/s'ye varmayan iki cismin göreli hızı kayıt eşiklerinin altındadır.
        constexpr f32 lively_square = 0.5f * 0.05f * 0.05f;
        const f32 square = motion_square(index, record);
        if (square >= lively_square || motion_square(index, from[index]) >= lively_square) {
            lively_.set(index);
            ++lively;
        }
        quick += square >= 0.5f * quick_speed * quick_speed ? 1u : 0u;

        const Vec3 ahead = step_ahead(record.velocity);
        for (u32 number = bodies_[index].first_shape; number != no_index; number = shapes_[number].next) {
            const ShapeBounds bounds = shape_bounds(shapes_[number], record);
            if (!stays_inside(fat_boxes_[number], bounds, ahead)) {
                fat_boxes_[number] = grow_box(bounds, outer_radius(shapes_[number]), record.velocity);
                moved_.set(number);
                moving_tree_.mark_changed(number);
                ++moved;
            }
        }
    }
    workers_[worker].moved_shapes += moved;
    workers_[worker].rested_bodies += rested;
    workers_[worker].swept_bodies += swept;
    workers_[worker].lifted_bodies += lifted;
    workers_[worker].lively_bodies += lively;
    workers_[worker].quick_bodies += quick;
}

} // namespace wimble::physics
