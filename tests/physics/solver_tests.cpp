#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/mass.h"
#include "wimble/physics/testing.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <random>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr Vec3 z_axis{0.0f, 0.0f, 1.0f};

BodyId add_with_material(World& world, const Hull& hull, BodyType type, const DVec3& position, const Quat& rotation,
                         u8 material, f32 density = 1000.0f, const Vec3& velocity = {}) {
    ShapeDesc shape;
    shape.hull = &hull;
    shape.material = material;
    shape.density = density;
    BodyDesc body;
    body.type = type;
    body.position = position;
    body.rotation = rotation;
    body.velocity = velocity;
    body.shapes = &shape;
    body.shape_count = 1;
    return world.create_body(body);
}

WorldDesc weightless() {
    WorldDesc desc = test::small_world();
    desc.gravity = 0.0f;
    return desc;
}

bool is_finite(const BodyState& state) {
    return std::isfinite(state.position.x) && std::isfinite(state.position.y) && std::isfinite(state.position.z) &&
           std::isfinite(length(state.rotation)) && std::isfinite(length(state.velocity)) &&
           std::isfinite(length(state.angular_velocity));
}

// Aynı kütledeki gövdelerin dünya eksenlerinde, başlangıç noktasına göre toplam açısal momentumu.
Vec3 angular_momentum(const World& world, const std::vector<BodyId>& bodies, const MassProperties& mass) {
    Vec3 total{};
    for (const BodyId id : bodies) {
        const BodyState state = world.state(id);
        const Vec3 spin = rotate(conjugate(state.rotation), state.angular_velocity);
        total = total + cross(to_vec3(state.position - DVec3{}), state.velocity * mass.mass) +
                rotate(state.rotation, mass.inertia * spin);
    }
    return total;
}

MassProperties box_mass(const Hull& hull) {
    ShapeDesc shape;
    shape.hull = &hull;
    return body_mass(&shape, 1);
}

// Eğimdeki kutunun yokuş aşağı, x ya da z yönünde aldığı yol. İki yön iki ayrı sürtünme teğetini dener.
f64 slide_distance(f32 degrees, u32 steps, bool along_z) {
    const Hull ground = make_box({20.0f, 0.5f, 20.0f});
    const Hull box = make_box({0.5f, 0.25f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    const f32 angle = degrees * 0.0174532925f;
    const Quat slope = along_z ? test::rotation_about({1.0f, 0.0f, 0.0f}, angle) : test::rotation_about(z_axis, -angle);
    const Vec3 downhill = along_z ? z_axis : Vec3{1.0f, 0.0f, 0.0f};
    constexpr u8 material = 1;
    world.set_material(material, {.friction = 0.5f});
    add_with_material(world, ground, BodyType::fixed, {}, slope, material);
    const DVec3 start = DVec3{} + rotate(slope, downhill * -10.0f + Vec3{0.0f, 0.75f, 0.0f});
    const BodyId id = add_with_material(world, box, BodyType::dynamic, start, slope, material);
    for (u32 i = 0; i < steps; ++i) {
        world.step(*jobs);
    }
    const Vec3 moved = to_vec3(world.state(id).position - start);
    return dot(moved, rotate(slope, downhill));
}

} // namespace

TEST_CASE(friction_slope) {
    // tan(26,57) = 0,5: bunun altında durur, üstünde g (sin a - 0,5 cos a) ile hızlanır.
    for (const bool along_z : {false, true}) {
        REQUIRE_LT(std::abs(slide_distance(25.5f, 600, along_z)), 0.01);
        const f64 slid = slide_distance(35.0f, 120, along_z);
        REQUIRE_GE(slid, 3.22 * 0.98);
        REQUIRE_LE(slid, 3.22 * 1.02);
    }
}

TEST_CASE(twist_friction_stops_a_spinning_box) {
    // Tek sürtünme noktası dönmeyi görmez, burulma satırı olmasa kutu yerinde sonsuza kadar dönerdi.
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {});
    const BodyId id =
        test::add_body(world, box, BodyType::dynamic, {0.0, 1.0, 0.0}, test::no_rotation, {}, {0.0f, 5.0f, 0.0f});
    for (u32 i = 0; i < 120; ++i) {
        world.step(*jobs);
        if (i < 10) {
            // Sürtünme merkezi köşelerin ortasından kaysa kutu eğilip titrerdi.
            REQUIRE_LT(std::abs(world.state(id).velocity.y), 0.001f);
        }
    }
    REQUIRE_LT(length(world.state(id).angular_velocity), 0.01f);
    // Dört köşe merkezden r = 0,707 m uzakta: yavaşlama mu g r m / I = 25 rad/s^2, durana kadar 5^2 / (2 * 25) radyan.
    const f32 turned = 2.0f * std::asin(std::abs(world.state(id).rotation.y));
    REQUIRE_GE(turned, 0.45f);
    REQUIRE_LE(turned, 0.55f);
}

TEST_CASE(free_rod_keeps_its_angular_momentum) {
    // Enerji ve takla, jiroskop teriminin işareti ters olsa da aynı kalır. Dünya eksenlerindeki açısal momentum
    // kalmaz: ters işarette ilk saniyede birkaç kez yön değiştirirdi. Örtük adım onu saniyede yaklaşık %2 azaltır.
    const Hull rod = make_box({1.0f, 0.05f, 0.1f});
    const MassProperties mass = box_mass(rod);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless());
    const std::vector<BodyId> bodies{
        test::add_body(world, rod, BodyType::dynamic, {}, test::no_rotation, {}, {3.0f, 0.0f, 3.0f})};
    const Vec3 before = angular_momentum(world, bodies, mass);
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
        REQUIRE_LT(length(angular_momentum(world, bodies, mass) - before), 0.05f * length(before));
    }
}

TEST_CASE(slipped_contact_keeps_angular_momentum) {
    // İkinci adım, 15 mm kaymış eski yüzeyi yeniden kullanır. Normal kuvvet iki gövdeye kendi eski noktasından
    // uygulansaydı impuls * 15 mm kadar açısal momentum doğardı.
    const Hull box = make_box({0.08f, 0.08f, 0.08f});
    const MassProperties mass = box_mass(box);
    constexpr u8 smooth = 1;
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless());
    world.set_material(smooth, {.friction = 0.0f});
    const std::vector<BodyId> bodies{
        add_with_material(world, box, BodyType::dynamic, {}, test::no_rotation, smooth),
        add_with_material(world, box, BodyType::dynamic, {0.0, 0.16, 0.0}, test::no_rotation, smooth, 1000.0f,
                          {0.9f, 0.0f, 0.0f})};
    world.step(*jobs);
    REQUIRE_EQ(world.stats().manifolds, 1u);
    world.set_velocity(bodies[1], {0.0f, -2.0f, 0.0f}, {});
    const Vec3 before = angular_momentum(world, bodies, mass);
    world.step(*jobs);
    REQUIRE_EQ(world.stats().reused_manifolds, 1u);
    const f32 impulse = -world.state(bodies[0]).velocity.y * mass.mass;
    REQUIRE_GT(impulse, 0.5f * mass.mass);
    REQUIRE_LT(length(angular_momentum(world, bodies, mass) - before), 0.002f * impulse);
}

TEST_CASE(rest_gap) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (const f32 half : {0.1f, 0.5f, 1.5f}) {
        const Hull box = make_box({half, half, half});
        World world;
        world.init(test::small_world());
        test::add_body(world, ground, BodyType::fixed, {});
        const BodyId id = test::add_body(world, box, BodyType::dynamic, {0.0, 0.5 + half + 0.1, 0.0});
        for (u32 i = 0; i < 180; ++i) {
            world.step(*jobs);
        }
        const f64 gap = world.state(id).position.y - half - 0.5;
        REQUIRE_GE(gap, -0.002);
        REQUIRE_LE(gap, 0.0005);
        REQUIRE_LT(length(world.state(id).velocity), 0.001f);
    }
}

TEST_CASE(heavy_on_light) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull rubble = make_box({0.1f, 0.1f, 0.1f}); // 0,008 m3
    const Hull load = make_box({1.0f, 0.25f, 1.0f}); // 2 m3
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    for (const f64 x : {-0.8, 0.8}) {
        for (const f64 z : {-0.8, 0.8}) {
            add_with_material(world, rubble, BodyType::dynamic, {x, 0.1, z}, test::no_rotation, {}, 1250.0f);
        }
    }
    const BodyId heavy =
        add_with_material(world, load, BodyType::dynamic, {0.0, 0.45, 0.0}, test::no_rotation, {}, 750.0f);
    f64 lowest = 0.45;
    for (u32 i = 0; i < 180; ++i) {
        world.step(*jobs);
        const BodyState state = world.state(heavy);
        lowest = std::fmin(lowest, state.position.y);
        if (i >= 120) {
            REQUIRE_LT(length(state.velocity), 0.01f);
        }
    }
    REQUIRE_GT(lowest, 0.45 - 0.02);
}

TEST_CASE(light_boxes_hold_a_heavy_plate) {
    // Yumuşak temas F / (m w^2) çöker, alt adım sayısı bunu değiştirmez. 4 kg'lık kutuya 375 kg biner: 30 Hz'te 26 mm,
    // 60 Hz'te 6,5 mm.
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull rubble = make_box({0.1f, 0.1f, 0.1f});
    const Hull load = make_box({1.0f, 0.25f, 1.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    std::vector<BodyId> boxes;
    for (const f64 x : {-0.8, 0.8}) {
        for (const f64 z : {-0.8, 0.8}) {
            boxes.push_back(
                add_with_material(world, rubble, BodyType::dynamic, {x, 0.1, z}, test::no_rotation, {}, 500.0f));
        }
    }
    const BodyId heavy =
        add_with_material(world, load, BodyType::dynamic, {0.0, 0.45, 0.0}, test::no_rotation, {}, 750.0f);
    for (u32 i = 0; i < 180; ++i) {
        world.step(*jobs);
    }
    for (const BodyId id : boxes) {
        const f64 depth = world.state(id).position.y + 0.1 - (world.state(heavy).position.y - 0.25);
        REQUIRE_LT(depth, 0.015);
    }
}

TEST_CASE(quick_ball_does_not_sink_before_its_contact) {
    // Adımda 83 mm. Temas adımda bir kez arandığı için, 20 mm'lik paya girmeden değecek küre önceden bulunmazsa
    // bir adım boyunca serbestçe içeri girer.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (const f64 gap : {0.11, 0.13, 0.15}) {
        World world;
        world.init(weightless());
        const BodyId target = test::add_body(world, box, BodyType::dynamic, {});
        const BodyId ball = test::add_round(world, 0.25f, 0.0f, BodyType::dynamic, {-0.75 - gap, 0.0, 0.0},
                                            test::no_rotation, {5.0f, 0.0f, 0.0f});
        for (u32 i = 0; i < 10; ++i) {
            world.step(*jobs);
            REQUIRE_GT(world.state(target).position.x - world.state(ball).position.x, 0.75 - 0.003);
        }
        REQUIRE_GT(world.state(target).velocity.x, 0.1f);
    }
}

TEST_CASE(quick_corner_does_not_sink_before_its_contact) {
    const Hull wall = make_box({0.5f, 0.5f, 0.5f});
    const Hull box = make_box({0.2f, 0.2f, 0.2f});
    const Quat turned = test::rotation_about(normalize(Vec3{1.0f, 2.0f, 3.0f}), 0.7f);
    f32 extent = 0.0f;
    for (const Vec3& axis : {Vec3{1.0f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f}, z_axis}) {
        extent += 0.2f * std::abs(rotate(turned, axis).x);
    }
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (const f64 gap : {0.11, 0.13, 0.15}) {
        World world;
        world.init(weightless());
        const BodyId target = test::add_body(world, wall, BodyType::dynamic, {});
        const f64 start = -0.5 - static_cast<f64>(extent) - gap;
        const BodyId quick =
            test::add_body(world, box, BodyType::dynamic, {start, 0.0, 0.0}, turned, {5.0f, 0.0f, 0.0f});
        for (u32 i = 0; i < 10 && world.stats().manifolds == 0; ++i) {
            world.step(*jobs);
        }
        REQUIRE_EQ(world.stats().manifolds, 1u);
        const BodyState a = world.state(target);
        const BodyState b = world.state(quick);
        const Quat to_a = conjugate(a.rotation);
        const HullSeparation found =
            find_separation(wall, box, to_a * b.rotation, rotate(to_a, to_vec3(b.position - a.position)), 1.0f);
        REQUIRE_GT(std::fmax(found.edge.separation, std::fmax(found.face_a.separation, found.face_b.separation)),
                   -0.005f);
    }
}

TEST_CASE(spinning_corner_does_not_sink_before_its_contact) {
    // 20 rad/s: adımda 19 derece döner. Köşe değince cisim öbür köşesine doğru döner, o da yüzeyin noktası olmalı.
    const Hull wall = make_box({0.5f, 0.5f, 0.5f});
    const Hull box = make_box({0.2f, 0.2f, 0.2f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (const f64 gap : {0.10, 0.12, 0.14, 0.16}) {
        World world;
        world.init(weightless());
        const BodyId target = test::add_body(world, wall, BodyType::dynamic, {});
        const BodyId quick = test::add_body(world, box, BodyType::dynamic, {-0.7 - gap, 0.0, 0.0}, test::no_rotation,
                                            {4.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 20.0f});
        for (u32 i = 0; i < 10 && world.stats().manifolds == 0; ++i) {
            world.step(*jobs);
        }
        REQUIRE_EQ(world.stats().manifolds, 1u);
        const BodyState a = world.state(target);
        const BodyState b = world.state(quick);
        const Quat to_a = conjugate(a.rotation);
        const HullSeparation found =
            find_separation(wall, box, to_a * b.rotation, rotate(to_a, to_vec3(b.position - a.position)), 1.0f);
        REQUIRE_GT(std::fmax(found.edge.separation, std::fmax(found.face_a.separation, found.face_b.separation)),
                   -0.02f);
    }
}

TEST_CASE(deflected_body_does_not_sink_into_its_neighbor) {
    // Küre ile üstündeki kutu 3 cm arayla, yan yana 10 m/s gider: aralarında temas aranmaz. Küre 1,4 ms sonra 45
    // derecelik sabit yüze çarpar ve kutuya 5 m/s ile sapar. Temas adımda yalnızca bir kez aransa 4 cm içeri girerdi.
    const Hull box = make_box({0.15f, 0.15f, 0.15f});
    const Hull ramp = make_box({0.2f, 0.2f, 0.2f});
    constexpr f64 radius = 0.25;
    constexpr f64 half_root = 0.70710678;
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless());
    world.set_material(0, {.friction = 0.0f});
    const f64 away = half_root * (radius + 0.2 + 0.01);
    test::add_body(world, ramp, BodyType::fixed, {away, -away, 0.0}, test::rotation_about(z_axis, 0.785398163f));
    const BodyId ball = test::add_round(world, 0.25f, 0.0f, BodyType::dynamic, {}, test::no_rotation,
                                        {10.0f, 0.0f, 0.0f});
    const BodyId neighbor = test::add_body(world, box, BodyType::dynamic, {0.0, radius + 0.15 + 0.03, 0.0},
                                           test::no_rotation, {10.0f, 0.0f, 0.0f});
    for (u32 i = 0; i < 3; ++i) {
        world.step(*jobs);
        if (i == 0) {
            REQUIRE_GT(world.stats().late_manifolds, 0u);
        }
        const BodyState a = world.state(ball);
        const BodyState b = world.state(neighbor);
        const Vec3 center = rotate(conjugate(b.rotation), to_vec3(a.position - b.position));
        const auto outside = [](f32 value) { return std::fmax(std::abs(value) - 0.15f, 0.0f); };
        const Vec3 between{outside(center.x), outside(center.y), outside(center.z)};
        REQUIRE_GT(length(between), 0.25f - 0.015f);
    }
    REQUIRE_GT(world.state(neighbor).velocity.y, 1.0f);
}

TEST_CASE(grazing_box_is_not_hit_head_on) {
    // Adımda 0,5 m giden kutu öbürünü 5 mm sıyırır. Önceden kurulan temas ona hareketin yönünde çarpsa, eşit kütleli iki
    // kutu 15 m/s ile birlikte giderdi.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless());
    const BodyId target = test::add_body(world, box, BodyType::dynamic, {});
    const BodyId quick = test::add_body(world, box, BodyType::dynamic, {-1.3, 0.995, 0.0}, test::no_rotation,
                                        {30.0f, 0.0f, 0.0f});
    for (u32 i = 0; i < 5; ++i) {
        world.step(*jobs);
    }
    REQUIRE_LT(world.state(target).velocity.x, 1.0f);
    REQUIRE_GT(world.state(quick).velocity.x, 29.0f);
}

TEST_CASE(box_landing_from_the_side_does_not_turn) {
    // Kutu platformun kenarının 3 cm dışından gelir ve üstüne 36 cm içeride iner. Düzlemine şimdiden 15 mm'dir: kuvvet
    // iki noktanın ortasından, yani kutunun 18 cm yanından uygulansa onu döndürürdü.
    const Hull platform = make_box({5.0f, 0.5f, 5.0f});
    const Hull box = make_box({0.1f, 0.1f, 0.1f});
    constexpr u8 smooth = 1;
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless());
    world.set_material(smooth, {.friction = 0.0f});
    add_with_material(world, platform, BodyType::fixed, {0.0, -0.5, 0.0}, test::no_rotation, smooth);
    const BodyId quick = add_with_material(world, box, BodyType::dynamic, {-5.13, 0.115, 0.0}, test::no_rotation, smooth,
                                           1000.0f, {36.0f, -1.62f, 0.0f});
    world.step(*jobs);
    REQUIRE_EQ(world.stats().manifolds, 1u);
    REQUIRE_LT(length(world.state(quick).angular_velocity), 0.5f);
    REQUIRE_LT(std::abs(world.state(quick).velocity.y), 0.2f);
    REQUIRE_GT(world.state(quick).velocity.x, 35.0f);
}

TEST_CASE(momentum) {
    // Boşlukta birbirine giren 200 cisim: iç kuvvetler toplam momentumu değiştirmez.
    constexpr u32 count = 200;
    const Hull boxes[2] = {make_box({0.4f, 0.3f, 0.5f}), make_box({0.2f, 0.6f, 0.3f})};
    std::mt19937 random(51);
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(weightless());
    std::vector<BodyId> bodies;
    std::vector<f64> masses;
    for (u32 i = 0; i < count; ++i) {
        const Vec3 place = test::random_vec3(random) * 5.0f;
        const Quat rotation = test::random_rotation(random);
        const Vec3 velocity = place * -0.4f + test::random_vec3(random) + Vec3{1.0f, 0.0f, 0.0f};
        bodies.push_back(
            test::add_body(world, boxes[i % 2], BodyType::dynamic, DVec3{} + place, rotation, velocity));
        masses.push_back(1000.0 * static_cast<f64>(boxes[i % 2].volume));
    }
    struct Total {
        DVec3 momentum;
        f64 magnitude;
    };
    const auto total = [&] {
        Total result{};
        for (u32 i = 0; i < count; ++i) {
            const Vec3 v = world.state(bodies[i]).velocity;
            result.momentum.x += masses[i] * static_cast<f64>(v.x);
            result.momentum.y += masses[i] * static_cast<f64>(v.y);
            result.momentum.z += masses[i] * static_cast<f64>(v.z);
            result.magnitude += masses[i] * static_cast<f64>(length(v));
        }
        return result;
    };
    const Total before = total();
    u32 most_manifolds = 0;
    for (u32 i = 0; i < 600 / test::slow_divisor; ++i) {
        world.step(*jobs);
        most_manifolds = world.stats().manifolds > most_manifolds ? world.stats().manifolds : most_manifolds;
    }
    const DVec3 drift = total().momentum - before.momentum;
    REQUIRE_GT(most_manifolds, 50u);
    REQUIRE_LT(std::sqrt(drift.x * drift.x + drift.y * drift.y + drift.z * drift.z), 1e-4 * before.magnitude);
}

TEST_CASE(spinning_rod) {
    const Hull rod = make_box({1.0f, 0.05f, 0.1f});
    ShapeDesc shape;
    shape.hull = &rod;
    const MassProperties mass = body_mass(&shape, 1);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless());
    // Ortanca eksene (z) yakın dönüş kararsızdır: jiroskop terimi çubuğu takla attırır.
    const BodyId id =
        test::add_body(world, rod, BodyType::dynamic, {}, test::no_rotation, {}, {0.5f, 0.3f, 10.0f});
    const auto energy = [&] {
        const BodyState state = world.state(id);
        const Vec3 spin = rotate(conjugate(state.rotation), state.angular_velocity);
        return 0.5f * dot(spin, mass.inertia * spin);
    };
    const f32 before = energy();
    f32 most_turned = 0.0f;
    for (u32 i = 0; i < 600; ++i) {
        world.step(*jobs);
        REQUIRE_LE(energy(), before * 1.01f);
        const Vec3 spin = rotate(conjugate(world.state(id).rotation), world.state(id).angular_velocity);
        most_turned = std::fmax(most_turned, std::abs(spin.x));
    }
    REQUIRE_GT(energy(), 0.0f);
    REQUIRE_GT(most_turned, 1.0f);
}

TEST_CASE(restitution) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    constexpr u8 bouncy = 1;
    world.set_material(bouncy, {.friction = 0.6f, .restitution = 0.5f});
    add_with_material(world, ground, BodyType::fixed, {0.0, -0.5, 0.0}, test::no_rotation, {});
    const BodyId id = add_with_material(world, box, BodyType::dynamic, {0.0, 1.5, 0.0}, test::no_rotation, bouncy);
    bool landed = false;
    f64 highest = 0.0;
    for (u32 i = 0; i < 55; ++i) {
        world.step(*jobs);
        const BodyState state = world.state(id);
        landed = landed || state.velocity.y > 0.0f;
        highest = landed ? std::fmax(highest, state.position.y - 0.5) : 0.0;
    }
    REQUIRE(landed);
    // Kutu 27. adımın sonunda 2,5 mm içeridedir, teması 28.'de 4,41 m/s ile kurulur. Alt adımlar da 5 mm düşürür: tepe
    // yaklaşık 0,24 m.
    REQUIRE_GE(highest, 0.22);
    REQUIRE_LE(highest, 0.27);
    // Eşiğin altına inince sekme biter.
    for (u32 i = 0; i < 180; ++i) {
        world.step(*jobs);
    }
    REQUIRE_LT(length(world.state(id).velocity), 0.01f);
}

TEST_CASE(early_contact_bounces_as_high) {
    // Bu yüksekliklerden düşen kutunun teması değmeden önceki adımda kurulur, bir adımlık yer çekimi eksik kalır.
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    constexpr u8 bouncy = 1;
    for (const f64 drop : {0.97, 0.99, 1.03}) {
        World world;
        world.init(test::small_world());
        world.set_material(bouncy, {.friction = 0.6f, .restitution = 0.5f});
        add_with_material(world, ground, BodyType::fixed, {0.0, -0.5, 0.0}, test::no_rotation, {});
        const BodyId id =
            add_with_material(world, box, BodyType::dynamic, {0.0, 0.5 + drop, 0.0}, test::no_rotation, bouncy);
        bool landed = false;
        f64 highest = 0.0;
        for (u32 i = 0; i < 55; ++i) {
            world.step(*jobs);
            const BodyState state = world.state(id);
            landed = landed || state.velocity.y > 0.0f;
            highest = landed ? std::fmax(highest, state.position.y - 0.5) : 0.0;
        }
        REQUIRE(landed);
        REQUIRE_GE(highest, 0.22 * drop);
        REQUIRE_LE(highest, 0.27 * drop);
    }
}

TEST_CASE(kinematic_body_pushes_without_slowing) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(weightless());
    const BodyId pusher =
        test::add_body(world, box, BodyType::kinematic, {}, test::no_rotation, {1.0f, 0.0f, 0.0f});
    const BodyId pushed = test::add_body(world, box, BodyType::dynamic, {1.5, 0.0, 0.0});
    for (u32 i = 0; i < 120; ++i) {
        world.step(*jobs);
    }
    REQUIRE_EQ(world.state(pusher).velocity.x, 1.0f);
    REQUIRE_LE(std::abs(world.state(pusher).position.x - 2.0), 1e-3);
    REQUIRE_GE(world.state(pushed).velocity.x, 0.99f);
    REQUIRE_GE(world.state(pushed).position.x - world.state(pusher).position.x, 0.98);
}

TEST_CASE(exact_overlap_is_finite) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {});
    std::vector<BodyId> bodies;
    for (u32 i = 0; i < 3; ++i) {
        bodies.push_back(test::add_body(world, box, BodyType::dynamic, {0.0, 1.0, 0.0}));
    }
    for (u32 i = 0; i < 120; ++i) {
        world.step(*jobs);
        for (const BodyId id : bodies) {
            const BodyState state = world.state(id);
            REQUIRE(is_finite(state));
            REQUIRE_LT(length(state.velocity), 20.0f);
        }
    }
    // Ayrılmış olmalılar.
    const Vec3 between = to_vec3(world.state(bodies[0]).position - world.state(bodies[1]).position);
    REQUIRE_GT(length(between), 0.9f);
}

TEST_CASE(destroy_in_stack_is_clean) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {});
    std::vector<BodyId> bodies;
    for (u32 i = 0; i < 5; ++i) {
        bodies.push_back(test::add_body(world, box, BodyType::dynamic, {0.0, 1.0 + i, 0.0}));
    }
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
    }
    REQUIRE_EQ(world.stats().manifolds, 5u);
    world.destroy_body(bodies[2]);
    world.step(*jobs);
    REQUIRE_EQ(world.stats().manifolds, 3u);
    for (u32 i = 0; i < 180; ++i) {
        world.step(*jobs);
    }
    // Üsttekiler bir kutu boyu iner.
    REQUIRE_EQ(world.stats().manifolds, 4u);
    REQUIRE_LE(std::abs(world.state(bodies[4]).position.y - 4.0), 0.01);
    REQUIRE_LE(std::abs(world.state(bodies[0]).position.y - 1.0), 0.01);
}

namespace {

// Büyük hareketli levhanın üstünde ve altında 32'den çok kutu: renkler tükenir, taşma kümesi dolar.
struct PlateScene {
    void fill(World& world) const {
        test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
        for (u32 layer = 0; layer < 2; ++layer) {
            for (u32 i = 0; i < 49; ++i) {
                test::add_body(world, box, BodyType::dynamic,
                               {(i % 7) * 1.1 - 3.3, 0.25 + layer * 1.05, (i / 7) * 1.1 - 3.3});
            }
        }
        test::add_body(world, plate, BodyType::dynamic, {0.0, 0.775, 0.0});
        // Dünyayı dağıtan cisim: temaslar doğar, kaybolur, renkler değişir.
        test::add_body(world, plate, BodyType::dynamic, {0.0, 4.0, 0.0},
                       test::rotation_about({0.0f, 0.0f, 1.0f}, 0.4f), {0.0f, -4.0f, 0.0f});
    }

    Hull ground = make_box({20.0f, 0.5f, 20.0f});
    Hull box = make_box({0.25f, 0.25f, 0.25f});
    Hull plate = make_box({4.0f, 0.25f, 4.0f});
};

void require_disjoint_colors(const World& world, u32 fixed_body, std::vector<u32>& seen, u32& stamp) {
    const ContactSet& contacts = world.contacts();
    u32 listed = 0;
    for (u32 index = 0; index < ContactSet::color_count; ++index) {
        const ContactColor color = contacts.color(index);
        listed += color.count;
        ++stamp;
        for (u32 i = 0; i < color.count; ++i) {
            const Manifold& manifold = contacts.manifold(color.manifolds[i]);
            REQUIRE_GT(manifold.point_count, 0u);
            for (const u32 body : {manifold.body_a, manifold.body_b}) {
                if (index == ContactSet::overflow_color || body == fixed_body) {
                    continue;
                }
                REQUIRE_NE(seen[body], stamp);
                seen[body] = stamp;
            }
        }
    }
    // Noktası olan her yüzey tam bir listededir.
    REQUIRE_EQ(listed, world.stats().manifolds);
}

} // namespace

TEST_CASE(colors_are_disjoint) {
    const PlateScene scene;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(test::small_world());
    scene.fill(world);
    std::vector<u32> seen(test::small_world().max_bodies, 0);
    u32 stamp = 0;
    u32 most_overflow = 0;
    u32 started = 0;
    u32 ended = 0;
    for (u32 i = 0; i < 300 / test::slow_divisor; ++i) {
        if (i % 100 == 10) {
            // Üst katın bir sütunu levhadan kopar, bir sütunu komşusuna çarpar.
            for (u32 row = 0; row < 7; ++row) {
                world.set_velocity({56 + row * 7, 1}, {0.0f, 6.0f, 0.0f}, {});
                world.set_velocity({54 + row * 7, 1}, {-6.0f, 0.0f, 0.0f}, {});
            }
        }
        if (i == 20) {
            world.destroy_body({5, 1});
            world.destroy_body({60, 1});
        }
        world.step(*jobs);
        require_disjoint_colors(world, 0, seen, stamp);
        most_overflow =
            world.stats().overflow_manifolds > most_overflow ? world.stats().overflow_manifolds : most_overflow;
        started += i > 10 ? world.stats().new_pairs : 0;
        ended += world.stats().ended_pairs;
    }
    REQUIRE_GT(most_overflow, 32u);
    REQUIRE_GT(started, 0u);
    REQUIRE_GT(ended, 0u);
    REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
}

TEST_CASE(colors_are_released_with_their_contacts) {
    // Geri verilmeyen renk yalnızca yavaşlatır: gövde bir süre sonra bütün temaslarını taşma kümesine koyardı.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(weightless());
    std::vector<BodyId> bodies;
    for (u32 i = 0; i < 8; ++i) {
        bodies.push_back(
            test::add_body(world, box, BodyType::dynamic, {(i & 1) * 1.0, ((i >> 1) & 1) * 1.0, (i >> 2) * 1.0}));
    }
    world.step(*jobs);
    REQUIRE_GE(world.stats().manifolds, 12u);
    for (u32 i = 0; i < 8; ++i) {
        REQUIRE_NE(WorldTesting::body_colors(world, bodies[i].index), 0u);
        const Vec3 away{(i & 1) != 0 ? 5.0f : -5.0f, (i & 2) != 0 ? 5.0f : -5.0f, (i & 4) != 0 ? 5.0f : -5.0f};
        world.set_velocity(bodies[i], away, {});
    }
    for (u32 i = 0; i < 30; ++i) {
        world.step(*jobs);
    }
    REQUIRE_EQ(world.stats().manifolds, 0u);
    for (const BodyId id : bodies) {
        REQUIRE_EQ(WorldTesting::body_colors(world, id.index), 0u);
    }
}

TEST_CASE(overflow_returns_when_colors_free_up) {
    const Hull plate = make_box({4.0f, 0.25f, 4.0f});
    const Hull box = make_box({0.25f, 0.25f, 0.25f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(weightless());
    test::add_body(world, plate, BodyType::dynamic, {});
    std::vector<BodyId> boxes;
    for (u32 i = 0; i < 40; ++i) {
        boxes.push_back(
            test::add_body(world, box, BodyType::dynamic, {(i % 7) * 1.1 - 3.3, 0.5, (i / 7) * 1.1 - 3.3}));
    }
    world.step(*jobs);
    REQUIRE_EQ(world.stats().manifolds, 40u);
    REQUIRE_EQ(world.stats().overflow_manifolds, 8u);
    // Küçük numaralı çiftler renkleri ilk alanlardır.
    for (u32 i = 0; i < 12; ++i) {
        world.destroy_body(boxes[i]);
    }
    world.step(*jobs);
    REQUIRE_EQ(world.stats().manifolds, 28u);
    REQUIRE_EQ(world.stats().overflow_manifolds, 0u);
}

TEST_CASE(crowded_plate_solves_every_contact) {
    // Tek hareketli levhada yan yana değen 1.000 kasa: levhanın temaslarının çoğu renk bulamaz. Her biri ayrı grup
    // tutsaydı çözücünün yeri kasaların arasındaki temaslara yetmezdi.
    const Hull ground = make_box({30.0f, 0.5f, 30.0f});
    const Hull plate = make_box({20.5f, 0.25f, 13.0f});
    const Hull crate = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 7});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    const BodyId moving = test::add_body(world, plate, BodyType::dynamic, {0.0, 0.25, 0.0});
    std::vector<BodyId> crates;
    for (u32 i = 0; i < 1000; ++i) {
        crates.push_back(test::add_body(world, crate, BodyType::dynamic, {(i % 40) - 19.5, 1.0, (i / 40) - 12.0}));
    }
    for (u32 i = 0; i < 60 / test::slow_divisor; ++i) {
        world.step(*jobs);
        REQUIRE_GT(world.stats().overflow_manifolds, 900u);
        REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
        test::progress();
    }
    REQUIRE_GT(world.state(moving).position.y, 0.25 - 0.02);
    for (const BodyId id : crates) {
        REQUIRE_LE(std::abs(world.state(id).position.y - 1.0), 0.03);
    }
}

TEST_CASE(overflow_solves_the_same_with_any_workers) {
    const PlateScene scene;
    u64 expected = 0;
    for (const u32 worker_count : {1u, 7u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        World world;
        world.init(test::small_world());
        scene.fill(world);
        for (u32 i = 0; i < 100 / test::slow_divisor; ++i) {
            world.step(*jobs);
        }
        REQUIRE_GT(world.stats().overflow_manifolds, 0u);
        if (worker_count == 1) {
            expected = world.state_hash();
        }
        REQUIRE_EQ(world.state_hash(), expected);
    }
}
