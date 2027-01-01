#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/mass.h"
#include "wimble/physics/solver_body.h"
#include "wimble/physics/solver_contact.h"
#include "wimble/physics/testing.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <cstring>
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

// The total angular momentum of bodies with the same mass, in world axes, relative to the origin.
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

// The path a box on a slope travels downhill, in the x or z direction. The two directions try the two separate friction
// tangents.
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
    // tan(26.57) = 0.5: below this it stays, above it accelerates with g (sin a - 0.5 cos a).
    for (const bool along_z : {false, true}) {
        REQUIRE_LT(std::abs(slide_distance(25.5f, 600, along_z)), 0.01);
        const f64 slid = slide_distance(35.0f, 120, along_z);
        REQUIRE_GE(slid, 3.22 * 0.98);
        REQUIRE_LE(slid, 3.22 * 1.02);
    }
}

TEST_CASE(twist_friction_stops_a_spinning_box) {
    // A single friction point does not see rotation, without the twist row the box would spin in place forever.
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
            // If the friction center shifted from the middle of the corners the box would tilt and jitter.
            REQUIRE_LT(std::abs(world.state(id).velocity.y), 0.001f);
        }
    }
    REQUIRE_LT(length(world.state(id).angular_velocity), 0.01f);
    // The four corners are r = 0.707 m from the center: the deceleration is mu g r m / I = 25 rad/s^2, 5^2 / (2 * 25)
    // radians until it stops.
    const f32 turned = 2.0f * std::asin(std::abs(world.state(id).rotation.y));
    REQUIRE_GE(turned, 0.45f);
    REQUIRE_LE(turned, 0.55f);
}

TEST_CASE(free_rod_keeps_its_angular_momentum) {
    // The energy and the tumbling stay the same even if the sign of the gyroscopic term is wrong. The angular momentum
    // in world axes does not: with the wrong sign it would change direction several times in the first second. The
    // implicit step reduces it by about 2% per second.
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
    // The second step reuses the old surface, shifted by 15 mm. If the normal force were applied to each body at its
    // own old point, an angular momentum of impulse * 15 mm would arise.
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
    const Hull rubble = make_box({0.1f, 0.1f, 0.1f}); // 0.008 m3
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
    // A soft contact sinks by F / (m w^2), the number of substeps does not change that. 375 kg sits on a 4 kg box: 26
    // mm at 30 Hz, 6.5 mm at 60 Hz.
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
    // 83 mm per step. Contacts are searched once per step, so if a sphere that will touch without entering the 20 mm
    // margin is not found ahead it goes in freely for a whole step.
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
    // 20 rad/s: it turns 19 degrees per step. When a corner touches, the body turns toward its other corner, which must
    // be a point of the surface too.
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

TEST_CASE(grazing_box_is_not_hit_head_on) {
    // A box moving 0.5 m per step grazes the other by 5 mm. If the contact made ahead hit it in the direction of
    // motion, two boxes of equal mass would go on together at 15 m/s.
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
    // The box comes from 3 cm outside the platform's edge and lands on it 36 cm further in. It is already 15 mm from
    // its plane: if the force were applied at the middle of the two points, 18 cm beside the box, it would make it
    // turn.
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
    // 200 bodies running into each other in empty space: internal forces do not change the total momentum.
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
    // Rotation near the middle axis (z) is unstable: the gyroscopic term makes the rod tumble.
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
    // At the end of step 27 the box is 2.5 mm deep, its contact is made in step 28 with 4.41 m/s. The substeps lower it
    // by 5 mm too: the top is at about 0.24 m.
    REQUIRE_GE(highest, 0.22);
    REQUIRE_LE(highest, 0.27);
    // The bouncing ends when it drops below the threshold.
    for (u32 i = 0; i < 180; ++i) {
        world.step(*jobs);
    }
    REQUIRE_LT(length(world.state(id).velocity), 0.01f);
}

TEST_CASE(early_contact_bounces_as_high) {
    // The contact of a box falling from these heights is made in the step before it touches, so one step of gravity is
    // missing.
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
    // They must have separated.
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
    // The ones above come down by one box.
    REQUIRE_EQ(world.stats().manifolds, 4u);
    REQUIRE_LE(std::abs(world.state(bodies[4]).position.y - 4.0), 0.01);
    REQUIRE_LE(std::abs(world.state(bodies[0]).position.y - 1.0), 0.01);
}

namespace {

// More than 32 boxes on top of and below a large moving slab: the colors run out and the overflow set fills.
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
        // A body that shakes up the world: contacts arise and vanish, colors change.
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
    // Every surface with points is in exactly one list.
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
            // One column of the upper layer breaks away from the slab, one column hits its neighbor.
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
    // A color that is not given back only slows things down: after a while the body would put all of its contacts into
    // the overflow set.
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
    // The pairs with small numbers are the first to take the colors.
    for (u32 i = 0; i < 12; ++i) {
        world.destroy_body(boxes[i]);
    }
    world.step(*jobs);
    REQUIRE_EQ(world.stats().manifolds, 28u);
    REQUIRE_EQ(world.stats().overflow_manifolds, 0u);
}

TEST_CASE(crowded_plate_solves_every_contact) {
    // 1,000 crates side by side and touching on a single moving slab: most of the slab's contacts find no color. If
    // each took a separate group, the solver's space would not be enough for the contacts between the crates.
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

// --- Warm start ---

// A body that got the impulses of its contacts in one substep gets the same again at the start of the next one, as if
// every contact had been gone over.
TEST_CASE(warm_start_per_body_matches_per_contact) {
    SolverBody bodies[9] = {};
    UnpushedMotion unpushed[9] = {};
    WorldInertia inertias[1] = {};
    u8 gyroscopic[1] = {};
    for (SolverBody& body : bodies) {
        body.delta_rotation.w = 1.0f;
    }
    bodies[1].gravity = bodies[2].gravity = 9.81f;
    bodies[1].velocity = {1.0f, -2.0f, 0.5f};
    bodies[2].velocity = {-0.5f, 0.25f, 3.0f};
    bodies[2].angular_velocity = {0.5f, 1.0f, -2.0f};
    for (u32 i = 0; i < 9; ++i) {
        std::memcpy(unpushed[i].value, &bodies[i], sizeof(unpushed[i]));
    }

    alignas(64) ContactBatch<f32x8_ref> batch;
    std::memset(&batch, 0, sizeof(batch));
    batch.body_a[0] = 1;
    batch.body_b[0] = 2;
    batch.writes_a = batch.writes_b = 1;
    const auto first_lane = [](f32x8_ref& wide, f32 value) {
        alignas(32) f32 lanes[8] = {value};
        wide = load_aligned<f32x8_ref>(lanes);
    };
    first_lane(batch.normal.y, 1.0f);
    first_lane(batch.tangent.x, 1.0f);
    first_lane(batch.inverse_mass_a, 0.5f);
    first_lane(batch.inverse_mass_b, 0.25f);
    first_lane(batch.inverse_inertia_a.xx, 0.3f);
    first_lane(batch.inverse_inertia_a.zz, 0.7f);
    first_lane(batch.inverse_inertia_b.yy, 0.2f);
    first_lane(batch.inverse_inertia_b.zz, 0.9f);
    for (u32 i = 0; i < 4; ++i) {
        const f32 side = i < 2 ? 1.0f : -1.0f;
        first_lane(batch.points[i].arm_a.x, 0.5f * side);
        first_lane(batch.points[i].arm_a.z, 0.25f);
        first_lane(batch.points[i].arm_b.z, -0.75f * side);
        first_lane(batch.points[i].impulse, 1.0f + static_cast<f32>(i));
    }
    first_lane(batch.center_a.y, 0.5f);
    first_lane(batch.center_b.y, -0.5f);
    first_lane(batch.friction_impulse[0], 0.8f);
    first_lane(batch.friction_impulse[1], -0.4f);
    first_lane(batch.twist_impulse, 0.3f);
    warm_start_contacts(&batch, bodies, 0, 1);

    const u32 awake[2] = {0, 1};
    SolverBody expected[9];
    std::memcpy(expected, bodies, sizeof(bodies));
    SolverBodies source{nullptr, nullptr, awake, 2, 9.81f, 1.0f / 240.0f, expected, nullptr, unpushed, inertias, gyroscopic};
    integrate_velocities<f32x8_ref>(source, 0, 1, true); // the first substep takes nothing from the arrays
    warm_start_contacts(&batch, expected, 0, 1);

    for (u32 i = 0; i < 9; ++i) {
        // Overwritten by the call above.
        unpushed[i] = {};
    }
    const f32 before[2][6] = {{1.0f, -2.0f, 0.5f, 0.0f, 0.0f, 0.0f}, {-0.5f, 0.25f, 3.0f, 0.5f, 1.0f, -2.0f}};
    std::memcpy(unpushed[1].value, before[0], sizeof(before[0]));
    std::memcpy(unpushed[2].value, before[1], sizeof(before[1]));
    source.solver_bodies = bodies;
    integrate_velocities<f32x8_ref>(source, 0, 1, false);
    for (u32 i = 1; i < 3; ++i) {
        REQUIRE_LE(length(bodies[i].velocity - expected[i].velocity), 1e-5f * length(expected[i].velocity));
        REQUIRE_LE(length(bodies[i].angular_velocity - expected[i].angular_velocity),
                   1e-5f * length(expected[i].angular_velocity));
    }
}

// A body created in the slot of one that carried a load falls freely from its first step.
TEST_CASE(reused_body_slot_starts_without_impulse) {
    const Hull ground = make_box({20.0f, 0.5f, 20.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, 0.0, 0.0});
    const BodyId loaded = test::add_body(world, box, BodyType::dynamic, {0.0, 1.0, 0.0});
    const BodyId load = test::add_body(world, box, BodyType::dynamic, {0.0, 2.0, 0.0});
    for (u32 i = 0; i < 30; ++i) {
        world.step(*jobs);
    }
    world.destroy_body(loaded);
    world.destroy_body(load);
    const BodyId first = test::add_body(world, box, BodyType::dynamic, {0.0, 10.0, 0.0});
    const BodyId second = test::add_body(world, box, BodyType::dynamic, {5.0, 10.0, 0.0});
    world.step(*jobs);
    for (const BodyId id : {first, second}) {
        const BodyState state = world.state(id);
        REQUIRE_LE(std::abs(state.velocity.y + 9.81f / 60.0f), 1e-3f);
        REQUIRE_LE(length(Vec3{state.velocity.x, 0.0f, state.velocity.z}) + length(state.angular_velocity), 1e-6f);
    }
}
