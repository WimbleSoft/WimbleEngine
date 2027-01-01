#include "memory/budget_scope.h"
#include "memory/no_heap.h"
#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/platform.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/collide_round.h"
#include "wimble/physics/cook/hull_cook.h"
#include "wimble/physics/mass.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

// --- Ids and limits ---

TEST_CASE(physics_body_keeps_its_state) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    World world;
    world.init(test::small_world());
    const Quat rotation = test::rotation_about({0.0f, 1.0f, 0.0f}, 0.5f);
    const BodyId id = test::add_body(world, box, BodyType::dynamic, {1.0, 2.0, 3.0}, rotation, {4.0f, 5.0f, 6.0f},
                                     {0.1f, 0.2f, 0.3f});
    REQUIRE(world.is_valid(id));
    BodyState state = world.state(id);
    REQUIRE_EQ(state.position.x, 1.0);
    REQUIRE_EQ(state.position.y, 2.0);
    REQUIRE_EQ(state.position.z, 3.0);
    REQUIRE_LE(std::abs(state.rotation.y - rotation.y), 1e-6f);
    REQUIRE_EQ(state.velocity.y, 5.0f);
    REQUIRE_EQ(state.angular_velocity.z, 0.3f);
    world.set_velocity(id, {-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 2.0f});
    state = world.state(id);
    REQUIRE_EQ(state.velocity.x, -1.0f);
    REQUIRE_EQ(state.angular_velocity.z, 2.0f);
}

TEST_CASE(previous_state_is_one_step_behind) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(test::small_world());
    // A body whose origin is not at its center of mass: both states must give the origin.
    ShapeDesc shape;
    shape.hull = &box;
    shape.offset = {1.0f, 0.0f, 0.0f};
    BodyDesc desc;
    desc.shapes = &shape;
    desc.shape_count = 1;
    desc.position = {5.0, 50.0, 0.0};
    desc.velocity = {6.0f, 0.0f, 0.0f};
    desc.angular_velocity = {0.0f, 0.0f, 2.0f};
    const auto require_same = [](const BodyState& a, const BodyState& b) {
        REQUIRE_EQ(a.position.x, b.position.x);
        REQUIRE_EQ(a.position.y, b.position.y);
        REQUIRE_EQ(a.position.z, b.position.z);
        REQUIRE_EQ(a.rotation.z, b.rotation.z);
        REQUIRE_EQ(a.rotation.w, b.rotation.w);
        REQUIRE_EQ(a.velocity.x, b.velocity.x);
        REQUIRE_EQ(a.velocity.y, b.velocity.y);
        REQUIRE_EQ(a.angular_velocity.z, b.angular_velocity.z);
    };
    const BodyId first = world.create_body(desc);
    require_same(world.previous_state(first), world.state(first));
    // Each of the three copies is the previous one at least once.
    for (u32 i = 0; i < 4; ++i) {
        const BodyState before = world.state(first);
        world.step(*jobs);
        require_same(world.previous_state(first), before);
        REQUIRE_LT(world.state(first).position.y, before.position.y);
    }

    // One created in the place of a removed body does not see its history.
    world.destroy_body(first);
    desc.position = {-5.0, 20.0, 0.0};
    const BodyId second = world.create_body(desc);
    REQUIRE_EQ(second.index, first.index);
    require_same(world.previous_state(second), world.state(second));
}

TEST_CASE(stale_id_is_invalid) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    World world;
    REQUIRE(!world.is_valid({0, 1}));
    world.init(test::small_world());
    REQUIRE(!world.is_valid({}));
    REQUIRE(!world.is_valid({5, 0}));
    REQUIRE(!world.is_valid({5, 1}));
    REQUIRE(!world.is_valid({no_index, 1}));
    const BodyId first = test::add_body(world, box, BodyType::dynamic, {0.0, 0.0, 0.0});
    REQUIRE(world.is_valid(first));
    world.destroy_body(first);
    REQUIRE(!world.is_valid(first));
    REQUIRE(!world.is_valid({first.index, first.generation + 1}));
    const BodyId second = test::add_body(world, box, BodyType::fixed, {0.0, 0.0, 0.0});
    REQUIRE_EQ(second.index, first.index);
    REQUIRE(world.is_valid(second));
    REQUIRE(!world.is_valid(first));
}

TEST_CASE(capacity_full_returns_invalid) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    const auto fill = [&](const WorldDesc& desc, u32 expected) {
        World world;
        world.init(desc);
        std::vector<BodyId> bodies;
        for (u32 i = 0; i < expected; ++i) {
            bodies.push_back(test::add_body(world, box, BodyType::dynamic, {i * 3.0, 0.0, 0.0}));
            REQUIRE(world.is_valid(bodies.back()));
        }
        const u64 before = world.state_hash();
        const BodyId rejected = test::add_body(world, box, BodyType::dynamic, {0.0, 9.0, 0.0});
        REQUIRE_EQ(rejected.generation, 0u);
        REQUIRE(!world.is_valid(rejected));
        REQUIRE_EQ(world.state_hash(), before);
        world.step(*jobs);
        REQUIRE_LT(world.state(bodies[0]).position.y, 0.0);

        world.destroy_body(bodies[1]);
        const BodyId replacement = test::add_body(world, box, BodyType::dynamic, {0.0, 9.0, 0.0});
        REQUIRE(world.is_valid(replacement));
        world.step(*jobs);
        REQUIRE_EQ(world.stats().awake_bodies, expected);
        REQUIRE_LT(world.state(replacement).position.y, 9.0);
    };
    WorldDesc desc = test::small_world();
    desc.max_bodies = 4;
    fill(desc, 4);
    desc = test::small_world();
    desc.max_awake = 3;
    fill(desc, 3);
    desc = test::small_world();
    desc.max_shapes = 5;
    fill(desc, 5);
}

TEST_CASE(default_world_fits_the_budget) {
    const test::BudgetScope budget(MemoryTag::physics, 72 * mib);
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    WorldDesc desc;
    desc.has_tiles = true; // the records of the slots must fit too
    world.init(desc);
    test::add_body(world, box, BodyType::dynamic, {0.0, 0.0, 0.0});
    world.step(*jobs);
    REQUIRE_LE(memory_usage(MemoryTag::physics).peak, 72 * mib);
    // The same object can be initialized again.
    world.destroy();
    REQUIRE_EQ(memory_usage(MemoryTag::physics).current, 0u);
    world.init(test::small_world());
    REQUIRE(!world.is_valid({0, 1}));
}

// --- Broken descriptions ---

namespace {

void create_with(const Hull& hull, const DVec3& position, const Quat& rotation) {
    World world;
    world.init(test::small_world());
    test::add_body(world, hull, BodyType::dynamic, position, rotation);
}

void create_shape(const ShapeDesc& shape, u32 count = 1) {
    World world;
    world.init(test::small_world());
    BodyDesc body;
    body.shapes = &shape;
    body.shape_count = count;
    world.create_body(body);
}

} // namespace

CHILD_CASE(child_physics_flat_box) {
    create_with(make_box({1.0f, test::opaque(0.0f), 1.0f}), {}, test::no_rotation);
}

CHILD_CASE(child_physics_nan_position) {
    create_with(make_box({1.0f, 1.0f, 1.0f}), {0.0, test::opaque(std::numeric_limits<f64>::quiet_NaN()), 0.0},
                test::no_rotation);
}

CHILD_CASE(child_physics_zero_rotation) {
    create_with(make_box({1.0f, 1.0f, 1.0f}), {}, {0.0f, 0.0f, 0.0f, test::opaque(0.0f)});
}

CHILD_CASE(child_physics_zero_density) {
    const Hull box = make_box({1.0f, 1.0f, 1.0f});
    ShapeDesc shape;
    shape.hull = &box;
    shape.density = test::opaque(0.0f);
    create_shape(shape);
}

CHILD_CASE(child_physics_infinite_friction) {
    World world;
    world.init(test::small_world());
    world.set_material(1, {.friction = test::opaque(std::numeric_limits<f32>::infinity())});
}

CHILD_CASE(child_physics_infinite_restitution) {
    World world;
    world.init(test::small_world());
    world.set_material(1, {.restitution = test::opaque(std::numeric_limits<f32>::infinity())});
}

CHILD_CASE(child_physics_no_shapes) {
    create_shape({}, test::opaque(0u));
}

CHILD_CASE(child_physics_flat_sphere) {
    ShapeDesc shape;
    shape.type = ShapeType::sphere;
    shape.radius = test::opaque(0.0f);
    create_shape(shape);
}

CHILD_CASE(child_physics_nan_capsule) {
    ShapeDesc shape;
    shape.type = ShapeType::capsule;
    shape.radius = 1.0f;
    shape.half_height = test::opaque(std::numeric_limits<f32>::quiet_NaN());
    create_shape(shape);
}

CHILD_CASE(child_physics_far_position) {
    create_with(make_box({1.0f, 1.0f, 1.0f}), {test::opaque(1e39), 0.0, 0.0}, test::no_rotation);
}

CHILD_CASE(child_physics_moves_too_far) {
    const Hull box = make_box({1.0f, 1.0f, 1.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    const BodyId id = test::add_body(world, box, BodyType::dynamic, {});
    world.requests(0, 0).move(id, {0.0, 0.0, test::opaque(-1e39)}, test::no_rotation);
    world.step(*jobs);
}

CHILD_CASE(child_physics_huge_sphere) {
    ShapeDesc shape;
    shape.type = ShapeType::sphere;
    shape.radius = test::opaque(1e6f);
    create_shape(shape);
}

CHILD_CASE(child_physics_tall_capsule) {
    ShapeDesc shape;
    shape.type = ShapeType::capsule;
    shape.radius = 1.0f;
    shape.half_height = test::opaque(1001.0f);
    create_shape(shape);
}

CHILD_CASE(child_physics_huge_box) {
    create_with(make_box({1.0f, test::opaque(1001.0f), 1.0f}), {}, test::no_rotation);
}

CHILD_CASE(child_physics_far_offset) {
    ShapeDesc shape;
    shape.type = ShapeType::sphere;
    shape.radius = 1.0f;
    shape.offset.x = test::opaque(1001.0f);
    create_shape(shape);
}

CHILD_CASE(child_physics_destroys_twice) {
    const Hull box = make_box({1.0f, 1.0f, 1.0f});
    World world;
    world.init(test::small_world());
    const BodyId id = test::add_body(world, box, BodyType::dynamic, {});
    world.destroy_body(id);
    world.destroy_body(id);
}

CHILD_CASE(child_physics_moves_a_fixed_body) {
    const Hull box = make_box({1.0f, 1.0f, 1.0f});
    World world;
    world.init(test::small_world());
    world.set_velocity(test::add_body(world, box, BodyType::fixed, {}), {1.0f, 0.0f, 0.0f}, {});
}

TEST_CASE(bad_shape_checks) {
    test::require_child_stops("child_physics_flat_box", "hull has no volume");
    test::require_child_stops("child_physics_nan_position", "body position is not finite");
    test::require_child_stops("child_physics_zero_rotation", "body rotation is not a unit quaternion");
    test::require_child_stops("child_physics_zero_density", "shape density must be positive");
    test::require_child_stops("child_physics_infinite_friction", "friction and restitution must be finite");
    test::require_child_stops("child_physics_infinite_restitution", "friction and restitution must be finite");
    test::require_child_stops("child_physics_no_shapes", "body needs 1 to 32 shapes, got 0");
    test::require_child_stops("child_physics_flat_sphere", "shape radius must be positive");
    test::require_child_stops("child_physics_nan_capsule", "capsule half height must be finite");
    test::require_child_stops("child_physics_far_position", "body position is farther than");
    test::require_child_stops("child_physics_moves_too_far", "body position is farther than");
    test::require_child_stops("child_physics_huge_sphere", "shape is larger than");
    test::require_child_stops("child_physics_tall_capsule", "shape is larger than");
    test::require_child_stops("child_physics_huge_box", "shape is larger than");
    test::require_child_stops("child_physics_far_offset", "shape offset is longer than");
    test::require_child_stops("child_physics_destroys_twice", "does not exist");
    test::require_child_stops("child_physics_moves_a_fixed_body", "cannot have a velocity");
}

// --- Mass ---

namespace {

void require_close(f64 value, f64 expected, f64 relative) {
    REQUIRE_LE(std::abs(value - expected), std::abs(expected) * relative);
}

} // namespace

TEST_CASE(mass_of_round_shapes) {
    ShapeDesc sphere;
    sphere.type = ShapeType::sphere;
    sphere.radius = 0.5f;
    const MassProperties ball = shape_mass(sphere);
    require_close(ball.mass, 523.598776, 1e-5);
    require_close(ball.inertia.cx.x, 52.3598776, 1e-5);

    // The capsule is compared with a sum of thin slices.
    ShapeDesc capsule;
    capsule.type = ShapeType::capsule;
    capsule.radius = 0.3f;
    capsule.half_height = 0.6f;
    f64 mass = 0.0;
    f64 along = 0.0;
    f64 across = 0.0;
    constexpr u32 slices = 20'000;
    const f64 radius = 0.3;
    const f64 half = 0.6;
    const f64 thickness = 2.0 * (half + radius) / slices;
    for (u32 i = 0; i < slices; ++i) {
        const f64 y = -(half + radius) + (i + 0.5) * thickness;
        const f64 past = std::fmax(std::abs(y) - half, 0.0);
        const f64 square = radius * radius - past * past;
        const f64 slice = 1000.0 * 3.14159265358979 * square * thickness;
        mass += slice;
        along += 0.5 * slice * square;
        across += slice * (0.25 * square + y * y);
    }
    const MassProperties pill = shape_mass(capsule);
    require_close(pill.mass, mass, 1e-5);
    require_close(pill.inertia.cy.y, along, 1e-5);
    require_close(pill.inertia.cx.x, across, 1e-5);
    require_close(pill.inertia.cz.z, across, 1e-5);
}

TEST_CASE(mass_of_compound_body) {
    // Two cubes end to end are the same as one long box. The second cube is turned by 90 degrees.
    const Hull cube = make_box({0.5f, 0.5f, 0.5f});
    const Hull bar = make_box({1.0f, 0.5f, 0.5f});
    ShapeDesc cubes[2];
    cubes[0].hull = &cube;
    cubes[0].offset = {1.0f, 2.0f, 3.0f};
    cubes[1].hull = &cube;
    cubes[1].offset = {2.0f, 2.0f, 3.0f};
    cubes[1].rotation = test::rotation_about({0.0f, 0.0f, 1.0f}, 1.57079633f);
    ShapeDesc single;
    single.hull = &bar;
    single.offset = {1.5f, 2.0f, 3.0f};

    const MassProperties both = body_mass(cubes, 2);
    const MassProperties whole = body_mass(&single, 1);
    require_close(both.mass, whole.mass, 1e-6);
    REQUIRE_LE(length(both.center - Vec3{1.5f, 2.0f, 3.0f}), 1e-5f);
    require_close(both.inertia.cx.x, whole.inertia.cx.x, 1e-5);
    require_close(both.inertia.cy.y, whole.inertia.cy.y, 1e-5);
    require_close(both.inertia.cz.z, whole.inertia.cz.z, 1e-5);
    REQUIRE_LE(std::abs(both.inertia.cy.x), 0.05f);
    REQUIRE_LE(std::abs(both.inertia.cz.x), 0.05f);
    REQUIRE_LE(std::abs(both.inertia.cz.y), 0.05f);
}

TEST_CASE(dynamic_body_turns_about_its_center_of_mass) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    ShapeDesc shapes[2];
    shapes[0].hull = &box;
    shapes[1].hull = &box;
    shapes[1].offset = {2.0f, 0.0f, 0.0f};
    BodyDesc desc;
    desc.shapes = shapes;
    desc.shape_count = 2;
    desc.angular_velocity = {0.0f, 0.0f, 3.0f};
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    WorldDesc world_desc = test::small_world();
    world_desc.gravity = 0.0f;
    world.init(world_desc);
    const BodyId turning = world.create_body(desc);
    desc.type = BodyType::kinematic;
    desc.position = {0.0, 10.0, 0.0};
    const BodyId driven = world.create_body(desc);
    for (u32 i = 0; i < 30; ++i) {
        world.step(*jobs);
    }
    // The center of mass (1, 0, 0) stays in place, the origin turns around it.
    const BodyState state = world.state(turning);
    const DVec3 center = state.position + rotate(state.rotation, {1.0f, 0.0f, 0.0f});
    REQUIRE_LE(std::abs(center.x - 1.0), 1e-5);
    REQUIRE_LE(std::abs(center.y), 1e-5);
    REQUIRE_GT(std::abs(state.position.y), 0.5);
    // A kinematic body turns around its origin. Its own shapes do not touch each other.
    REQUIRE_EQ(world.state(driven).position.x, 0.0);
    REQUIRE_EQ(world.state(driven).position.y, 10.0);
    REQUIRE_EQ(world.stats().pairs, 0u);
}

// --- Motion ---

namespace {

void require_free_fall(const DVec3& start) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(test::small_world());
    const BodyId falling = test::add_body(world, box, BodyType::dynamic, start, test::no_rotation, {3.0f, 0.0f, 0.0f});
    const BodyId driven = test::add_body(world, box, BodyType::kinematic, start + Vec3{0.0f, 0.0f, 50.0f},
                                         test::no_rotation, {0.0f, 1.0f, 0.0f});
    const BodyId ground = test::add_body(world, box, BodyType::fixed, start + Vec3{0.0f, 0.0f, -50.0f});
    for (u32 i = 0; i < 120; ++i) {
        world.step(*jobs);
    }
    // The velocity advances first, then the position: in n substeps g h^2 n (n + 1) / 2.
    const f64 h = 1.0 / 240.0;
    const f64 fallen = 9.81 * h * h * 480.0 * 481.0 / 2.0;
    const BodyState state = world.state(falling);
    REQUIRE_LE(std::abs(state.position.y - (start.y - fallen)), 1e-3);
    REQUIRE_LE(std::abs(state.position.x - (start.x + 6.0)), 1e-3);
    REQUIRE_LE(std::abs(state.velocity.y + 19.62f), 1e-3f);
    REQUIRE_LE(std::abs(world.state(driven).position.y - (start.y + 2.0)), 1e-3);
    REQUIRE_EQ(world.state(ground).position.y, start.y);
}

} // namespace

TEST_CASE(free_fall) {
    require_free_fall({0.0, 100.0, 0.0});
}

TEST_CASE(far_from_origin) {
    require_free_fall({100'000.0, 100.0, -100'000.0});
}

TEST_CASE(physics_speed_is_limited) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    const BodyId id = test::add_body(world, box, BodyType::dynamic, {}, test::no_rotation, {3000.0f, 0.0f, 0.0f},
                                     {0.0f, 5000.0f, 0.0f});
    world.step(*jobs);
    REQUIRE_LE(length(world.state(id).velocity), 400.1f);
    REQUIRE_LE(length(world.state(id).angular_velocity), 189.0f);
    REQUIRE_LE(std::abs(length(world.state(id).rotation) - 1.0f), 1e-5f);
}

// --- Pairs and contacts ---

namespace {

WorldDesc weightless_world() {
    WorldDesc desc = test::small_world();
    desc.gravity = 0.0f;
    return desc;
}

} // namespace

TEST_CASE(world_finds_and_drops_contacts) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    // The same far away: the boxes are rounded outward, the contact is computed from a 32-bit difference.
    for (const f64 far_x : {0.0, 100'000.0}) {
        World world;
        world.init(weightless_world());
        // Two static bodies are not paired with each other.
        test::add_body(world, ground, BodyType::fixed, {far_x, 0.0, 0.0});
        test::add_body(world, ground, BodyType::fixed, {far_x, -0.5, 0.0});
        const BodyId id = test::add_body(world, box, BodyType::dynamic, {far_x, 1.015, 0.0});
        world.step(*jobs);
        REQUIRE_EQ(world.stats().pairs, 1u);
        REQUIRE_EQ(world.stats().new_pairs, 1u);
        REQUIRE_EQ(world.stats().manifolds, 1u);
        REQUIRE_EQ(world.stats().points, 4u);
        REQUIRE_EQ(world.stats().reused_manifolds, 0u);
        world.step(*jobs);
        REQUIRE_EQ(world.stats().new_pairs, 0u);
        REQUIRE_EQ(world.stats().reused_manifolds, 1u);

        // When they move apart the pair is removed, when they return it is set up again.
        world.set_velocity(id, {0.0f, 6.0f, 0.0f}, {});
        u32 ended = 0;
        for (u32 i = 0; i < 20; ++i) {
            world.step(*jobs);
            ended += world.stats().ended_pairs;
        }
        REQUIRE_EQ(ended, 1u);
        REQUIRE_EQ(world.stats().pairs, 0u);
        world.set_velocity(id, {0.0f, -6.0f, 0.0f}, {});
        for (u32 i = 0; i < 20; ++i) {
            world.step(*jobs);
        }
        world.set_velocity(id, {}, {});
        world.step(*jobs);
        REQUIRE_EQ(world.stats().pairs, 1u);
        REQUIRE_EQ(world.stats().manifolds, 1u);

        world.destroy_body(id);
        REQUIRE_EQ(world.contacts().count(), 0u);
        world.step(*jobs);
        REQUIRE_EQ(world.stats().pairs, 0u);
    }
}

TEST_CASE(late_fixed_body_meets_resting_body) {
    // A new static body must be paired also with a body that does not leave its box.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless_world());
    test::add_body(world, box, BodyType::dynamic, {0.0, 1.0, 0.0});
    test::add_body(world, box, BodyType::kinematic, {1.0, 0.0, 0.0});
    world.step(*jobs);
    world.step(*jobs);
    const u32 before = world.stats().pairs;
    test::add_body(world, box, BodyType::fixed, {0.0, 0.0, 0.0});
    world.step(*jobs);
    REQUIRE_EQ(world.stats().pairs, before + 1);
    REQUIRE_GE(world.stats().manifolds, 1u);
}

TEST_CASE(boxes_that_meet_at_a_corner_make_no_pair) {
    // The enlarged boxes of the spheres overlap, the spheres themselves are half a meter apart.
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless_world());
    test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {0.0, 0.0, 0.0});
    const BodyId id = test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {0.9, 0.9, 0.9});
    world.step(*jobs);
    REQUIRE_EQ(world.stats().pairs, 0u);
    // When they come closer the pair is still set up.
    world.set_velocity(id, {-1.0f, -1.0f, -1.0f}, {});
    u32 touched = 0;
    for (u32 i = 0; i < 30; ++i) {
        world.step(*jobs);
        touched += world.stats().manifolds;
    }
    REQUIRE_GT(touched, 0u);
}

// Brute force: every two shapes that touch at the start of the step have a pair in that step.
TEST_CASE(every_touching_pair_is_found) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
    std::mt19937 random(43);
    std::vector<Vec3> cloud;
    for (u32 i = 0; i < 16; ++i) {
        // The origin is outside the stone: the middle of the box turns around the body.
        cloud.push_back(test::random_vec3(random) * 0.35f + Vec3{0.6f, 0.2f, 0.0f});
    }
    const Hull* const stone = cook_hull(arena, cloud.data(), 16);
    REQUIRE(stone != nullptr);
    const Hull bar = make_box({0.08f, 0.08f, 0.8f});
    const Hull ground = make_box({6.0f, 0.5f, 6.0f});

    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(test::small_world());
    std::vector<Shape> shapes;
    std::vector<BodyId> bodies;
    const auto add = [&](const ShapeDesc& source, BodyDesc body) {
        body.shapes = &source;
        body.shape_count = 1;
        bodies.push_back(world.create_body(body));
        REQUIRE(world.is_valid(bodies.back()));
        Shape shape{};
        shape.type = source.type;
        if (source.type == ShapeType::hull) {
            shape.hull = source.hull;
        } else {
            shape.round = {source.radius, source.half_height};
        }
        shape.rotation = test::no_rotation;
        shape.body = bodies.back().index;
        shape.radius = outer_radius(shape);
        shapes.push_back(shape);
    };
    ShapeDesc source;
    BodyDesc body;
    source.hull = &ground;
    body.type = BodyType::fixed;
    body.position = {0.0, -3.0, 0.0};
    add(source, body);
    body.type = BodyType::dynamic;
    constexpr u32 count = test::slow_divisor == 1 ? 120 : 40;
    constexpr f32 spread = test::slow_divisor == 1 ? 2.0f : 1.4f;
    for (u32 i = 0; i < count; ++i) {
        source = {};
        if (i % 4 < 2) {
            source.hull = i % 4 == 0 ? stone : &bar;
        } else {
            source.type = i % 4 == 2 ? ShapeType::sphere : ShapeType::capsule;
            source.radius = 0.2f;
            source.half_height = i % 4 == 2 ? 0.0f : 0.4f;
        }
        body.position = DVec3{} + test::random_vec3(random) * spread;
        body.rotation = test::random_rotation(random);
        body.velocity = test::random_vec3(random) * 6.0f;
        body.angular_velocity = test::random_vec3(random) * 8.0f;
        add(source, body);
    }

    u32 found = 0;
    std::vector<BodyRecord> records(bodies.size());
    std::vector<u64> touching;
    for (u32 step = 0; step < (test::slow_divisor == 1 ? 90u : 20u); ++step) {
        for (usize i = 0; i < bodies.size(); ++i) {
            const BodyState state = world.state(bodies[i]);
            records[i].position = state.position;
            records[i].rotation = state.rotation;
        }
        touching.clear();
        for (u32 i = 0; i < bodies.size(); ++i) {
            for (u32 j = i + 1; j < bodies.size(); ++j) {
                if (length(to_vec3(records[j].position - records[i].position)) <=
                        shapes[i].radius + shapes[j].radius + contact_margin &&
                    are_touching(shapes[i], shapes[j], records[i], records[j])) {
                    touching.push_back(pair_key(i, j));
                }
            }
        }
        world.step(*jobs);
        REQUIRE_EQ(world.stats().dropped_pairs, 0u);
        for (const u64 key : touching) {
            REQUIRE(world.contacts().has(key));
        }
        found += static_cast<u32>(touching.size());
        test::progress();
    }
    REQUIRE_GT(found, 100u);
}

TEST_CASE(dropped_pairs_come_back) {
    // Four bodies inside each other want six pairs, there is space for four.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    WorldDesc desc = weightless_world();
    desc.max_pairs = 4;
    World world;
    world.init(desc);
    BodyId bodies[4];
    for (u32 i = 0; i < 4; ++i) {
        bodies[i] = test::add_body(world, box, BodyType::dynamic, {i * 0.1, 0.0, 0.0});
    }
    for (u32 i = 0; i < 3; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.stats().pairs, 4u);
        REQUIRE_EQ(world.stats().dropped_pairs, 2u);
    }
    world.destroy_body(bodies[0]);
    world.step(*jobs);
    REQUIRE_EQ(world.stats().pairs, 3u);
    REQUIRE_EQ(world.stats().dropped_pairs, 0u);
}

TEST_CASE(fixed_pairs_come_first_when_full) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    WorldDesc desc = weightless_world();
    desc.max_pairs = 4;
    World world;
    world.init(desc);
    for (u32 i = 0; i < 4; ++i) {
        test::add_body(world, box, BodyType::dynamic, {i * 0.1, 1.0, 0.0});
    }
    const BodyId floor = test::add_body(world, ground, BodyType::fixed, {});
    world.step(*jobs);
    REQUIRE_EQ(world.stats().dropped_pairs, 6u);
    for (u32 i = 0; i < world.contacts().end(); ++i) {
        const ContactPair& pair = world.contacts().pair(i);
        REQUIRE(pair.body_a == floor.index || pair.body_b == floor.index);
    }
}

namespace {

// Does the body have a contact with the ground that has space in the solver.
bool is_solved_with(const World& world, BodyId body, BodyId floor) {
    const ContactSet& contacts = world.contacts();
    for (u32 i = 0; i < contacts.live_count(); ++i) {
        const ContactPair& pair = contacts.pair(contacts.live_pairs()[i]);
        const bool matches = (pair.body_a == body.index && pair.body_b == floor.index) ||
                             (pair.body_a == floor.index && pair.body_b == body.index);
        if (matches && pair.manifold != no_index && contacts.manifold(pair.manifold).slot != no_index) {
            return true;
        }
    }
    return false;
}

// After overlapping boxes high up have filled the limit of desc, a box is put on the ground.
void require_floor_holds(const WorldDesc& desc, u32 crowd) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(desc);
    const BodyId floor = test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    for (u32 i = 0; i < crowd; ++i) {
        test::add_body(world, box, BodyType::dynamic, {i * 0.005, 500.0, 0.0});
    }
    // A single step: overlapping boxes move apart in a few steps and make room.
    world.step(*jobs);
    REQUIRE_GT(world.stats().dropped_pairs + world.stats().dropped_manifolds, 0u);
    const BodyId late = test::add_body(world, box, BodyType::dynamic, {0.0, 0.5, 0.0});
    REQUIRE(world.is_valid(late));
    // A box that is not held falls below 0.49 in three steps, in a slow build half of that is enough.
    constexpr u32 steps = test::slow_divisor == 1 ? 60 : 30;
    for (u32 i = 0; i < steps; ++i) {
        world.step(*jobs);
        REQUIRE(is_solved_with(world, late, floor));
        REQUIRE_GT(world.state(late).position.y, 0.49);
    }
}

} // namespace

TEST_CASE(full_pair_pool_keeps_the_floor) {
    // 15 bodies have 105 pairs.
    WorldDesc desc = test::small_world();
    desc.max_pairs = 100;
    require_floor_holds(desc, 15);
}

TEST_CASE(full_surface_pool_keeps_the_floor) {
    // There is space for all pairs, but for only 80 of the 105 surfaces.
    WorldDesc desc = test::small_world();
    desc.max_manifolds = 80;
    require_floor_holds(desc, 15);
}

TEST_CASE(separated_pairs_return_their_surfaces) {
    // A pool with 40 places: if the box did not give its surface back each time it touches the ground and leaves, it
    // would be full in a few rounds.
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.1f, 0.1f, 0.1f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    WorldDesc desc = weightless_world();
    desc.max_manifolds = 40;
    World world;
    world.init(desc);
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    std::vector<BodyId> boxes;
    for (u32 i = 0; i < 30; ++i) {
        boxes.push_back(test::add_body(world, box, BodyType::dynamic, {i % 6 - 2.5, 0.1, i / 6 - 2.0}));
    }
    for (u32 round = 0; round < 5; ++round) {
        for (const f32 speed : {0.0f, 1.5f, -1.5f}) {
            for (const BodyId id : boxes) {
                world.set_velocity(id, {0.0f, speed, 0.0f}, {});
            }
            // Steps of 2.5 cm: it separates in the second step, but the pair stays.
            for (u32 i = 0; i < 3; ++i) {
                world.step(*jobs);
                REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
            }
            // On the way down the last step starts 2.5 cm from the ground, the contact is made only in the next round.
            if (speed >= 0.0f) {
                REQUIRE_EQ(world.contacts().available_manifolds(), speed > 0.0f ? 40u : 10u);
            }
        }
    }
}

TEST_CASE(full_solver_keeps_the_floor) {
    // 40 bodies have 780 surfaces, a solver for 41 bodies takes at most 592 of them.
    WorldDesc desc = test::small_world();
    desc.max_awake = 41;
    require_floor_holds(desc, 40);
}

// --- Sameness and memory ---

namespace {

u64 mix_bytes(u64 hash, const void* data, usize bytes) {
    const u8* const source = static_cast<const u8*>(data);
    for (usize i = 0; i < bytes; ++i) {
        hash = (hash ^ source[i]) * 0x100000001B3;
    }
    return hash;
}

// The numbers and points must be the same too: a difference that would change the motion only in later steps shows up
// here at once.
u64 contact_hash(const ContactSet& contacts) {
    u64 hash = 0xCBF29CE484222325;
    for (u32 i = 0; i < contacts.end(); ++i) {
        const ContactPair& pair = contacts.pair(i);
        if (pair.shape_a == no_index) {
            continue;
        }
        hash = mix_bytes(hash, &i, sizeof(i));
        hash = mix_bytes(hash, &pair, sizeof(pair));
        if (pair.point_count != 0) {
            const Manifold& manifold = contacts.manifold(pair.manifold);
            hash = mix_bytes(hash, manifold.points, pair.point_count * sizeof(ManifoldPoint));
            hash = mix_bytes(hash, &manifold.normal, sizeof(manifold.normal));
        }
    }
    return hash;
}

// In slow builds fewer bodies at the same density, and fewer steps.
constexpr u32 swarm_size = test::slow_divisor == 1 ? 300 : 90;
constexpr f32 swarm_spread = test::slow_divisor == 1 ? 4.0f : 2.7f;
constexpr u32 swarm_steps = test::slow_divisor == 1 ? 40 : 24;

// Boxes turning in the air and passing through each other, and a floor.
struct Swarm {
    Swarm() {
        std::mt19937 random(41);
        for (Hull& hull : hulls) {
            const f32 x = test::random_between(random, 0.2f, 0.6f);
            const f32 y = test::random_between(random, 0.2f, 0.6f);
            const f32 z = test::random_between(random, 0.2f, 0.6f);
            hull = make_box({x, y, z});
        }
        ground = make_box({20.0f, 0.5f, 20.0f});
    }

    void fill(World& world, u32 count) const {
        std::mt19937 random(42);
        test::add_body(world, ground, BodyType::fixed, {0.0, -4.0, 0.0});
        for (u32 i = 0; i < count; ++i) {
            const Vec3 place = test::random_vec3(random) * swarm_spread;
            const Quat rotation = test::random_rotation(random);
            const Vec3 velocity = test::random_vec3(random) * 4.0f;
            const Vec3 spin = test::random_vec3(random) * 5.0f;
            test::add_body(world, hulls[i % 8], i % 20 == 0 ? BodyType::kinematic : BodyType::dynamic,
                           DVec3{} + place, rotation, velocity, spin);
        }
    }

    Hull hulls[8];
    Hull ground;
};

struct SwarmResult {
    u64 state;
    u64 contacts;
    u32 most_manifolds;
    u32 ended;
    u32 dropped;
};

SwarmResult run_swarm(const Swarm& swarm, u32 worker_count, const WorldDesc& desc) {
    test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
    World world;
    world.init(desc);
    swarm.fill(world, swarm_size);
    SwarmResult result{0, 0, 0, 0, 0};
    for (u32 i = 0; i < swarm_steps; ++i) {
        if (i == swarm_steps / 2) {
            // Bodies removed and added in between mix up the numbers.
            for (u32 index = 10; index < 40; ++index) {
                world.destroy_body({index, 1});
            }
            for (u32 j = 0; j < 20; ++j) {
                test::add_body(world, swarm.hulls[j % 8], BodyType::dynamic, {j * 0.2, 0.0, 0.0});
            }
        }
        world.step(*jobs);
        result.contacts = (result.contacts ^ contact_hash(world.contacts())) * 0x100000001B3;
        result.most_manifolds =
            world.stats().manifolds > result.most_manifolds ? world.stats().manifolds : result.most_manifolds;
        result.ended += world.stats().ended_pairs;
        result.dropped += world.stats().dropped_pairs + world.stats().dropped_manifolds;
    }
    result.state = world.state_hash();
    test::progress();
    return result;
}

void require_same_for_any_workers(const WorldDesc& desc, bool drops) {
    const Swarm swarm;
    const SwarmResult expected = run_swarm(swarm, 1, desc);
    REQUIRE_GT(expected.most_manifolds, drops ? 5u : 50u);
    REQUIRE_EQ(expected.dropped != 0, drops);
    if (!drops) {
        REQUIRE_GT(expected.ended, 50u);
    }
    for (const u32 worker_count : {2u, 7u, 32u}) {
        const SwarmResult result = run_swarm(swarm, worker_count, desc);
        REQUIRE_EQ(result.state, expected.state);
        REQUIRE_EQ(result.contacts, expected.contacts);
        REQUIRE_EQ(result.dropped, expected.dropped);
    }
}

} // namespace

TEST_CASE(physics_same_hash_any_workers) {
    require_same_for_any_workers(test::small_world(), false);
}

TEST_CASE(physics_same_hash_when_pairs_overflow) {
    WorldDesc desc = test::small_world();
    desc.max_pairs = 100;
    require_same_for_any_workers(desc, true);
}

TEST_CASE(physics_same_hash_when_surfaces_overflow) {
    WorldDesc desc = test::small_world();
    desc.max_manifolds = 40;
    require_same_for_any_workers(desc, true);
}

TEST_CASE(physics_same_contacts_when_everything_touches_at_once) {
    // The 4,950 surfaces of 100 bodies do not fit in the buffer of about 3,000 places of a world for 101 bodies. In the
    // second world the surface pool fills up too. In a slow build spheres: the number of surfaces is the same,
    // computing and solving them is much shorter.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    const u32 skipped_workers = test::slow_divisor == 1 ? 0 : 2;
    const u32 steps = test::slow_divisor == 1 ? 3 : 2;
    for (const u32 max_manifolds : {16384u, 4000u}) {
        WorldDesc desc = weightless_world();
        desc.max_awake = 101;
        desc.max_manifolds = max_manifolds;
        desc.substeps = test::slow_divisor == 1 ? desc.substeps : 1;
        u64 expected = 0;
        for (const u32 worker_count : {1u, 2u, 7u}) {
            if (worker_count == skipped_workers) {
                continue;
            }
            test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
            World world;
            world.init(desc);
            for (u32 i = 0; i < 100; ++i) {
                const DVec3 place{i * 0.001, 0.0, 0.0};
                const BodyId id = test::slow_divisor == 1
                                      ? test::add_body(world, box, BodyType::dynamic, place)
                                      : test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, place);
                REQUIRE(world.is_valid(id));
            }
            u64 hash = 0;
            for (u32 i = 0; i < steps; ++i) {
                world.step(*jobs);
                hash = (hash ^ contact_hash(world.contacts())) * 0x100000001B3;
                if (i == 0) {
                    REQUIRE_EQ(world.stats().manifolds, max_manifolds < 4950 ? max_manifolds : 4950u);
                }
            }
            if (worker_count == 1) {
                expected = hash;
            }
            REQUIRE_EQ(hash, expected);
            test::progress();
        }
    }
}

TEST_CASE(physics_same_contacts_when_the_new_pair_list_overflows) {
    // The 7,140 pairs of 120 bodies do not even fit in the temporary list of 4,224 places of a world for 100 pairs.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    WorldDesc desc = weightless_world();
    desc.max_pairs = 100;
    u64 expected = 0;
    for (const u32 worker_count : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        World world;
        world.init(desc);
        for (u32 i = 0; i < 120; ++i) {
            test::add_body(world, box, BodyType::dynamic, {i * 0.001, 0.0, 0.0});
        }
        u64 hash = 0;
        for (u32 i = 0; i < 3; ++i) {
            world.step(*jobs);
            REQUIRE_EQ(world.stats().pairs, 100u);
            REQUIRE_GT(world.stats().dropped_pairs, 1000u);
            hash = (hash ^ contact_hash(world.contacts())) * 0x100000001B3;
        }
        if (worker_count == 1) {
            expected = hash;
        }
        REQUIRE_EQ(hash, expected);
    }
}

// The 4,186 pairs of 92 bodies fit in a list of 66 blocks with one worker. When the last search part falls to a worker
// alone 67 blocks are needed and the list overflows: the ones waiting must still be the same.
TEST_CASE(physics_same_steps_when_only_many_workers_overflow) {
    // The distribution of the parts depends on timing, it is tried several times.
    constexpr u32 rounds = test::slow_divisor == 1 ? 4 : 2;
    WorldDesc desc = weightless_world();
    desc.max_pairs = 100;
    std::vector<u64> expected;
    for (const u32 worker_count : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        for (u32 round = 0; round < (worker_count == 1 ? 1u : rounds); ++round) {
            World world;
            world.init(desc);
            for (u32 i = 0; i < 92; ++i) {
                test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {i * 0.001, 0.0, 0.0});
            }
            usize place = 0;
            for (u32 step = 0; step < 6; ++step) {
                if (step == 2) {
                    world.destroy_body({40, 1});
                }
                world.step(*jobs);
                const u64 seen[3] = {world.state_hash(), contact_hash(world.contacts()), world.stats().dropped_pairs};
                for (const u64 value : seen) {
                    if (worker_count == 1) {
                        expected.push_back(value);
                    }
                    REQUIRE_EQ(value, expected[place]);
                    ++place;
                }
            }
        }
        test::progress();
    }
}

TEST_CASE(physics_step_allocates_nothing) {
    const Swarm swarm;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(test::small_world());
    swarm.fill(world, 100);
    for (u32 i = 0; i < 10; ++i) {
        world.step(*jobs);
    }
    const u64 commits = platform::vm_commit_call_count();
    test::require_no_heap([&] {
        for (u32 i = 0; i < 300 / test::slow_divisor; ++i) {
            world.step(*jobs);
        }
        return world.stats().awake_bodies == 100;
    });
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
}
