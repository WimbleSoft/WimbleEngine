#include "memory/no_heap.h"
#include "physics/physics_support.h"
#include "physics/ragdoll.h"
#include "physics/scenes.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/platform.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/sleep.h"
#include "wimble/physics/testing.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <vector>

using namespace wimble;
using namespace wimble::physics;
using samples::physics::run_until_asleep;

namespace {

constexpr u32 five_seconds = 300;

WorldDesc sleeping_world() {
    WorldDesc desc = test::small_world();
    desc.allow_sleep = true;
    return desc;
}

WorldDesc weightless_sleeping_world() {
    WorldDesc desc = sleeping_world();
    desc.gravity = 0.0f;
    return desc;
}

// Boxes on top of each other on ground with its top at y = 0, with two workers to take the step.
struct StackScene {
    explicit StackScene(u32 boxes, const WorldDesc& desc = sleeping_world()) : jobs(JobSystemDesc{.worker_count = 2}) {
        world.init(desc);
        ground = test::add_body(world, slab, BodyType::fixed, {0.0, -0.5, 0.0});
        for (u32 i = 0; i < boxes; ++i) {
            stack.push_back(test::add_body(world, box, BodyType::dynamic, {0.0, 0.5 + i, 0.0}));
        }
    }

    void step(u32 count) {
        for (u32 i = 0; i < count; ++i) {
            world.step(*jobs);
        }
    }
    void require_sleep() {
        run_until_asleep(world, *jobs, five_seconds);
        REQUIRE_EQ(world.awake_count(), 0u);
    }
    void require_awake(bool awake) const {
        for (const BodyId id : stack) {
            REQUIRE_EQ(world.is_awake(id), awake);
        }
    }

    Hull slab = make_box({20.0f, 0.5f, 20.0f});
    Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs;
    World world;
    BodyId ground;
    std::vector<BodyId> stack;
};

} // namespace

TEST_CASE(island_forest_ignores_the_join_order) {
    constexpr u32 count = 1000;
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
    IslandForest islands;
    islands.init(arena, count);
    test::JobScope jobs(JobSystemDesc{.worker_count = 7});
    for (u32 round = 0; round < 200 / test::slow_divisor; ++round) {
        for (u32 i = 0; i < count; ++i) {
            islands.reset(i);
        }
        // Those with the same remainder of seven are one chain, the links are set up from the end and from the middle
        // at the same time.
        jobs->parallel_for(count - 7, 4, [&](usize begin, usize end, u32) {
            for (usize i = begin; i < end; ++i) {
                const u32 link = static_cast<u32>(i * 389 % (count - 7));
                islands.join(link + 7, link);
            }
        });
        for (u32 i = 0; i < count; ++i) {
            REQUIRE_EQ(islands.find(i), i % 7);
        }
    }
}

TEST_CASE(stack_sleeps) {
    StackScene scene(4);
    World& world = scene.world;
    scene.step(20);
    scene.require_awake(true); // it does not sleep before half a second has passed
    scene.require_sleep();
    REQUIRE_EQ(world.stats().sleeping_bodies, 4u);

    const u64 hash = world.state_hash();
    for (u32 i = 0; i < 600; ++i) {
        scene.step(1);
        REQUIRE_EQ(world.state_hash(), hash); // all three copies are the same
    }
    scene.require_awake(false);
    REQUIRE_EQ(world.stats().pairs, 0u);
    REQUIRE_EQ(world.stats().manifolds, 0u);
    // The contacts of a sleeper are in place.
    REQUIRE_EQ(world.contacts().count(), 4u);
}

TEST_CASE(falling_body_does_not_sleep) {
    // At its highest point it stands still for a moment, if it fell asleep it would hang in the air.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(sleeping_world());
    const BodyId id =
        test::add_body(world, box, BodyType::dynamic, {0.0, 50.0, 0.0}, test::no_rotation, {0.0f, 4.905f, 0.0f});
    for (u32 i = 0; i < 90; ++i) {
        world.step(*jobs);
        REQUIRE(world.is_awake(id));
    }
    REQUIRE_LT(world.state(id).position.y, 49.0);
}

TEST_CASE(woken_stack_stays_still) {
    StackScene scene(3);
    World& world = scene.world;
    scene.require_sleep();
    // The load the ground carries: the weight of 3 x 1,000 kg in one substep.
    f32 load = 0.0f;
    for (u32 i = 0; i < world.contacts().end(); ++i) {
        const ContactPair& pair = world.contacts().pair(i);
        if (pair.shape_a == no_index || (pair.body_a != scene.ground.index && pair.body_b != scene.ground.index)) {
            continue;
        }
        for (u32 k = 0; k < pair.point_count; ++k) {
            load += world.contacts().manifold(pair.manifold).points[k].normal_impulse;
        }
    }
    const f32 weight = 3000.0f * 9.81f / 240.0f;
    REQUIRE_LT(std::abs(load - weight), 0.05f * weight);

    const DVec3 top = world.state(scene.stack[2]).position;
    world.wake(scene.stack[0]);
    for (u32 i = 0; i < 20; ++i) {
        scene.step(1);
        scene.require_awake(true);
        REQUIRE_LT(length(world.state(scene.stack[2]).velocity), 0.02f);
    }
    REQUIRE_LT(length(to_vec3(world.state(scene.stack[2]).position - top)), 0.002f);
    scene.require_sleep();
}

TEST_CASE(island_sleeps_together) {
    StackScene scene(2);
    World& world = scene.world;
    const BodyId lonely = test::add_body(world, scene.box, BodyType::dynamic, {5.0, 0.5, 0.0});
    // There is no contact between them, only a joint.
    SphericalDesc joint;
    joint.a = test::add_body(world, scene.box, BodyType::dynamic, {-5.0, 0.5, 0.0});
    joint.b = test::add_body(world, scene.box, BodyType::dynamic, {-7.0, 0.5, 0.0});
    joint.anchor_a = {-1.0f, 0.0f, 0.0f};
    joint.anchor_b = {1.0f, 0.0f, 0.0f};
    REQUIRE(world.is_joint_valid(world.create_joint(joint)));

    // As long as one is nudged its group does not sleep, the one in the other group does.
    for (u32 i = 0; i < 120; ++i) {
        if (i % 10 == 0) {
            world.set_velocity(scene.stack[1], {0.3f, 0.0f, 0.0f}, {});
            world.set_velocity(joint.a, {0.0f, 0.0f, 0.3f}, {});
        }
        scene.step(1);
        scene.require_awake(true);
        REQUIRE(world.is_awake(joint.a));
        REQUIRE(world.is_awake(joint.b));
    }
    REQUIRE(!world.is_awake(lonely));
    for (u32 i = 0; i < five_seconds && world.awake_count() != 0; ++i) {
        scene.step(1);
        REQUIRE_EQ(world.is_awake(scene.stack[0]), world.is_awake(scene.stack[1]));
        REQUIRE_EQ(world.is_awake(joint.a), world.is_awake(joint.b));
    }
    REQUIRE_EQ(world.awake_count(), 0u);
    scene.step(1);
    REQUIRE_EQ(world.stats().joints, 0u);
}

// --- What wakes ---

TEST_CASE(new_contact_wakes) {
    // A sleeping box must wake in the step in which it is hit: if it acted as static for one step the momentum of the
    // one that hit it would be lost.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(weightless_sleeping_world());
    const BodyId target = test::add_body(world, box, BodyType::dynamic, {});
    run_until_asleep(world, *jobs, five_seconds);
    REQUIRE(!world.is_awake(target));

    const BodyId ball = test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {-3.0, 0.0, 0.0}, test::no_rotation,
                                        {5.0f, 0.0f, 0.0f});
    constexpr f32 ball_mass = 523.598776f;
    constexpr f32 box_mass = 1000.0f;
    for (u32 i = 0; i < 40; ++i) {
        world.step(*jobs);
        const f32 momentum = ball_mass * world.state(ball).velocity.x + box_mass * world.state(target).velocity.x;
        REQUIRE_LT(std::abs(momentum - ball_mass * 5.0f), 0.001f * ball_mass * 5.0f);
        if (i == 15) {
            REQUIRE(!world.is_awake(target)); // it has not touched yet
        }
    }
    REQUIRE(world.is_awake(target));
    REQUIRE_GT(world.state(target).velocity.x, 1.0f);
}

TEST_CASE(velocity_wakes) {
    StackScene scene(3);
    scene.require_sleep();
    scene.world.set_velocity(scene.stack[2], {0.0f, 3.0f, 0.0f}, {});
    scene.step(1);
    scene.require_awake(true);
    REQUIRE_GT(scene.world.state(scene.stack[2]).velocity.y, 2.0f);
}

TEST_CASE(destroyed_support_wakes) {
    // Separate scopes: a thread can be a worker of only one job system at a time.
    {
        // When the box at the bottom of the pile is removed the ones above come down by one box.
        StackScene boxes(3);
        boxes.require_sleep();
        boxes.world.destroy_body(boxes.stack[0]);
        boxes.step(1);
        REQUIRE(boxes.world.is_awake(boxes.stack[1]));
        REQUIRE(boxes.world.is_awake(boxes.stack[2]));
        boxes.step(120);
        REQUIRE_LT(std::abs(boxes.world.state(boxes.stack[2]).position.y - 1.5), 0.02);
        boxes.stack.erase(boxes.stack.begin());
        boxes.require_sleep();
    }
    {
        // When the static ground is removed all of them fall.
        StackScene floor(3);
        floor.require_sleep();
        floor.world.destroy_body(floor.ground);
        floor.step(1);
        floor.require_awake(true);
        floor.step(30);
        REQUIRE_LT(floor.world.state(floor.stack[0]).position.y, -0.5);
    }
}

TEST_CASE(destroyed_neighbour_wakes) {
    StackScene scene(1);
    const BodyId neighbour = test::add_body(scene.world, scene.box, BodyType::dynamic, {1.0, 0.5, 0.0});
    const BodyId lonely = test::add_body(scene.world, scene.box, BodyType::dynamic, {5.0, 0.5, 0.0});
    scene.require_sleep();
    scene.world.destroy_body(neighbour);
    scene.step(1);
    scene.require_awake(true);
    REQUIRE(!scene.world.is_awake(lonely));
    // One that sleeps alone can be removed itself too.
    scene.world.destroy_body(lonely);
    scene.require_sleep();
    REQUIRE_EQ(scene.world.stats().sleeping_bodies, 1u);
}

TEST_CASE(destroyed_joint_wakes) {
    const Hull box = make_box({0.1f, 0.1f, 0.1f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    // The pendulum's joint or its hook is removed.
    for (const bool destroys_hook : {false, true}) {
        World world;
        world.init(sleeping_world());
        SphericalDesc desc;
        desc.a = test::add_body(world, box, BodyType::fixed, {0.0, 5.0, 0.0});
        desc.b = test::add_round(world, 0.2f, 0.0f, BodyType::dynamic, {0.0, 4.0, 0.0});
        desc.anchor_b = {0.0f, 1.0f, 0.0f};
        const JointId joint = world.create_joint(desc);
        REQUIRE(world.is_joint_valid(joint));
        run_until_asleep(world, *jobs, five_seconds);
        REQUIRE(!world.is_awake(desc.b));
        if (destroys_hook) {
            world.destroy_body(desc.a);
        } else {
            world.destroy_joint(joint);
        }
        for (u32 i = 0; i < 30; ++i) {
            world.step(*jobs);
            REQUIRE(world.is_awake(desc.b));
        }
        REQUIRE_LT(world.state(desc.b).position.y, 3.5);
    }
}

TEST_CASE(moving_kinematic_body_wakes) {
    const Hull plate = make_box({2.0f, 0.25f, 2.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(sleeping_world());
    const BodyId platform = test::add_body(world, plate, BodyType::kinematic, {0.0, -0.25, 0.0});
    const BodyId rider = test::add_body(world, box, BodyType::dynamic, {0.0, 0.5, 0.0});
    // A body that hangs from the platform with a joint and does not touch it.
    SphericalDesc desc;
    desc.a = platform;
    desc.b = test::add_round(world, 0.2f, 0.0f, BodyType::dynamic, {0.0, -2.0, 0.0});
    desc.anchor_b = {0.0f, 1.75f, 0.0f};
    REQUIRE(world.is_joint_valid(world.create_joint(desc)));
    // A kinematic body that stands still is like the ground, both sleep.
    for (u32 i = 0; i < five_seconds && world.awake_count() != 1; ++i) {
        world.step(*jobs);
    }
    REQUIRE(!world.is_awake(rider));
    REQUIRE(!world.is_awake(desc.b));
    REQUIRE(world.is_awake(platform));

    // Slow enough to count as still, but the one on it goes with it.
    world.set_velocity(platform, {0.03f, 0.0f, 0.0f}, {});
    const f64 start = world.state(rider).position.x;
    for (u32 i = 0; i < 120; ++i) {
        world.step(*jobs);
        REQUIRE(world.is_awake(rider));
        REQUIRE(world.is_awake(desc.b));
        // The joint wakes together with the body too, otherwise the body would fall.
        const BodyState hung = world.state(desc.b);
        const Vec3 gap = to_vec3(hung.position - world.state(platform).position) + rotate(hung.rotation, desc.anchor_b);
        REQUIRE_LE(length(gap), 0.005f);
    }
    REQUIRE_LT(std::abs(world.state(rider).position.x - start - 0.06), 0.01);
}

TEST_CASE(late_fixed_body_wakes) {
    StackScene scene(1);
    scene.require_sleep();
    // A wall that goes 20 cm into the box pushes it sideways.
    test::add_body(scene.world, scene.box, BodyType::fixed, {0.8, 0.5, 0.0});
    scene.step(2);
    scene.require_awake(true);
    scene.step(60);
    REQUIRE_LT(scene.world.state(scene.stack[0]).position.x, -0.1);
}

TEST_CASE(late_fixed_body_wakes_only_what_it_touches) {
    // The box of the wide tilted slab overlaps all three spheres, only one of them is closer than 20 mm.
    const Hull plate = make_box({10.0f, 0.1f, 10.0f});
    const Quat tilt = test::rotation_about({0.0f, 0.0f, 1.0f}, 0.785398163f);
    const Vec3 normal = rotate(tilt, {0.0f, 1.0f, 0.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(weightless_sleeping_world());
    const auto add_ball = [&](const Vec3& position) {
        return test::add_round(world, 0.25f, 0.0f, BodyType::dynamic, DVec3{} + position);
    };
    const BodyId touched = add_ball(normal * 0.36f);
    const BodyId beside = add_ball(normal * 0.38f + Vec3{0.0f, 0.0f, 2.0f});
    const BodyId away = add_ball({4.0f, -4.0f, 0.0f});
    run_until_asleep(world, *jobs, five_seconds);
    REQUIRE_EQ(world.awake_count(), 0u);

    test::add_body(world, plate, BodyType::fixed, {}, tilt);
    for (u32 i = 0; i < 10; ++i) {
        world.step(*jobs);
        REQUIRE(world.is_awake(touched));
        REQUIRE(!world.is_awake(beside));
        REQUIRE(!world.is_awake(away));
    }
    // While it slept no pair was set up with the slab. When it wakes and goes there it must not pass through.
    world.set_velocity(beside, normal * -0.5f, {});
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
        REQUIRE_GE(dot(normal, to_vec3(world.state(beside).position)), 0.345f);
    }
}

// --- Limits ---

TEST_CASE(late_fixed_body_waits_for_room) {
    WorldDesc desc = sleeping_world();
    desc.max_awake = 2;
    StackScene scene(1, desc);
    World& world = scene.world;
    scene.require_sleep();
    const BodyId first = test::add_body(world, scene.box, BodyType::kinematic, {10.0, 5.0, 0.0});
    test::add_body(world, scene.box, BodyType::kinematic, {15.0, 5.0, 0.0});
    test::add_body(world, scene.box, BodyType::fixed, {0.8, 0.5, 0.0});
    scene.step(1);
    for (u32 i = 0; i < 10; ++i) {
        scene.step(1);
        scene.require_awake(false);
        // While it waits, the surroundings of the wall are not searched again.
        REQUIRE_EQ(WorldTesting::searched_shapes(world), 0u);
    }
    world.destroy_body(first);
    scene.step(1);
    scene.require_awake(true);
    scene.step(60);
    REQUIRE_LT(world.state(scene.stack[0]).position.x, -0.1);
}

TEST_CASE(joint_to_a_waiting_body_stays_whole) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    WorldDesc desc = weightless_sleeping_world();
    desc.max_awake = 2;
    World world;
    world.init(desc);
    SphericalDesc joint;
    joint.a = test::add_round(world, 0.2f, 0.0f, BodyType::dynamic, {0.0, 0.0, 0.0});
    run_until_asleep(world, *jobs, five_seconds);
    REQUIRE(!world.is_awake(joint.a));
    joint.b = test::add_round(world, 0.2f, 0.0f, BodyType::dynamic, {1.0, 0.0, 0.0});
    const BodyId other = test::add_body(world, box, BodyType::kinematic, {10.0, 0.0, 0.0});
    joint.anchor_a = {0.5f, 0.0f, 0.0f};
    joint.anchor_b = {-0.5f, 0.0f, 0.0f};
    REQUIRE(world.is_joint_valid(world.create_joint(joint)));
    // There is no space for a. b is still but waits for it, if it fell asleep alone they would stay in separate groups.
    for (u32 i = 0; i < 100; ++i) {
        world.step(*jobs);
        REQUIRE(!world.is_awake(joint.a));
        REQUIRE(world.is_awake(joint.b));
    }
    world.destroy_body(other);
    world.step(*jobs);
    REQUIRE(world.is_awake(joint.a));
    run_until_asleep(world, *jobs, five_seconds);
    REQUIRE_EQ(world.awake_count(), 0u);

    world.set_velocity(joint.a, {-5.0f, 0.0f, 0.0f}, {});
    for (u32 i = 0; i < 5; ++i) {
        world.step(*jobs);
    }
    REQUIRE(world.is_awake(joint.b));
    REQUIRE_LT(world.state(joint.b).velocity.x, -1.0f);
}

TEST_CASE(waiting_island_is_not_walked) {
    // Walking the ring of a chain of 4,000 waiting for space takes at least 8 us (computed), looking at its size costs
    // nothing. In slow builds 2,400: in unoptimized code 4.8 us with at least 2 ns per member, the limit is still 3 us.
    // The chain is debris above 2,000, so it sleeps in 8 steps instead of 32, and a single substep does not affect the
    // measured phase either.
    constexpr u32 count = test::slow_divisor == 1 ? 4000 : 2400;
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    WorldDesc desc = weightless_sleeping_world();
    desc.max_bodies = count + 8;
    desc.max_awake = count;
    desc.max_shapes = count + 8;
    desc.max_joints = count;
    desc.substeps = 1;
    World world;
    world.init(desc);
    ShapeDesc shape;
    shape.type = ShapeType::sphere;
    shape.radius = 0.2f;
    BodyDesc link;
    link.shapes = &shape;
    link.shape_count = 1;
    link.debris = true;
    std::vector<BodyId> chain;
    for (u32 i = 0; i < count; ++i) {
        link.position = {1.0 * i, 0.0, 0.0};
        chain.push_back(world.create_body(link));
        if (i != 0) {
            SphericalDesc joint;
            joint.a = chain[i - 1];
            joint.b = chain[i];
            joint.anchor_a = {0.5f, 0.0f, 0.0f};
            joint.anchor_b = {-0.5f, 0.0f, 0.0f};
            REQUIRE(world.is_joint_valid(world.create_joint(joint)));
        }
    }
    run_until_asleep(world, *jobs, five_seconds);
    REQUIRE_EQ(world.awake_count(), 0u);
    test::progress();

    // One place is missing. The waking is done in this phase; the shortest time is not affected by work that gets in
    // between.
    test::add_body(world, box, BodyType::kinematic, {0.0, 10.0, 0.0});
    const auto shortest = [&] {
        u64 least = ~u64{0};
        for (u32 i = 0; i < 200; ++i) {
            world.step(*jobs);
            const u64 now = world.stats().colors_ns;
            least = now < least ? now : least;
        }
        return least;
    };
    const u64 idle = shortest();
    world.wake(chain[0]);
    world.wake(chain[1]);
    const u64 waiting = shortest();
    REQUIRE_EQ(world.awake_count(), 1u);
    REQUIRE_LT(waiting, idle + 3'000);

    // When the member whose request is held is removed, the rest fit exactly.
    world.destroy_body(chain[0]);
    world.step(*jobs);
    REQUIRE_EQ(world.awake_count(), count);
}

TEST_CASE(wake_when_full) {
    WorldDesc desc = sleeping_world();
    desc.max_awake = 4;
    StackScene scene(2, desc);
    World& world = scene.world;
    scene.require_sleep();
    const BodyId late = test::add_body(world, scene.box, BodyType::dynamic, {0.0, 2.505, 0.0});
    const BodyId first = test::add_body(world, scene.box, BodyType::kinematic, {10.0, 5.0, 0.0});
    const BodyId second = test::add_body(world, scene.box, BodyType::kinematic, {15.0, 5.0, 0.0});
    const DVec3 top = world.state(scene.stack[1]).position;
    world.wake(scene.stack[0]);
    // There is only one place, a group of two boxes does not fit and is like the ground for the one put on it.
    for (u32 i = 0; i < 20; ++i) {
        scene.step(1);
        scene.require_awake(false);
        REQUIRE_EQ(world.state(scene.stack[1]).position.y, top.y);
        REQUIRE_GT(world.state(late).position.y, 2.45);
    }
    world.destroy_body(first);
    scene.step(1);
    scene.require_awake(true);
    REQUIRE_EQ(world.awake_count(), 4u);
    REQUIRE(world.is_awake(second));
    scene.step(20);
    REQUIRE_GT(world.state(late).position.y, 2.45);
}

TEST_CASE(debris_rule) {
    // A body moving at 0.2 m/s in empty space counts as still only in a crowd, and only if it is debris. The crowd is
    // kinematic bodies standing still.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    for (const u32 crowd : {1998u, 1999u}) {
        WorldDesc desc = weightless_sleeping_world();
        desc.max_bodies = 2100;
        desc.max_awake = 2100;
        desc.max_shapes = 2100;
        World world;
        world.init(desc);
        for (u32 i = 0; i < crowd; ++i) {
            test::add_body(world, box, BodyType::kinematic, {(i % 50) * 3.0, 0.0, (i / 50) * 3.0});
        }
        ShapeDesc shape;
        shape.hull = &box;
        BodyDesc body;
        body.shapes = &shape;
        body.shape_count = 1;
        body.velocity = {0.2f, 0.0f, 0.0f};
        body.position = {0.0, 0.0, -20.0};
        const BodyId plain = world.create_body(body);
        body.position = {0.0, 0.0, -40.0};
        body.debris = true;
        const BodyId debris = world.create_body(body);
        for (u32 i = 0; i < 16; ++i) {
            world.step(*jobs);
        }
        REQUIRE(world.is_awake(plain));
        REQUIRE_EQ(world.is_awake(debris), crowd + 2 <= 2000);
        test::progress();
    }
}

// --- Sameness and memory ---

namespace {

struct SleepRun {
    u64 hash;
    u32 most_asleep;
    u32 fewest_asleep_later;
};

// Two pyramids and a ragdoll. The pyramids sleep, then a sphere hits one and a box is removed from under the other.
SleepRun run_sleepers(u32 worker_count) {
    test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
    constexpr u32 boxes = 12;
    World world;
    world.init(sleeping_world());
    samples::physics::build_pyramids(world, 2, 3);
    BodyId doll[samples::physics::ragdoll_parts];
    samples::physics::spawn_ragdoll(world, {20.0, 1.2, 0.0}, test::rotation_about({1.0f, 0.0f, 0.0f}, -1.5f), {}, doll);
    SleepRun run{0xCBF29CE484222325, 0, boxes};
    const auto step = [&] {
        world.step(*jobs);
        run.hash = (run.hash ^ world.state_hash()) * 0x100000001B3 + world.awake_count();
    };
    for (u32 i = 0; i < 100; ++i) {
        step();
        const u32 asleep = world.stats().sleeping_bodies;
        run.most_asleep = asleep > run.most_asleep ? asleep : run.most_asleep;
    }
    test::add_round(world, 0.4f, 0.0f, BodyType::dynamic, {-2.5, 1.0, 3.0}, test::no_rotation, {0.0f, 0.0f, -20.0f});
    world.destroy_body({7, 1});
    for (u32 i = 0; i < 50; ++i) {
        step();
        u32 asleep = 0;
        for (u32 body = 1; body <= boxes; ++body) {
            asleep += body != 7 && !world.is_awake({body, 1}) ? 1u : 0u;
        }
        run.fewest_asleep_later = asleep < run.fewest_asleep_later ? asleep : run.fewest_asleep_later;
    }
    test::progress();
    return run;
}

} // namespace

TEST_CASE(sleepers_same_hash_any_workers) {
    const std::vector<u32> worker_counts =
        test::slow_divisor == 1 ? std::vector<u32>{2, 7, 32} : std::vector<u32>{7};
    const SleepRun expected = run_sleepers(1);
    REQUIRE_GE(expected.most_asleep, 12u);
    REQUIRE_EQ(expected.fewest_asleep_later, 0u);
    for (const u32 worker_count : worker_counts) {
        REQUIRE_EQ(run_sleepers(worker_count).hash, expected.hash);
    }
}

TEST_CASE(sleep_and_wake_allocate_nothing) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    constexpr u32 pyramids = 4;
    World world;
    world.init(sleeping_world());
    samples::physics::build_pyramids(world, pyramids, 4);
    run_until_asleep(world, *jobs, five_seconds);
    REQUIRE_EQ(world.awake_count(), 0u);
    const u64 commits = platform::vm_commit_call_count();
    test::require_no_heap([&] {
        for (u32 pyramid = 0; pyramid < pyramids; ++pyramid) {
            world.wake({1 + pyramid * 10, 1});
        }
        world.step(*jobs);
        const bool all_woke = world.awake_count() == pyramids * 10;
        run_until_asleep(world, *jobs, five_seconds);
        return all_woke && world.awake_count() == 0;
    });
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
}
