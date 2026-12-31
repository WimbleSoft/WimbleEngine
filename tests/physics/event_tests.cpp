#include "memory/no_heap.h"
#include "physics/physics_support.h"
#include "physics/scenes.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/platform.h"
#include "wimble/physics/events.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <cstring>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

BodyId add_ball(World& world, f32 radius, f32 density, const DVec3& position, const Vec3& velocity, u64 user) {
    ShapeDesc shape;
    shape.type = ShapeType::sphere;
    shape.radius = radius;
    shape.density = density;
    shape.material = 3;
    BodyDesc body;
    body.position = position;
    body.velocity = velocity;
    body.shapes = &shape;
    body.shape_count = 1;
    body.user = user;
    return world.create_body(body);
}

u64 mix_bytes(u64 hash, const void* data, usize bytes) {
    const u8* const source = static_cast<const u8*>(data);
    for (usize i = 0; i < bytes; ++i) {
        hash = (hash ^ source[i]) * 0x100000001B3;
    }
    return hash;
}

} // namespace

TEST_CASE(directions_survive_packing) {
    std::mt19937 random(7);
    for (u32 i = 0; i < 2000; ++i) {
        const Vec3 raw = test::random_vec3(random);
        if (length(raw) < 0.1f) {
            continue;
        }
        const Vec3 direction = raw * (1.0f / length(raw));
        REQUIRE_LT(length(unpack_direction(pack_direction(direction)) - direction), 1e-4f);
    }
    REQUIRE_LT(length(unpack_direction(pack_direction({0.0f, 0.0f, -1.0f})) - Vec3{0.0f, 0.0f, -1.0f}), 1e-4f);
}

TEST_CASE(impact_values) {
    const Hull ground = make_box({2.0f, 0.5f, 2.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    WorldDesc desc = test::small_world();
    desc.gravity = 0.0f; // the weight of the step itself would add 3% to the impulse
    world.init(desc);
    test::add_body(world, ground, BodyType::fixed, {100.0, -0.5, 0.0});
    constexpr f32 radius = 0.1f;
    constexpr f32 density = 10.0f / (4.0f / 3.0f * 3.14159265f * radius * radius * radius);
    add_ball(world, radius, density, {100.3, 0.5, -0.2}, {0.0f, -5.0f, 0.0f}, 77);
    u32 found = 0;
    for (u32 i = 0; i < 30; ++i) {
        world.step(*jobs);
        const StepEvents& events = world.events();
        for (u32 k = 0; k < events.impact_count; ++k) {
            const ImpactEvent& impact = events.impacts[k];
            ++found;
            REQUIRE_LE(std::abs(impact.impulse - 50.0f), 1.0f);
            REQUIRE_LE(std::abs(impact.approach_speed - 5.0f), 0.1f);
            REQUIRE_LT(impact.slide_speed, 0.01f);
            const DVec3 position = events.origin + impact.position;
            REQUIRE_LE(length(to_vec3(position - DVec3{100.3, 0.0, -0.2})), 0.01f);
            REQUIRE_GT(std::abs(unpack_direction(impact.normal).y), 0.999f);
            REQUIRE_EQ(impact.user_a + impact.user_b, u64{77});
            REQUIRE_EQ(impact.material_a + impact.material_b, 3);
            REQUIRE_EQ(events.dropped_impacts, 0u);
        }
    }
    REQUIRE_EQ(found, 1u);
}

TEST_CASE(sliding_box_reports_friction) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    test::add_body(world, box, BodyType::dynamic, {0.0, 0.5, 0.0}, test::no_rotation, {3.0f, 0.0f, 0.0f});
    f32 duration = 0.0f;
    for (u32 i = 0; i < 15; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.events().friction_count, 1u);
        const FrictionEvent& friction = world.events().frictions[0];
        REQUIRE_LT(std::abs(friction.duration - duration - step_dt), 1e-5f);
        duration = friction.duration;
    }
    const FrictionEvent& friction = world.events().frictions[0];
    REQUIRE_LE(std::abs(friction.normal_force - 9810.0f), 981.0f);
    REQUIRE_LE(std::abs(friction.friction_force - 0.6f * 9810.0f), 589.0f);
    REQUIRE_GT(friction.slide_speed, 1.0f);
    REQUIRE_LT(friction.slide_speed, 3.0f);
    REQUIRE_GT(std::abs(unpack_direction(friction.direction).x), 0.99f);
    // A body at rest makes no events.
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
    }
    REQUIRE_EQ(world.events().friction_count, 0u);
    REQUIRE_EQ(world.events().impact_count, 0u);
}

// A box that goes along with a turning table neither slides nor rolls.
TEST_CASE(turning_together_is_not_rolling) {
    const Hull plate = make_box({3.0f, 0.25f, 3.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, plate, BodyType::kinematic, {0.0, -0.25, 0.0}, test::no_rotation, {}, {0.0f, 1.0f, 0.0f});
    const BodyId rider = test::add_body(world, box, BodyType::dynamic, {2.0, 0.5, 0.0}, test::no_rotation,
                                        {0.0f, 0.0f, -2.0f}, {0.0f, 1.0f, 0.0f});
    for (u32 i = 0; i < 30; ++i) {
        world.step(*jobs);
        if (i >= 5) {
            REQUIRE_EQ(world.events().friction_count, 0u);
        }
    }
    REQUIRE_GT(length(world.state(rider).velocity), 1.8f);
}

// The moving slab's arm to the contact place is longer than the ball's, the advance must still be that of the ball.
TEST_CASE(rolling_ball_reports_its_own_speed) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull slab = make_box({2.0f, 1.0f, 2.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (const BodyType type : {BodyType::fixed, BodyType::dynamic}) {
        World world;
        world.init(test::small_world());
        test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
        test::add_body(world, slab, type, {0.0, 1.0, 0.0});
        test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {-0.5, 2.5, 0.0}, test::no_rotation, {2.0f, 0.0f, 0.0f},
                        {0.0f, 0.0f, -4.0f});
        for (u32 i = 0; i < 20; ++i) {
            world.step(*jobs);
        }
        REQUIRE_EQ(world.events().friction_count, 1u);
        const FrictionEvent& friction = world.events().frictions[0];
        REQUIRE_LT(friction.slide_speed, 0.1f);
        REQUIRE_LT(std::abs(friction.rolling_speed - 2.0f), 0.1f);
    }
}

// A new body that takes the body, shape and pair numbers of a dead one does not take its duration.
TEST_CASE(new_body_starts_its_own_friction) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    const auto add_sliding = [&] {
        return test::add_body(world, box, BodyType::dynamic, {0.0, 0.5, 0.0}, test::no_rotation, {3.0f, 0.0f, 0.0f});
    };
    const BodyId first = add_sliding();
    for (u32 i = 0; i < 10; ++i) {
        world.step(*jobs);
    }
    REQUIRE_EQ(world.events().friction_count, 1u);
    REQUIRE_GT(world.events().frictions[0].duration, 9.0f * step_dt);
    const u64 contact = world.events().frictions[0].contact;
    world.destroy_body(first);
    REQUIRE_EQ(add_sliding().index, first.index);
    world.step(*jobs);
    REQUIRE_EQ(world.events().friction_count, 1u);
    REQUIRE_EQ(world.events().frictions[0].contact, contact);
    REQUIRE_LT(std::abs(world.events().frictions[0].duration - step_dt), 1e-5f);
}

// In a step that starts while everyone sleeps the events are relative to an origin near the bodies too.
TEST_CASE(event_origin_is_near_when_all_sleep) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    WorldDesc desc = test::small_world();
    desc.allow_sleep = true;
    world.init(desc);
    test::add_body(world, ground, BodyType::fixed, {1e6, -0.5, 0.0});
    const BodyId sleeper = test::add_body(world, box, BodyType::dynamic, {1e6 + 0.3, 0.5, 0.0});
    samples::physics::run_until_asleep(world, *jobs, 200);
    REQUIRE_EQ(world.awake_count(), 0u);
    const DVec3 place = world.state(sleeper).position;
    world.requests(0, 0).impulse_at(sleeper, {3000.0f, 0.0f, 0.0f}, place);
    world.step(*jobs);
    REQUIRE_EQ(world.events().friction_count, 1u);
    REQUIRE_LT(length(to_vec3(world.events().origin - place)), 1.0f);
    REQUIRE_LT(length(world.events().frictions[0].position), 1.0f);
}

TEST_CASE(event_overflow_keeps_strongest) {
    constexpr u32 balls = max_impact_events + 76;
    const Hull ground = make_box({30.0f, 0.5f, 30.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    WorldDesc desc = test::small_world();
    desc.max_bodies = balls + 1;
    desc.max_awake = balls + 1;
    desc.gravity = 0.0f;
    world.init(desc);
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    // All of them hit in the same step, the ones with larger numbers are faster.
    for (u32 i = 0; i < balls; ++i) {
        add_ball(world, 0.1f, 1000.0f, {(i % 35) * 0.5 - 8.5, 0.105, (i / 35) * 0.5 - 8.5},
                 {0.0f, -1.0f - 0.001f * static_cast<f32>(i), 0.0f}, i + 1);
    }
    world.step(*jobs);
    const StepEvents& events = world.events();
    REQUIRE_EQ(events.impact_count, max_impact_events);
    REQUIRE_EQ(events.dropped_impacts, 76u);
    for (u32 i = 0; i < events.impact_count; ++i) {
        REQUIRE_GT(events.impacts[i].user_a + events.impacts[i].user_b, u64{76});
    }
}

TEST_CASE(events_same_any_workers) {
    constexpr u32 steps = test::slow_divisor == 1 ? 120 : 30;
    constexpr u32 worker_counts[] = {1, 2, 7, 32};
    u64 expected = 0;
    for (const u32 worker_count : worker_counts) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        World world;
        world.init(samples::physics::pyramid_world());
        samples::physics::build_pyramids(world, 4, 10);
        samples::physics::topple_pyramids(world, 4, 10);
        u64 hash = 0xCBF29CE484222325;
        u32 impacts = 0;
        u32 frictions = 0;
        for (u32 i = 0; i < steps; ++i) {
            world.step(*jobs);
            const StepEvents& events = world.events();
            hash = mix_bytes(hash, &events.origin, sizeof(events.origin));
            hash = mix_bytes(hash, events.impacts, events.impact_count * sizeof(ImpactEvent));
            hash = mix_bytes(hash, events.frictions, events.friction_count * sizeof(FrictionEvent));
            impacts += events.impact_count;
            frictions += events.friction_count;
        }
        REQUIRE_GT(impacts, 0u);
        REQUIRE_GT(frictions, 0u);
        expected = worker_count == 1 ? hash : expected;
        REQUIRE_EQ(hash, expected);
        test::progress();
    }
}

TEST_CASE(events_allocate_nothing) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(samples::physics::pyramid_world());
    samples::physics::build_pyramids(world, 4, 10);
    world.step(*jobs);
    samples::physics::topple_pyramids(world, 4, 10);
    const u64 commits = platform::vm_commit_call_count();
    test::require_no_heap([&] {
        u32 found = 0;
        for (u32 i = 0; i < 300 / test::slow_divisor; ++i) {
            world.requests(0, i).wake({1 + i, 1});
            world.step(*jobs);
            found += world.events().impact_count;
        }
        return found != 0;
    });
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
}
