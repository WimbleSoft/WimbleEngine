#include "physics/physics_support.h"
#include "physics/scenes.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/physics/requests.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <thread>

using namespace wimble;
using namespace wimble::physics;

namespace {

WorldDesc weightless_world() {
    WorldDesc desc = test::small_world();
    desc.gravity = 0.0f;
    return desc;
}

} // namespace

TEST_CASE(requests_change_bodies) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f}); // 1,000 kg, its inertia is 166.7 kg m2
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(weightless_world());
    const BodyId pushed = test::add_body(world, box, BodyType::dynamic, {0.0, 0.0, 0.0});
    const BodyId struck = test::add_body(world, box, BodyType::dynamic, {5.0, 0.0, 0.0});
    const BodyId placed = test::add_body(world, box, BodyType::dynamic, {10.0, 0.0, 0.0});
    const BodyId dead = test::add_body(world, box, BodyType::dynamic, {15.0, 0.0, 0.0});
    {
        RequestWriter writer = world.requests(0, 0);
        writer.force(pushed, {60000.0f, 0.0f, 0.0f});
        writer.impulse_at(struck, {0.0f, 0.0f, 1000.0f}, {5.5, 0.0, 0.0});
        writer.move(placed, {10.0, 20.0, 0.0}, test::no_rotation);
        writer.set_velocity(dead, {1.0f, 0.0f, 0.0f}, {});
    }
    world.destroy_body(dead);
    world.step(*jobs);
    REQUIRE_LT(std::abs(world.state(pushed).velocity.x - 1.0f), 1e-4f);
    REQUIRE_LT(std::abs(world.state(struck).velocity.z - 1.0f), 1e-4f);
    REQUIRE_LT(std::abs(world.state(struck).angular_velocity.y + 3.0f), 0.01f);
    REQUIRE_LT(std::abs(world.state(placed).position.y - 20.0), 1e-6);
    REQUIRE_LT(std::abs(world.previous_state(placed).position.y - 20.0), 1e-6);
    // A force lasts one step.
    world.step(*jobs);
    REQUIRE_LT(std::abs(world.state(pushed).velocity.x - 1.0f), 1e-4f);
}

// A 40 cm cube at rest suddenly gets 30 m/s toward its twin 30 cm away. If their pair is not found in that step it goes
// 20 cm into it.
TEST_CASE(sudden_speed_meets_the_neighbour_in_the_same_step) {
    enum class Push { velocity, velocity_request, impulse, force, move };
    const Hull box = make_box({0.2f, 0.2f, 0.2f}); // 64 kg
    constexpr Vec3 fast{30.0f, 0.0f, 0.0f};
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    for (const bool asleep : {false, true}) {
        for (const Push push : {Push::velocity, Push::velocity_request, Push::impulse, Push::force, Push::move}) {
            World world;
            WorldDesc desc = weightless_world();
            desc.allow_sleep = asleep;
            world.init(desc);
            const DVec3 start{push == Push::move ? -5.0 : 0.0, 0.0, 0.0};
            const BodyId quick = test::add_body(world, box, BodyType::dynamic, start);
            const BodyId target = test::add_body(world, box, BodyType::dynamic, {0.7, 0.0, 0.0});
            if (asleep) {
                samples::physics::run_until_asleep(world, *jobs, 200);
                REQUIRE_EQ(world.awake_count(), 0u);
            } else {
                world.step(*jobs);
            }
            if (push == Push::velocity) {
                world.set_velocity(quick, fast, {});
            } else {
                RequestWriter writer = world.requests(0, 0);
                if (push == Push::velocity_request) {
                    writer.set_velocity(quick, fast, {});
                } else if (push == Push::impulse) {
                    writer.impulse_at(quick, fast * 64.0f, {});
                } else if (push == Push::force) {
                    writer.force(quick, fast * (64.0f * 60.0f));
                } else {
                    writer.move(quick, {}, test::no_rotation);
                    writer.set_velocity(quick, fast, {});
                }
            }
            world.step(*jobs);
            const f64 gap = world.state(target).position.x - world.state(quick).position.x - 0.4;
            REQUIRE_GT(gap, -0.005);
            REQUIRE_LT(gap, 0.1);
            REQUIRE_GT(world.state(target).velocity.x, 1.0f);
        }
    }
}

TEST_CASE(requests_to_sleepers_same_any_workers) {
    constexpr u32 bodies = 20;
    u64 expected = 0;
    for (const u32 worker_count : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        World world;
        WorldDesc desc = test::small_world();
        desc.allow_sleep = true;
        world.init(desc);
        samples::physics::build_pyramids(world, 2, 4);
        samples::physics::run_until_asleep(world, *jobs, 300);
        REQUIRE_EQ(world.awake_count(), 0u);
        for (u32 i = 0; i < bodies; i += 3) {
            const f32 push = static_cast<f32>(i % 5) - 2.0f;
            RequestWriter writer = world.requests(0, i);
            writer.set_velocity({1 + i, 1}, {push * 10.0f, 5.0f, 0.0f}, {});
            writer.force({1 + (i * 7) % bodies, 1}, {0.0f, 0.0f, push * 100000.0f});
        }
        u64 hash = 0;
        for (u32 i = 0; i < 30; ++i) {
            world.step(*jobs);
            hash = (hash ^ world.state_hash()) * 0x100000001B3;
        }
        expected = worker_count == 1 ? hash : expected;
        REQUIRE_EQ(hash, expected);
        test::progress();
    }
}

TEST_CASE(request_keys_decide_the_order) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless_world());
    const BodyId body = test::add_body(world, box, BodyType::dynamic, {0.0, 0.0, 0.0});
    world.requests(1, 0).set_velocity(body, {3.0f, 0.0f, 0.0f}, {});
    world.requests(0, 9).set_velocity(body, {2.0f, 0.0f, 0.0f}, {});
    world.requests(0, 1).set_velocity(body, {1.0f, 0.0f, 0.0f}, {});
    world.step(*jobs);
    REQUIRE_LT(std::abs(world.state(body).velocity.x - 3.0f), 1e-6f);
    // With the same key, what is written later is applied later.
    for (u32 i = 0; i < 5; ++i) {
        world.requests(0, 0).set_velocity(body, {static_cast<f32>(i), 0.0f, 0.0f}, {});
    }
    world.step(*jobs);
    REQUIRE_LT(std::abs(world.state(body).velocity.x - 4.0f), 1e-6f);
}

TEST_CASE(moving_the_ground_away_wakes_sleepers) {
    const Hull ground = make_box({2.0f, 0.5f, 2.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    WorldDesc desc = test::small_world();
    desc.allow_sleep = true;
    world.init(desc);
    const BodyId floor = test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    const BodyId sleeper = test::add_body(world, box, BodyType::dynamic, {0.0, 0.5, 0.0});
    REQUIRE_LT(samples::physics::run_until_asleep(world, *jobs, 200), 200u);
    world.requests(0, 0).move(floor, {50.0, -0.5, 0.0}, test::no_rotation);
    for (u32 i = 0; i < 30; ++i) {
        world.step(*jobs);
    }
    REQUIRE(world.is_awake(sleeper));
    REQUIRE_LT(world.state(sleeper).position.y, 0.0);
}

// A pair without points that was set up during sleep must wake too: the door is moved from 5 cm beside the box to 20 cm
// inside it.
TEST_CASE(moving_a_fixed_body_into_a_sleeper_wakes_it) {
    const Hull ground = make_box({5.0f, 0.5f, 5.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    WorldDesc desc = test::small_world();
    desc.allow_sleep = true;
    world.init(desc);
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    const BodyId door = test::add_body(world, box, BodyType::fixed, {1.05, 0.5, 0.0});
    const BodyId sleeper = test::add_body(world, box, BodyType::dynamic, {0.0, 0.5, 0.0});
    samples::physics::run_until_asleep(world, *jobs, 200);
    REQUIRE(!world.is_awake(sleeper));
    REQUIRE_EQ(world.contacts().count(), 2u);
    world.requests(0, 0).move(door, {0.8, 0.5, 0.0}, test::no_rotation);
    world.step(*jobs);
    REQUIRE(world.is_awake(sleeper));
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
    }
    REQUIRE_LT(world.state(sleeper).position.x, -0.1);
}

// A kinematic door that stands still comes from afar, it has no pair with the sleeper. Since its velocity is 0 its
// contact alone does not wake anyone.
TEST_CASE(moving_a_still_kinematic_body_into_a_sleeper_wakes_it) {
    const Hull ground = make_box({5.0f, 0.5f, 5.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    WorldDesc desc = test::small_world();
    desc.allow_sleep = true;
    world.init(desc);
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    const BodyId door = test::add_body(world, box, BodyType::kinematic, {20.0, 0.5, 0.0});
    const BodyId sleeper = test::add_body(world, box, BodyType::dynamic, {0.0, 0.5, 0.0});
    for (u32 i = 0; i < 200 && world.is_awake(sleeper); ++i) {
        world.step(*jobs);
    }
    REQUIRE(!world.is_awake(sleeper));
    world.requests(0, 0).move(door, {0.8, 0.5, 0.0}, test::no_rotation);
    world.step(*jobs);
    REQUIRE(world.is_awake(sleeper));
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
    }
    REQUIRE_LT(world.state(sleeper).position.x, -0.1);
}

// A force given while there is no space to wake does not arrive accumulated when there is.
TEST_CASE(force_is_lost_when_there_is_no_room_to_wake) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    WorldDesc desc = weightless_world();
    desc.allow_sleep = true;
    desc.max_awake = 1;
    world.init(desc);
    const BodyId sleeper = test::add_body(world, box, BodyType::dynamic, {0.0, 0.0, 0.0});
    samples::physics::run_until_asleep(world, *jobs, 200);
    REQUIRE(!world.is_awake(sleeper));
    const BodyId other = test::add_body(world, box, BodyType::kinematic, {10.0, 0.0, 0.0});
    for (u32 i = 0; i < 30; ++i) {
        world.requests(0, 0).force(sleeper, {60000.0f, 0.0f, 0.0f});
        world.step(*jobs);
    }
    REQUIRE(!world.is_awake(sleeper));
    world.destroy_body(other);
    world.step(*jobs);
    REQUIRE(world.is_awake(sleeper));
    REQUIRE_EQ(world.state(sleeper).velocity.x, 0.0f);
    world.requests(0, 0).force(sleeper, {60000.0f, 0.0f, 0.0f});
    world.step(*jobs);
    REQUIRE_LT(std::abs(world.state(sleeper).velocity.x - 1.0f), 1e-4f);
}

TEST_CASE(requests_same_any_workers) {
    constexpr u32 steps = test::slow_divisor == 1 ? 60 : 10;
    constexpr u32 bodies = 110;
    constexpr u32 worker_counts[] = {1, 2, 7, 32};
    u64 expected = 0;
    for (const u32 worker_count : worker_counts) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        World world;
        world.init(samples::physics::pyramid_world());
        samples::physics::build_pyramids(world, 2, 10);
        for (u32 step = 0; step < steps; ++step) {
            jobs->parallel_for(bodies, 4, [&](usize begin, usize end, u32) {
                for (usize i = begin; i < end; ++i) {
                    const u32 number = static_cast<u32>(i);
                    RequestWriter writer = world.requests(0, number);
                    const f32 push = static_cast<f32>((number * 7 + step) % 13) - 6.0f;
                    writer.force({1 + number, 1}, {push * 2000.0f, 0.0f, 0.0f});
                    // Two parts write to the same body too.
                    writer.impulse_at({1 + (number * 3) % bodies, 1}, {0.0f, 0.0f, push * 100.0f}, {0.1, 0.5, push});
                    if (number % 50 == step) {
                        writer.move({1 + number, 1}, {number * 2.0, 15.0, 8.0}, test::no_rotation);
                    }
                }
            });
            world.step(*jobs);
        }
        const u64 hash = world.state_hash();
        expected = worker_count == 1 ? hash : expected;
        REQUIRE_EQ(hash, expected);
        test::progress();
    }
}

TEST_CASE(requests_written_during_steps_are_kept) {
    constexpr u32 writes = 2000;
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(weightless_world());
    const BodyId body = test::add_body(world, box, BodyType::dynamic, {0.0, 0.0, 0.0});
    std::thread writer([&] {
        for (u32 i = 0; i < writes; ++i) {
            world.requests(0, 0).impulse_at(body, {1.0f, 0.0f, 0.0f}, {0.0, 0.0, 0.0});
        }
    });
    for (u32 i = 0; i < 50; ++i) {
        world.step(*jobs);
    }
    writer.join();
    world.step(*jobs);
    // None is lost and none is applied twice: 2,000 times 1 N s, 1,000 kg.
    REQUIRE_LT(std::abs(world.state(body).velocity.x - 2.0f), 0.01f);
}

CHILD_CASE(child_physics_too_many_requests) {
    World world;
    world.init(test::small_world());
    RequestWriter writer = world.requests(0, 0);
    for (u32 i = 0; i <= max_requests; ++i) {
        writer.wake({0, 1});
    }
}

TEST_CASE(request_overflow_checks) {
    test::require_child_stops("child_physics_too_many_requests", "physics requests are waiting");
}
