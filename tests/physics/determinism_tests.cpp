#include "memory/no_heap.h"
#include "physics/drum.h"
#include "physics/scenes.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/platform.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/testing.h"
#include "wimble/physics/world.h"

#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

// In slow builds one ninth of S1.
constexpr u32 pyramid_count = test::slow_divisor == 1 ? 36 : 4;

u64 run_pyramids(JobSystem& jobs, u32 steps, bool reference) {
    World world;
    world.init(samples::physics::pyramid_world());
    if (reference) {
        WorldTesting::use_reference_solver(world);
    }
    samples::physics::build_pyramids(world, pyramid_count, 10);
    for (u32 i = 0; i < steps; ++i) {
        world.step(jobs);
        if (i % 10 == 0) {
            test::progress();
        }
    }
    REQUIRE_EQ(world.stats().awake_bodies, pyramid_count * 55);
    REQUIRE_GT(world.stats().manifolds, pyramid_count * 55);
    REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
    return world.state_hash();
}

} // namespace

TEST_CASE(wide_matches_ref) {
    constexpr u32 steps = 120 / test::slow_divisor;
    test::JobScope jobs(JobSystemDesc{.worker_count = 8});
    REQUIRE_EQ(run_pyramids(*jobs, steps, true), run_pyramids(*jobs, steps, false));
}

TEST_CASE(same_hash_any_workers) {
    // In a slow build this is the only test of solving large colors in parallel. So the number of boxes stays, the
    // steps and the variety of workers go down.
    constexpr u32 steps = test::slow_divisor == 1 ? 600 : 20;
    const std::vector<u32> worker_counts =
        test::slow_divisor == 1 ? std::vector<u32>{1, 2, 7, 32} : std::vector<u32>{1, 7};
    u64 expected = 0;
    for (const u32 worker_count : worker_counts) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        const u64 hash = run_pyramids(*jobs, steps, false);
        if (worker_count == 1) {
            expected = hash;
        }
        REQUIRE_EQ(hash, expected);
    }
}

// Every group in turn, then a number without a group. Two worlds also step at the same time, each in its own group.
TEST_CASE(same_hash_any_core_group) {
    constexpr u32 steps = 60 / test::slow_divisor;
    test::JobScope jobs{JobSystemDesc{}};
    const auto build = [](World& world, u32 group) {
        WorldDesc desc = samples::physics::pyramid_world();
        desc.core_group = group;
        world.init(desc);
        samples::physics::build_pyramids(world, 4, 10);
    };
    u64 expected = 0;
    for (u32 group = 0; group <= jobs->group_count(); ++group) {
        World world;
        build(world, group);
        for (u32 i = 0; i < steps; ++i) {
            world.step(*jobs);
        }
        expected = group == 0 ? world.state_hash() : expected;
        REQUIRE_EQ(world.state_hash(), expected);
        test::progress();
    }
    World worlds[2];
    build(worlds[0], 0);
    build(worlds[1], jobs->group_count() - 1);
    for (u32 i = 0; i < steps; ++i) {
        jobs->parallel_for(2, 1, [&](usize begin, usize, u32) { worlds[begin].step(*jobs); });
        test::progress();
    }
    REQUIRE_EQ(worlds[0].state_hash(), expected);
    REQUIRE_EQ(worlds[1].state_hash(), expected);
}

TEST_CASE(toppled_pyramids_same_hash_any_workers) {
    // In a slow build too the bottom rows travel far enough to get under the other pyramid.
    constexpr u32 steps = test::slow_divisor == 1 ? 120 : 24;
    constexpr u32 base = test::slow_divisor == 1 ? 10 : 5;
    u64 expected = 0;
    for (const u32 worker_count : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        World world;
        world.init(samples::physics::pyramid_world());
        samples::physics::build_pyramids(world, pyramid_count, base);
        u32 ended = 0;
        for (u32 i = 0; i < steps; ++i) {
            if (i == steps / 4) {
                samples::physics::topple_pyramids(world, pyramid_count, base);
            }
            world.step(*jobs);
            ended += world.stats().ended_pairs;
            REQUIRE_EQ(world.stats().dropped_pairs, 0u);
            REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
            if (i % 10 == 0) {
                test::progress();
            }
        }
        REQUIRE_GT(ended, pyramid_count * base);
        const u64 hash = world.state_hash();
        if (worker_count == 1) {
            expected = hash;
        }
        REQUIRE_EQ(hash, expected);
    }
}

TEST_CASE(spread_contacts_same_hash_any_workers) {
    constexpr u32 steps = test::slow_divisor == 1 ? 120 : 20;
    constexpr u32 stones = test::slow_divisor == 1 ? 1000 : 200;
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib}));
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(arena);
    const auto run = [&](u32 worker_count, bool spread) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        WorldDesc desc = samples::physics::drum_world();
        desc.spread_fast_contacts = spread;
        World world;
        world.init(desc);
        samples::physics::build_drum(world, geometry, stones);
        for (u32 i = 0; i < steps; ++i) {
            world.step(*jobs);
            if (i % 10 == 0) {
                test::progress();
            }
        }
        REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
        return world.state_hash();
    };
    const u64 expected = run(1, true);
    REQUIRE_EQ(run(7, true), expected);
    REQUIRE_EQ(run(32, true), expected);
    REQUIRE(run(7, false) != expected);
}

TEST_CASE(pyramid_step_allocates_nothing) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(samples::physics::pyramid_world());
    samples::physics::build_pyramids(world, 4, 10);
    for (u32 i = 0; i < 10; ++i) {
        world.step(*jobs);
    }
    const u64 commits = platform::vm_commit_call_count();
    test::require_no_heap([&] {
        for (u32 i = 0; i < 300 / test::slow_divisor; ++i) {
            world.step(*jobs);
        }
        return world.stats().manifolds != 0;
    });
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
}
