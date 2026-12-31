#include "memory/no_heap.h"
#include "physics/physics_support.h"
#include "physics/ragdoll.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/platform.h"
#include "wimble/physics/testing.h"
#include "wimble/physics/world.h"

using namespace wimble;
using namespace wimble::physics;
using namespace samples::physics;

namespace {

// The first contact is around step 27, piling up begins in a slow build too.
constexpr u32 crowd = test::slow_divisor == 1 ? 64 : 4;
constexpr u32 crowd_steps = test::slow_divisor == 1 ? 120 : 60;

u64 run_ragdolls(JobSystem& jobs, bool reference) {
    World world;
    world.init(ragdoll_world());
    if (reference) {
        WorldTesting::use_reference_solver(world);
    }
    build_ragdolls(world, crowd);
    for (u32 i = 0; i < crowd_steps; ++i) {
        world.step(jobs);
        REQUIRE_EQ(world.stats().dropped_pairs, 0u);
        REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
        if (i % 10 == 0) {
            test::progress();
        }
    }
    REQUIRE_EQ(world.stats().awake_bodies, crowd * ragdoll_parts);
    REQUIRE_EQ(world.stats().joints, crowd * ragdoll_joints);
    REQUIRE_GT(world.stats().manifolds, crowd);
    return world.state_hash();
}

} // namespace

TEST_CASE(ragdoll_drop) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    const Hull ground = make_box({20.0f, 0.5f, 20.0f});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    // One on its back, the other feet first and lying on its side.
    BodyId dolls[2][ragdoll_parts];
    spawn_ragdoll(world, {-3.0, 5.0, 0.0}, test::rotation_about({1.0f, 0.0f, 0.0f}, -1.5f), {}, dolls[0]);
    spawn_ragdoll(world, {3.0, 5.0, 0.0}, test::rotation_about({0.0f, 0.0f, 1.0f}, 0.4f), {}, dolls[1]);

    f32 widest = 0.0f;
    for (u32 i = 0; i < 420; ++i) {
        world.step(*jobs);
        for (const auto& doll : dolls) {
            const f32 now = widest_joint(world, doll);
            widest = now > widest ? now : widest;
        }
        if (i % 60 == 0) {
            test::progress();
        }
    }
    // At the moment of impact it opens by at most the impact speed x the substep; at rest an arm left under the body
    // carries load.
    REQUIRE_LE(widest, 0.042f);
    for (const auto& doll : dolls) {
        REQUIRE_LE(widest_joint(world, doll), 0.005f);
        // Above the ground and down on it: the thickest of the body parts is 12.5 cm.
        for (const BodyId part : doll) {
            const f64 height = world.state(part).position.y;
            REQUIRE_GT(height, 0.03);
            REQUIRE_LT(height, 1.0);
        }
    }
}

TEST_CASE(ragdolls_same_hash_any_workers) {
    u64 expected = 0;
    for (const u32 worker_count : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        const u64 hash = run_ragdolls(*jobs, false);
        if (worker_count == 1) {
            expected = hash;
        }
        REQUIRE_EQ(hash, expected);
    }
}

TEST_CASE(ragdolls_wide_matches_ref) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 8});
    REQUIRE_EQ(run_ragdolls(*jobs, true), run_ragdolls(*jobs, false));
}

TEST_CASE(ragdoll_step_allocates_nothing) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(ragdoll_world());
    build_ragdolls(world, crowd);
    for (u32 i = 0; i < 10; ++i) {
        world.step(*jobs);
    }
    const u64 commits = platform::vm_commit_call_count();
    test::require_no_heap([&] {
        for (u32 i = 0; i < crowd_steps; ++i) {
            world.step(*jobs);
        }
        return world.stats().manifolds != 0;
    });
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
}
