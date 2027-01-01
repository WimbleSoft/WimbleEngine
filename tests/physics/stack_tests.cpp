#include "physics/physics_support.h"
#include "physics/scenes.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/physics/world.h"

#include <algorithm>
#include <cmath>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

void require_top_stays(World& world, JobSystem& jobs, BodyId top, u32 steps) {
    const BodyState start = world.state(top);
    for (u32 i = 0; i < steps; ++i) {
        world.step(jobs);
        const BodyState now = world.state(top);
        const f64 x = now.position.x - start.position.x;
        const f64 z = now.position.z - start.position.z;
        REQUIRE_LE(std::sqrt(x * x + z * z), 0.01);
        if (i % 100 == 0) {
            test::progress();
        }
    }
    // A soft contact is squeezed by the load: between two boxes, 2 g / (2 pi 30)^2 per box above, 2.5 cm in ten layers.
    REQUIRE_LE(std::abs(world.state(top).position.y - start.position.y), 0.04);
    REQUIRE_LT(length(world.state(top).velocity), 0.01f);
}

} // namespace

TEST_CASE(box_stack_10) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    BodyId top;
    for (u32 i = 0; i < 10; ++i) {
        top = test::add_body(world, box, BodyType::dynamic, {0.0, 0.5 + i, 0.0});
    }
    require_top_stays(world, *jobs, top, 1800 / test::slow_divisor);
}

TEST_CASE(pyramid_55) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(test::small_world());
    samples::physics::build_pyramids(world, 1, 10);
    const BodyId top{55, 1};
    REQUIRE(world.is_valid(top));
    REQUIRE_LT(std::abs(world.state(top).position.y - 9.5), 1e-6);
    // The pile settles in less than a second.
    require_top_stays(world, *jobs, top, test::slow_divisor == 1 ? 1800 : 90);
    // A settled pile does not compute its contacts again.
    REQUIRE_GE(world.stats().reused_manifolds * 100, world.stats().manifolds * 95);
}

// A game made of stacks can choose two substeps. With contacts stiffer than about 20 Hz the boxes creep apart there.
TEST_CASE(pyramid_does_not_creep_with_two_substeps) {
    constexpr u32 boxes = 55;
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    WorldDesc desc = test::small_world();
    desc.substeps = 2;
    world.init(desc);
    samples::physics::build_pyramids(world, 1, 10);
    std::vector<DVec3> start;
    for (u32 i = 1; i <= boxes; ++i) {
        start.push_back(world.state({i, 1}).position);
    }
    for (u32 i = 0; i < 1800 / test::slow_divisor; ++i) {
        world.step(*jobs);
        if (i % 100 == 0) {
            test::progress();
        }
    }
    f64 farthest = 0.0;
    for (u32 i = 1; i <= boxes; ++i) {
        const DVec3 now = world.state({i, 1}).position;
        farthest = std::max(farthest, std::hypot(now.x - start[i - 1].x, now.z - start[i - 1].z));
    }
    REQUIRE_LE(farthest, 0.01);
}

TEST_CASE(thrown_boxes_break_the_pyramids) {
    // In slow builds two pyramids side by side, at z = -1.5: two of the four boxes hit them, two go into empty space.
    // The impact is the same as in the large scene, in step 20. The pushed boxes topple slowly: the time is not cut,
    // instead it stops when the expected collapse is seen.
    constexpr f64 front_z = test::slow_divisor == 1 ? 8.0 : -1.0;
    constexpr u32 pyramids = test::slow_divisor == 1 ? 36 : 2;
    constexpr u32 columns = test::slow_divisor == 1 ? 6 : 2;
    constexpr u32 hits = test::slow_divisor == 1 ? 4 : 2;
    constexpr u32 steps = 150;
    constexpr u32 check_interval = test::slow_divisor == 1 ? steps : 10;
    constexpr u32 boxes = pyramids * 55;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(samples::physics::pyramid_world());
    samples::physics::build_pyramids(world, pyramids, 10);
    samples::physics::throw_boxes(world, front_z);
    for (u32 i = 1; i <= samples::physics::thrown_box_count; ++i) {
        REQUIRE(world.is_valid({boxes + i, 1}));
        REQUIRE_LT(std::abs(world.state({boxes + i, 1}).velocity.z + 60.0f), 1e-3f);
    }
    std::vector<DVec3> start;
    for (u32 i = 0; i < boxes; ++i) {
        start.push_back(world.state({1 + i, 1}).position);
    }
    // The frontmost row (largest z) is the last one. At least eight boxes of every pyramid that is hit must leave their
    // places.
    const auto count_broken = [&] {
        u32 broken = 0;
        for (u32 pyramid = pyramids - columns; pyramid < pyramids; ++pyramid) {
            u32 moved = 0;
            for (u32 i = pyramid * 55; i < (pyramid + 1) * 55; ++i) {
                moved += length(to_vec3(world.state({1 + i, 1}).position - start[i])) > 1.0f ? 1u : 0u;
            }
            broken += moved >= 8 ? 1u : 0u;
        }
        return broken;
    };
    u32 broken = 0;
    for (u32 i = 0; i < steps && broken < hits; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.stats().dropped_pairs, 0u);
        REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
        if (i % 10 == 0) {
            test::progress();
        }
        if ((i + 1) % check_interval == 0) {
            broken = count_broken();
        }
    }
    REQUIRE_GE(broken, hits);
}
