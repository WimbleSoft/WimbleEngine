#include "physics/physics_support.h"
#include "physics/scenes.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/physics/world.h"

#include <cmath>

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
    // Yumuşak temas yükle ezilir: iki kutu arasında, üstteki kutu başına 2 g / (2 pi 30)^2, on katta 2,5 cm.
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
    require_top_stays(world, *jobs, top, 1800 / test::slow_divisor);
    // Durulmuş yığın temasları yeniden hesaplamaz.
    REQUIRE_GE(world.stats().reused_manifolds * 100, world.stats().manifolds * 95);
}
