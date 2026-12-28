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
    shape.material.id = 3;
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
    desc.gravity = 0.0f; // adımın kendi ağırlığı impulsa %3 eklerdi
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
    // Duran cisim kayıt üretmez.
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
    }
    REQUIRE_EQ(world.events().friction_count, 0u);
    REQUIRE_EQ(world.events().impact_count, 0u);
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
    // Hepsi aynı adımda çarpar, numarası büyük olan daha hızlıdır.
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
