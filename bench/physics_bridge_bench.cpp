#include "bench.h"
#include "wimble/core/platform.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/physics/hull.h"
#include "wimble/physics_ecs/bridge.h"

#include <algorithm>
#include <utility>
#include <vector>

using namespace wimble;

namespace {

constexpr u32 sleeping_count = 20'000;
constexpr u32 moving_count = 2'000;
constexpr u32 batch_count = 2'000; // the limit on moving bodies does not take them all at once

double median_of(std::vector<double> values) {
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2), values.end());
    return values[values.size() / 2];
}

} // namespace

// 20,000 boxes sleeping separately on the ground and 2,000 kinematic bodies turning above them.
WIMBLE_BENCHMARK(physics_bridge, {.count = moving_count}, {.count = moving_count, .workers = 7}) {
    static const physics::Hull box = physics::make_box({0.25f, 0.25f, 0.25f});
    static const physics::Hull ground = physics::make_box({100.0f, 0.5f, 100.0f});
    physics::ShapeDesc shape;
    shape.hull = &box;
    physics::ShapeDesc ground_shape;
    ground_shape.hull = &ground;

    JobSystem jobs;
    jobs.init({.worker_count = state.workers()});
    World entities;
    entities.init({.max_entities = 65536, .max_chunks = 4096, .max_archetypes = 32});
    physics::World bodies;
    bodies.init({});
    physics_ecs::Bridge bridge;
    bridge.init(entities, bodies);

    const auto add = [&](physics::BodyType type, const DVec3& position, const Vec3& turn) {
        physics::BodyDesc desc;
        desc.type = type;
        desc.position = position;
        desc.angular_velocity = turn;
        desc.shapes = type == physics::BodyType::fixed ? &ground_shape : &shape;
        desc.shape_count = 1;
        return entities.create_entity(Pose{}, physics_ecs::BodyRef{}, desc);
    };
    const auto step = [&] {
        bridge.before_step(jobs);
        bodies.step(jobs);
        bridge.after_step(jobs);
    };
    const auto place = [](u32 i, double y) { return DVec3{(i % 150) * 1.2 - 90.0, y, (i / 150) * 1.2 - 90.0}; };

    (void)add(physics::BodyType::fixed, {0.0, -0.5, 0.0}, {});
    std::vector<Entity> sleepers;
    for (u32 i = 0; i < sleeping_count; ++i) {
        sleepers.push_back(add(physics::BodyType::dynamic, place(i, 0.25), {}));
        if ((i + 1) % batch_count == 0) {
            step();
            for (u32 k = 0; k < 200 && bodies.awake_count() != 0; ++k) {
                step();
            }
        }
    }
    for (u32 i = 0; i < moving_count; ++i) {
        (void)add(physics::BodyType::kinematic, place(i, 10.0), {0.0f, 1.0f, 0.0f});
    }
    for (u32 i = 0; i < 10; ++i) {
        step();
    }

    constexpr u32 steps = 600;
    std::vector<double> before;
    std::vector<double> after;
    std::vector<double> both;
    const auto measure = [&] {
        const u64 start = platform::now_ns();
        bridge.before_step(jobs);
        const u64 middle = platform::now_ns();
        bodies.step(jobs);
        const u64 stepped = platform::now_ns();
        bridge.after_step(jobs);
        const u64 end = platform::now_ns();
        before.push_back(static_cast<double>(middle - start));
        after.push_back(static_cast<double>(end - stepped));
        both.push_back(before.back() + after.back());
    };
    for (u32 i = 0; i < steps; ++i) {
        measure();
    }
    state.set_field("before_us", median_of(before) * 1e-3);
    state.set_field("after_us", median_of(after) * 1e-3);
    state.set_field("awake_bodies", bodies.awake_count());
    state.set_field("sleeping_bodies", bodies.stats().sleeping_bodies);
    std::vector<double> samples = both;

    // One death per step: the body is searched among all numbers. The worst case is the sleeper born last.
    before.clear();
    for (u32 i = 0; i < 100; ++i) {
        entities.destroy_entity(sleepers[sleepers.size() - 1 - i]);
        measure();
    }
    state.set_field("before_one_death_us", median_of(before) * 1e-3);
    state.set_samples(std::move(samples), 1);
    std::vector<u64> masks;
    for (u32 worker = 0; worker < jobs.worker_count(); ++worker) {
        masks.push_back(jobs.worker_mask(worker));
    }
    state.set_worker_masks(std::move(masks));
}
