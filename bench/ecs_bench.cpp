#include "bench.h"
#include "simd.h"
#include "wimble/core/assert.h"
#include "wimble/core/platform.h"
#include "wimble/ecs/schedule.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"

#include <algorithm>
#include <utility>
#include <vector>

using namespace wimble;

namespace {

struct Position {
    float x;
    float z;
};
struct Velocity {
    float x;
    float z;
};

using Kernel = void (*)(Position* positions, const Velocity* velocities, usize count, float dt);

// pos += vel * dt. Vectorized by hand: a slow kernel would hide the share of the iteration.
void integrate(Position* positions, const Velocity* velocities, usize count, float dt) {
    using namespace wimble::bench;
    const Float4 step = splat4(dt);
    usize i = 0;
    for (; i + 4 <= count; i += 4) {
        float* const target = &positions[i].x;
        const float* const source = &velocities[i].x;
        const Float4 low = add4(load4(target), mul4(load4(source), step));
        const Float4 high = add4(load4(target + 4), mul4(load4(source + 4), step));
        store4(target, low);
        store4(target + 4, high);
    }
    for (; i < count; ++i) {
        positions[i].x += velocities[i].x * dt;
        positions[i].z += velocities[i].z * dt;
    }
}

// The address is read at run time: the compiler cannot inline the kernel in two places separately, both call the same
// machine code.
Kernel volatile g_kernel = integrate;

template <class Body>
double time_calls(u64 repeats, const Body& body) {
    // The cache holds the other measurement's data, the first pass does not count.
    body();
    const u64 start = platform::now_ns();
    for (u64 i = 0; i < repeats; ++i) {
        body();
    }
    return static_cast<double>(platform::now_ns() - start);
}

double median_of(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    return (values[(values.size() - 1) / 2] + values[values.size() / 2]) / 2;
}

} // namespace

// Time per entity. The baseline keeps the same data in one contiguous array per component and calls the kernel once.
// The two are measured alternately in the same run.
WIMBLE_BENCHMARK(ecs_iterate, {.count = 10'000}, {.count = 100'000}, {.count = 1'000'000}) {
    constexpr float dt = 1.0f / 60.0f;
    constexpr usize warmup = 10;
    constexpr usize sample_count = 300;
    constexpr double sample_ns = 5e5;

    // Pins only the calling thread, by the same rule as the other measurements.
    JobSystem system;
    system.init({.worker_count = 1});
    const usize count = state.count();

    register_component<Position>("position");
    register_component<Velocity>("velocity");
    World world;
    world.init();
    const auto moving = world.query<Position, const Velocity>();
    Arena arena;
    WIMBLE_CHECK(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib}));
    Position* const positions = static_cast<Position*>(arena.alloc(count * sizeof(Position), 64));
    Velocity* const velocities = static_cast<Velocity*>(arena.alloc(count * sizeof(Velocity), 64));
    WIMBLE_CHECK(positions != nullptr && velocities != nullptr);
    for (usize i = 0; i < count; ++i) {
        const float value = static_cast<float>(i % 1000);
        positions[i] = {value, -value};
        velocities[i] = {1.0f + value * 0.001f, 2.0f};
        world.create_entity(positions[i], velocities[i]);
    }

    const auto run_ecs = [&world, &moving] {
        const Kernel kernel = g_kernel;
        world.for_each_chunk(moving, [kernel](const ChunkView& chunk, Position* chunk_positions,
                                              const Velocity* chunk_velocities) {
            kernel(chunk_positions, chunk_velocities, chunk.count, dt);
        });
    };
    const auto run_baseline = [positions, velocities, count] {
        const Kernel kernel = g_kernel;
        kernel(positions, velocities, count, dt);
    };

    const double call_ns = time_calls(10, run_baseline) / 10.0;
    const u64 repeats = std::max<u64>(1, static_cast<u64>(sample_ns / std::max(call_ns, 1.0)));
    std::vector<double> ecs_samples;
    std::vector<double> baseline_samples;
    for (usize sample = 0; sample < warmup + sample_count; ++sample) {
        double ecs_ns = 0;
        double baseline_ns = 0;
        if (sample % 2 == 0) {
            ecs_ns = time_calls(repeats, run_ecs);
            baseline_ns = time_calls(repeats, run_baseline);
        } else {
            baseline_ns = time_calls(repeats, run_baseline);
            ecs_ns = time_calls(repeats, run_ecs);
        }
        if (sample >= warmup) {
            ecs_samples.push_back(ecs_ns);
            baseline_samples.push_back(baseline_ns);
        }
    }
    bench::keep(positions[0]);

    const double operations = static_cast<double>(count * repeats);
    const double ecs_min = *std::min_element(ecs_samples.begin(), ecs_samples.end());
    const double baseline_min = *std::min_element(baseline_samples.begin(), baseline_samples.end());
    state.set_field("ratio_min", ecs_min / baseline_min);
    state.set_field("ratio_median", median_of(ecs_samples) / median_of(baseline_samples));
    state.set_field("baseline_min_ns", baseline_min / operations);
    state.set_field("baseline_median_ns", median_of(baseline_samples) / operations);
    state.set_field("entities_per_chunk", static_cast<double>(world.archetypes()[0]->capacity));
    state.set_samples(std::move(ecs_samples), count * repeats);
    state.set_worker_masks({system.worker_mask(0)});
}

// The same loop on many cores. The flat array is split into parts of the same size as the ECS's, and the two are
// measured alternately.
WIMBLE_BENCHMARK(ecs_iterate_parallel, {.count = 100'000, .workers = 8}, {.count = 100'000, .workers = 16},
                 {.count = 100'000, .workers = 32}, {.count = 1'000'000, .workers = 8},
                 {.count = 1'000'000, .workers = 16}, {.count = 1'000'000, .workers = 32}) {
    constexpr float dt = 1.0f / 60.0f;
    constexpr usize warmup = 10;
    constexpr usize sample_count = 300;
    constexpr double sample_ns = 3e5;

    JobSystem system;
    system.init({.worker_count = state.workers()});
    const usize count = state.count();
    register_component<Position>("position");
    register_component<Velocity>("velocity");
    World world;
    world.init();
    const auto moving = world.query<Position, const Velocity>();
    Arena arena;
    WIMBLE_CHECK(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib}));
    Position* const positions = static_cast<Position*>(arena.alloc(count * sizeof(Position), 64));
    Velocity* const velocities = static_cast<Velocity*>(arena.alloc(count * sizeof(Velocity), 64));
    WIMBLE_CHECK(positions != nullptr && velocities != nullptr);
    for (usize i = 0; i < count; ++i) {
        positions[i] = {0.0f, 0.0f};
        velocities[i] = {1.0f, 2.0f};
        world.create_entity(positions[i], velocities[i]);
    }

    const usize capacity = world.archetypes()[0]->capacity;
    const usize grain = std::max<usize>(1, moving.chunk_count() / (usize{4} * state.workers()));

    // The engine's own path: every pass starts from the query. The scheduler's update cost is divided among the passes.
    u64 passes = 1;
    Schedule schedule;
    schedule.init(world, system);
    schedule.add_system("integrate", SystemAccess{}.read<Velocity>().write<Position>(),
                        [&moving, &passes, grain](SystemContext& context) {
                            const Kernel kernel = g_kernel;
                            for (u64 pass = 0; pass < passes; ++pass) {
                                context.parallel_for_each_chunk(
                                    moving, grain,
                                    [kernel](const ChunkView& chunk, Position* rows, const Velocity* row_velocities,
                                             Commands&) { kernel(rows, row_velocities, chunk.count, dt); });
                            }
                        });
    schedule.build();
    const auto run_ecs = [&schedule] { schedule.update(); };
    const auto run_baseline = [&system, positions, velocities, count, grain, capacity] {
        const Kernel kernel = g_kernel;
        system.parallel_for(count, grain * capacity, [positions, velocities, kernel](usize begin, usize end, u32) {
            kernel(positions + begin, velocities + begin, end - begin, dt);
        });
    };

    const double call_ns = time_calls(10, run_baseline) / 10.0;
    const u64 repeats = std::max<u64>(1, static_cast<u64>(sample_ns / std::max(call_ns, 1.0)));
    passes = repeats;
    std::vector<double> ecs_samples;
    std::vector<double> baseline_samples;
    for (usize sample = 0; sample < warmup + sample_count; ++sample) {
        const double early = sample % 2 == 0 ? time_calls(1, run_ecs) : 0.0;
        const double baseline_ns = time_calls(repeats, run_baseline);
        const double ecs_ns = sample % 2 == 0 ? early : time_calls(1, run_ecs);
        if (sample >= warmup) {
            ecs_samples.push_back(ecs_ns);
            baseline_samples.push_back(baseline_ns);
        }
    }
    bench::keep(positions[0]);

    state.set_field("ratio_median", median_of(ecs_samples) / median_of(baseline_samples));
    state.set_field("baseline_median_ns", median_of(baseline_samples) / static_cast<double>(count * repeats));
    state.set_samples(std::move(ecs_samples), count * repeats);
    std::vector<u64> masks;
    for (u32 worker = 0; worker < system.worker_count(); ++worker) {
        masks.push_back(system.worker_mask(worker));
    }
    state.set_worker_masks(std::move(masks));
}
