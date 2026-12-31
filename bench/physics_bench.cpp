#include "bench.h"
#include "physics/drum.h"
#include "physics/ragdoll.h"
#include "physics/rubble.h"
#include "physics/scenes.h"
#include "physics/terrain.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"
#include "wimble/memory/budget.h"
#include "wimble/physics/cook/tile_cook.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/stages.h"
#include "wimble/physics/world.h"

#include <algorithm>
#include <functional>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

std::vector<u64> worker_masks(const JobSystem& jobs) {
    std::vector<u64> masks;
    for (u32 worker = 0; worker < jobs.worker_count(); ++worker) {
        masks.push_back(jobs.worker_mask(worker));
    }
    return masks;
}

double mean_of(const std::vector<double>& values) {
    return std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size());
}

struct TimeField {
    const char* name;
    u64 StepStats::*value;
};
constexpr TimeField time_fields[] = {
    {"total", &StepStats::total_ns},       {"tree", &StepStats::tree_ns},     {"pairs", &StepStats::pairs_ns},
    {"contacts", &StepStats::contacts_ns}, {"prepare", &StepStats::prepare_ns}, {"colors", &StepStats::colors_ns},
    {"solve", &StepStats::solve_ns},       {"finish", &StepStats::finish_ns}, {"serial", &StepStats::serial_ns},
    {"joints", &StepStats::joints_ns},     {"sleep", &StepStats::sleep_ns},
};
constexpr usize time_field_count = std::size(time_fields);

constexpr u32 no_step = ~0u;

// build(world, jobs) sets up the scene, change(world, step) is called before every step. All rounds do the same work
// bit for bit, so the median over the rounds is taken for each step: steps interrupted by other work on the computer
// are filtered out, the scene's own slow steps stay.
template <class Build, class Change>
void measure_scene(bench::State& state, const WorldDesc& desc, const Build& build, const Change& change) {
    constexpr u32 rounds = 5;
    constexpr u32 steps = 300;

    JobSystem jobs;
    jobs.init({.worker_count = state.workers()});
    std::vector<StepStats> measured(rounds * steps);
    u64 hash = 0;
    for (u32 round = 0; round < rounds; ++round) {
        World world;
        world.init(desc);
        build(world, jobs);
        for (u32 step = 0; step < steps; ++step) {
            change(world, step);
            world.step(jobs);
            const StepStats& stats = world.stats();
            // A scene with missing contacts is faster, but that is not what we want to measure.
            WIMBLE_CHECK(stats.dropped_pairs == 0 && stats.dropped_manifolds == 0,
                         "step %u dropped %u pairs and %u surfaces", step, stats.dropped_pairs,
                         stats.dropped_manifolds);
            measured[round * steps + step] = stats;
        }
        WIMBLE_CHECK(round == 0 || hash == world.state_hash(), "physics_step rounds did not compute the same scene");
        hash = world.state_hash();
    }

    // The median of each step, field by field.
    std::vector<double> medians[time_field_count];
    for (usize field = 0; field < time_field_count; ++field) {
        for (u32 step = 0; step < steps; ++step) {
            u64 values[rounds];
            for (u32 round = 0; round < rounds; ++round) {
                values[round] = measured[round * steps + step].*time_fields[field].value;
            }
            std::sort(values, values + rounds);
            medians[field].push_back(static_cast<double>(values[rounds / 2]));
        }
    }

    std::vector<double> slowest = medians[0];
    std::sort(slowest.begin(), slowest.end(), std::greater<double>());
    state.set_field("mean_ms", mean_of(medians[0]) * 1e-6);
    state.set_field("slowest_1_percent_ms", slowest[steps / 100 - 1] * 1e-6);
    state.set_field("worst_ms", slowest[0] * 1e-6);
    for (usize field = 1; field < time_field_count; ++field) {
        state.set_field(std::string(time_fields[field].name) + "_mean_ms", mean_of(medians[field]) * 1e-6);
        // The limit for single core work applies to the explosion step, not to the average.
        if (time_fields[field].value == &StepStats::serial_ns) {
            state.set_field("serial_worst_ms", *std::max_element(medians[field].begin(), medians[field].end()) * 1e-6);
        }
    }

    const StepStats& last = measured.back();
    double yields = 0.0;
    u32 most_awake = 0;
    for (const StepStats& stats : measured) {
        most_awake = std::max(most_awake, stats.awake_bodies);
        yields += static_cast<double>(stats.yields);
    }
    // In a sleeping scene the counts change from step to step: the most awake, and the two counts of the last step.
    state.set_field("most_awake_bodies", most_awake);
    state.set_field("awake_bodies", last.awake_bodies);
    state.set_field("sleeping_bodies", last.sleeping_bodies);
    state.set_field("us_per_body", mean_of(medians[0]) * 1e-3 / static_cast<double>(most_awake));
    state.set_field("joints", last.joints);
    state.set_field("pairs", last.pairs);
    state.set_field("manifolds", last.manifolds);
    state.set_field("reused_manifolds", last.reused_manifolds);
    state.set_field("points", last.points);
    state.set_field("colors", last.colors);
    state.set_field("overflow_manifolds", last.overflow_manifolds);
    state.set_field("yields_per_step", yields / static_cast<double>(measured.size()));
    state.set_samples(std::move(medians[0]), 1);
    state.set_worker_masks(worker_masks(jobs));
}

struct GeometryArena {
    explicit GeometryArena(usize bytes) {
        check_memory(arena.init({.tag = MemoryTag::physics_geometry, .reserve_bytes = bytes}),
                     MemoryTag::physics_geometry, bytes);
    }
    Arena arena;
};

// count parts in a square grid spread over the whole tile.
void add_part_grid(std::vector<ShapeDesc>& parts, const Hull& hull, u32 count, f32 y) {
    u32 side = 1;
    while (side * side < count) {
        ++side;
    }
    const f32 spacing = static_cast<f32>(tile_size) / static_cast<f32>(side);
    for (u32 i = 0; i < count; ++i) {
        ShapeDesc part;
        part.hull = &hull;
        part.offset = {(static_cast<f32>(i % side) + 0.5f) * spacing, y,
                       (static_cast<f32>(i / side) + 0.5f) * spacing};
        parts.push_back(part);
    }
}

const Tile* cook_parts(Arena& arena, const std::vector<ShapeDesc>& parts, const f32* heights) {
    TileDesc desc;
    desc.heights = heights;
    desc.parts = parts.data();
    desc.part_count = static_cast<u32>(parts.size());
    const Tile* tile = cook_tile(arena, desc);
    WIMBLE_CHECK(tile != nullptr, "tile with %u parts does not fit", desc.part_count);
    return tile;
}

// 36 pyramids, 1,980 boxes, sleep off; they are knocked over before topple_step.
void measure_pyramids(bench::State& state, u32 topple_step) {
    measure_scene(
        state, samples::physics::pyramid_world(),
        [](World& world, JobSystem&) { samples::physics::build_pyramids(world, 36, 10); },
        [topple_step](World& world, u32 step) {
            if (step == topple_step) {
                samples::physics::topple_pyramids(world, 36, 10);
            }
        });
}

} // namespace

// S1.
WIMBLE_BENCHMARK(physics_step, {.count = 1980}, {.count = 1980, .workers = 4}, {.count = 1980, .workers = 7},
                 {.count = 1980, .workers = 8}, {.count = 1980, .workers = 16}) {
    measure_pyramids(state, no_step);
}

// The steps S1 does not show: contacts both begin and end, surfaces are computed again, the tree degrades.
WIMBLE_BENCHMARK(physics_step_toppled, {.count = 1980}, {.count = 1980, .workers = 4},
                 {.count = 1980, .workers = 7}) {
    measure_pyramids(state, 30);
}

// S3 on flat ground: 160 ragdolls, 1,920 parts, 1,760 joints. For the first half second of the 5 seconds all of them
// are in the air, then they pile up. us_per_body is compared with the 0.30 of Box3D's rain scene.
WIMBLE_BENCHMARK(physics_step_ragdolls, {.count = 1920}, {.count = 1920, .workers = 4},
                 {.count = 1920, .workers = 7}) {
    measure_scene(
        state, samples::physics::ragdoll_world(),
        [](World& world, JobSystem&) { samples::physics::build_ragdolls(world, 160); }, [](World&, u32) {});
}

// S4 on flat triangle ground: 2,000 rocks with 8-20 corners, one pile.
WIMBLE_BENCHMARK(physics_step_rubble, {.count = 2000}, {.count = 2000, .workers = 4}, {.count = 2000, .workers = 7}) {
    Arena arena;
    check_memory(arena.init({.tag = MemoryTag::physics_geometry, .reserve_bytes = 16 * mib}),
                 MemoryTag::physics_geometry, 16 * mib);
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(arena);
    measure_scene(
        state, samples::physics::rubble_world(),
        [&geometry](World& world, JobSystem&) { samples::physics::build_rubble(world, geometry, 2000); },
        [](World&, u32) {});
}

// S3 itself: the same ragdolls fall on the terrain's slope.
WIMBLE_BENCHMARK(physics_step_ragdolls_terrain, {.count = 1920}, {.count = 1920, .workers = 4},
                 {.count = 1920, .workers = 7}) {
    GeometryArena scope(16 * mib);
    const Tile* valley = samples::physics::cook_valley(scope.arena);
    WorldDesc desc = samples::physics::ragdoll_world();
    desc.has_tiles = true;
    measure_scene(
        state, desc, [valley](World& world, JobSystem&) { samples::physics::build_ragdolls(world, 160, valley); },
        [](World&, u32) {});
}

// S4 itself: the pile is at the shared corner of four tiles.
WIMBLE_BENCHMARK(physics_step_rubble_terrain, {.count = 2000}, {.count = 2000, .workers = 4},
                 {.count = 2000, .workers = 7}) {
    GeometryArena scope(16 * mib);
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    const Tile* valley = samples::physics::cook_valley(scope.arena);
    WorldDesc desc = samples::physics::rubble_world();
    desc.has_tiles = true;
    measure_scene(
        state, desc,
        [&geometry, valley](World& world, JobSystem&) {
            samples::physics::build_rubble(world, geometry, 2000, valley);
        },
        [](World&, u32) {});
}

// S2: 2,000 rocks in a turning drum, never settles.
WIMBLE_BENCHMARK(physics_step_drum, {.count = 2000}, {.count = 2000, .workers = 4}, {.count = 2000, .workers = 7}) {
    GeometryArena scope(16 * mib);
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    measure_scene(
        state, samples::physics::drum_world(),
        [&geometry](World& world, JobSystem&) { samples::physics::build_drum(world, geometry, 2000); },
        [](World&, u32) {});
}

// S5: flat terrain on four tiles with 100,000 static parts, 10 rolling spheres and next to them 20,000 sleeping boxes
// or none. The gate is 0.06 ms on 7 workers; the sleepers must change the sum of solve_mean_ms and prepare_mean_ms by
// less than 5%.
WIMBLE_BENCHMARK(physics_step_sleeping, {.count = 10, .workers = 7}, {.count = 20'010},
                 {.count = 20'010, .workers = 4}, {.count = 20'010, .workers = 7}) {
    GeometryArena scope(32 * mib);
    const Hull part = make_box({0.4f, 0.4f, 0.4f});
    const std::vector<f32> flat(static_cast<usize>(tile_samples) * tile_samples, 0.0f);
    const Tile* tiles[4];
    for (const Tile*& tile : tiles) {
        std::vector<ShapeDesc> parts;
        add_part_grid(parts, part, 25'000, 6.0f); // on top of the pyramids
        tile = cook_parts(scope.arena, parts, flat.data());
    }
    const u32 piles = static_cast<u32>(state.count()) / 10 - 1;
    WorldDesc desc;
    desc.has_tiles = true;
    measure_scene(
        state, desc,
        [piles, &tiles](World& world, JobSystem& jobs) {
            for (i32 i = 0; i < 4; ++i) {
                WIMBLE_CHECK(world.set_tile(i % 2 - 1, i / 2 - 1, tiles[i]), "tile %d has no place", i);
            }
            samples::physics::build_sleeping_field(world, jobs, piles, 10, true);
        },
        [](World&, u32) {});
}

namespace {

// In the world of S5, from a single thread, time per ray or sweep. One call has count queries: the difference between 1
// and 4,096 is the gain of the 8-wide walk.
template <class Query, class Fill, class Call>
void measure_queries(bench::State& state, const Fill& fill, const Call& call) {
    GeometryArena scope(32 * mib);
    const Hull part = make_box({0.4f, 0.4f, 0.4f});
    std::vector<ShapeDesc> parts;
    add_part_grid(parts, part, 25'000, 6.0f);
    const std::vector<f32> flat(static_cast<usize>(tile_samples) * tile_samples, 0.0f);
    const Tile* tile = cook_parts(scope.arena, parts, flat.data());
    JobSystem jobs;
    jobs.init({.worker_count = 1});
    WorldDesc desc;
    desc.has_tiles = true;
    World world;
    world.init(desc);
    for (i32 i = 0; i < 4; ++i) {
        WIMBLE_CHECK(world.set_tile(i % 2 - 1, i / 2 - 1, tile), "tile %d has no place", i);
    }
    samples::physics::build_sleeping_field(world, jobs, 1999, 10, true);
    world.step(jobs); // so the trees are refreshed after the added bodies

    constexpr u32 total = 4096;
    std::mt19937 random(71);
    std::uniform_real_distribution<f32> signed_unit(-1.0f, 1.0f);
    std::vector<Query> queries;
    for (u32 i = 0; i < total; ++i) {
        queries.push_back(fill(i, [&] { return signed_unit(random); }));
    }
    std::vector<Hit> hits(total);
    const u32 count = static_cast<u32>(state.count());
    state.measure(total, [&] {
        for (u32 first = 0; first < total; first += count) {
            call(world, queries.data() + first, hits.data() + first, count);
        }
        bench::keep(hits[0]);
    });
    state.set_field("hits", static_cast<double>(std::count_if(hits.begin(), hits.end(),
                                                              [](const Hit& hit) { return hit.hit; })));
}

} // namespace

// Rays side by side: a fan of 64 from each of 64 eyes.
WIMBLE_BENCHMARK(physics_raycast_fan, {.count = 1}, {.count = 4096}) {
    measure_queries<Ray>(
        state,
        [](u32 i, const auto&) {
            const f32 across = static_cast<f32>(i % 8) * 0.02f;
            const f32 down = static_cast<f32>(i / 8 % 8) * 0.02f;
            Ray ray;
            ray.origin = {static_cast<f64>(i / 64 % 8) * 40.0 - 140.0, 4.0, static_cast<f64>(i / 512) * 40.0 - 140.0};
            ray.direction = {1.0f, -0.02f - down, across};
            ray.max_distance = 200.0f;
            return ray;
        },
        [](const World& world, const Ray* rays, Hit* hits, u32 count) { world.raycast(rays, hits, count); });
}

WIMBLE_BENCHMARK(physics_raycast_random, {.count = 1}, {.count = 4096}) {
    measure_queries<Ray>(
        state,
        [](u32, const auto& random) {
            Ray ray;
            ray.origin.x = static_cast<f64>(random()) * 200.0;
            ray.origin.y = static_cast<f64>(random()) * 5.0 + 6.0;
            ray.origin.z = static_cast<f64>(random()) * 200.0;
            ray.direction.x = random();
            ray.direction.y = random() * 0.3f;
            ray.direction.z = random();
            ray.max_distance = 200.0f;
            return ray;
        },
        [](const World& world, const Ray* rays, Hit* hits, u32 count) { world.raycast(rays, hits, count); });
}

WIMBLE_BENCHMARK(physics_sweep_random, {.count = 1}, {.count = 4096}) {
    measure_queries<SweepQuery>(
        state,
        [](u32 i, const auto& random) {
            SweepQuery sweep;
            sweep.shape.type = i % 2 == 0 ? ShapeType::sphere : ShapeType::capsule;
            sweep.shape.radius = 0.3f;
            sweep.shape.half_height = 0.6f;
            sweep.position.x = static_cast<f64>(random()) * 200.0;
            sweep.position.y = static_cast<f64>(random()) + 2.5;
            sweep.position.z = static_cast<f64>(random()) * 200.0;
            sweep.direction.x = random();
            sweep.direction.y = random() * 0.2f;
            sweep.direction.z = random();
            sweep.max_distance = 20.0f;
            return sweep;
        },
        [](const World& world, const SweepQuery* sweeps, Hit* hits, u32 count) { world.sweep(sweeps, hits, count); });
}

// The step must not slow down when the world grows: the collapse of S1 with 1,000 or 1,000,000 static parts in total on
// 16 tiles. The first 1,000 parts are the same in both worlds and next to the scene, the rest are far away. The
// difference in mean_ms must be under 5%.
WIMBLE_BENCHMARK(world_size_is_free, {.count = 1'000, .workers = 7}, {.count = 1'000'000, .workers = 7}) {
    GeometryArena scope(128 * mib);
    const Hull part = make_box({0.4f, 0.4f, 0.4f});
    const u32 far_parts = (static_cast<u32>(state.count()) - 1'000) / 16;
    std::vector<const Tile*> tiles;
    for (i32 i = 0; i < 16; ++i) {
        const i32 x = i % 4 - 2;
        const i32 z = i / 4 - 2;
        std::vector<ShapeDesc> parts;
        if (x >= -1 && x <= 0 && z >= -1 && z <= 0) {
            add_part_grid(parts, part, 250, 12.0f);
        }
        add_part_grid(parts, part, far_parts, -60.0f);
        tiles.push_back(cook_parts(scope.arena, parts, nullptr));
    }
    WorldDesc desc = samples::physics::pyramid_world();
    desc.has_tiles = true;
    measure_scene(
        state, desc,
        [&tiles](World& world, JobSystem& jobs) {
            samples::physics::build_pyramids(world, 36, 10);
            for (i32 i = 0; i < 16; ++i) {
                WIMBLE_CHECK(world.set_tile(i % 4 - 2, i / 4 - 2, tiles[static_cast<usize>(i)]),
                             "tile %d has no place", i);
            }
            // Tiles arrive two per step, the measurement starts when all are in place.
            for (u32 i = 0; i < 8; ++i) {
                world.step(jobs);
            }
        },
        [](World& world, u32 step) {
            if (step == 30) {
                samples::physics::topple_pyramids(world, 36, 10);
            }
        });
}

// While S1 sleeps, all pyramids wake in the same step and go back to sleep together. serial_worst_ms must be at most
// 0.20.
WIMBLE_BENCHMARK(physics_step_woken, {.count = 1980}, {.count = 1980, .workers = 4}, {.count = 1980, .workers = 7}) {
    WorldDesc desc = samples::physics::pyramid_world();
    desc.allow_sleep = true;
    measure_scene(
        state, desc,
        [](World& world, JobSystem& jobs) {
            samples::physics::build_pyramids(world, 36, 10);
            samples::physics::run_until_asleep(world, jobs, 1200);
            WIMBLE_CHECK(world.awake_count() == 0, "%u bodies did not fall asleep", world.awake_count());
        },
        [](World& world, u32 step) {
            if (step == 20) {
                for (u32 pyramid = 0; pyramid < 36; ++pyramid) {
                    world.wake({1 + pyramid * 55, 1});
                }
            }
        });
}

// The cost of the synchronization in one step: 170 empty stages. The stages have many parts, those with one part never
// synchronize.
WIMBLE_BENCHMARK(physics_stage_overhead, {.count = 170, .workers = 7}) {
    const u32 stage_count = static_cast<u32>(state.count());
    JobSystem jobs;
    jobs.init({.worker_count = state.workers()});
    Arena arena;
    check_memory(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}), MemoryTag::tests, 1 * mib);
    StageRunner runner;
    runner.init(arena, stage_count);
    state.measure(1, [&] {
        runner.begin(jobs.worker_count());
        for (u32 i = 0; i < stage_count; ++i) {
            runner.add([](void*, u32, u32, u32) {}, nullptr, jobs.worker_count(), 1);
        }
        runner.run(jobs);
    });
    state.set_field("all_stages_us", state.result().median_ns * 1e-3);
    state.set_worker_masks(worker_masks(jobs));
}
