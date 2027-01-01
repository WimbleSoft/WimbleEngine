#include "physics_comparison.h"

#include "physics/scene_file.h"
#include "physics/scene_world.h"
#include "process_meter.h"
#include "wimble/core/config.h"
#include "wimble/core/log.h"
#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <vector>

namespace wimble::bench {

namespace {

constexpr u32 rounds = 5;
constexpr u64 frame_ns = 1'000'000'000 / 60;

struct StepPart {
    const char* name;
    u64 physics::StepStats::*ns;
};
constexpr StepPart step_parts[] = {
    {"tree", &physics::StepStats::tree_ns},         {"pairs", &physics::StepStats::pairs_ns},
    {"contacts", &physics::StepStats::contacts_ns}, {"colors", &physics::StepStats::colors_ns},
    {"prepare", &physics::StepStats::prepare_ns},   {"joints", &physics::StepStats::joints_ns},
    {"solve", &physics::StepStats::solve_ns},       {"finish", &physics::StepStats::finish_ns},
    {"events", &physics::StepStats::events_ns},     {"sleep", &physics::StepStats::sleep_ns},
    {"(serial)", &physics::StepStats::serial_ns},
};
constexpr usize part_count = sizeof(step_parts) / sizeof(step_parts[0]);

// 0 unless it is a number between 1 and limit.
u32 parse_count(const char* text, u32 limit) {
    char* end = nullptr;
    const unsigned long value = std::strtoul(text, &end, 10);
    return end != text && *end == '\0' && value <= limit ? static_cast<u32>(value) : 0;
}

// One round. If record is not null the positions are added to it at the end of each step, and the times of that round
// must not be used.
bool run_round(const samples::physics::SceneData& scene, JobSystem& jobs, u32 substeps, bool spread, bool paced,
               std::vector<u64>& step_ns, u64 (&part_ns)[part_count], samples::physics::RecordData* record,
               u64& hash) {
    samples::physics::SceneWorld scene_world;
    if (!scene_world.init(scene, jobs, substeps, spread)) {
        return false;
    }
    physics::World& world = scene_world.world();
    u64 next_frame = process_meter::now_ns();
    for (u32 step = 1; step <= scene.header.step_count; ++step) {
        // As in a game: the workers sleep between steps, and waking them counts towards the time.
        while (paced && process_meter::now_ns() < next_frame) {
            cpu_relax();
        }
        next_frame += frame_ns;
        const u64 start = process_meter::now_ns();
        world.step(jobs);
        step_ns.push_back(process_meter::now_ns() - start);
        const physics::StepStats& stats = world.stats();
        for (usize i = 0; i < part_count; ++i) {
            part_ns[i] += stats.*step_parts[i].ns;
        }
        if (stats.dropped_pairs != 0 || stats.dropped_manifolds != 0) {
            // A scene with missing contacts is faster, but that is not what we want to measure.
            log_error("step %u dropped %u pairs and %u surfaces", step, stats.dropped_pairs, stats.dropped_manifolds);
            return false;
        }
        if (record != nullptr) {
            scene_world.append_frame(step, *record);
        }
    }
    hash = world.state_hash();
    return true;
}

} // namespace

int write_physics_scenes(const char* folder) {
    for (const char* const name : samples::physics::scene_names) {
        samples::physics::SceneData scene;
        if (!samples::physics::make_scene(name, scene)) {
            return 1;
        }
        for (u32 variation = 0; variation < samples::physics::scene_variations; ++variation) {
            samples::physics::SceneData varied = scene;
            samples::physics::vary_scene(varied, variation);
            const std::string number = variation == 0 ? "" : "-" + std::to_string(variation);
            const std::string path = std::string(folder) + "/" + name + number + ".scene";
            if (!samples::physics::write_scene(path.c_str(), varied)) {
                return 1;
            }
        }
    }
    return 0;
}

int run_physics(int argc, char** argv) {
    const char* scene_path = nullptr;
    const char* record_path = nullptr;
    u32 threads = 0;
    u32 substeps = 0;
    bool paced = false;
    bool spread = false;
    bool known = argc % 2 == 0;
    for (int i = 0; known && i < argc; i += 2) {
        const std::string_view name = argv[i];
        const char* const value = argv[i + 1];
        if (name == "--scene") {
            scene_path = value;
        } else if (name == "--out") {
            record_path = value;
        } else if (name == "--threads") {
            threads = parse_count(value, JobSystem::max_workers);
        } else if (name == "--substeps") {
            substeps = parse_count(value, 8);
        } else if (name == "--spread") {
            spread = std::string_view(value) == "1";
            known = spread;
        } else if (name == "--pace") {
            paced = std::string_view(value) == "60";
            known = paced;
        } else {
            known = false;
        }
    }
    if (!known || threads == 0 || substeps == 0 || substeps % 2 != 0 || scene_path == nullptr ||
        record_path == nullptr) {
        log_error("usage: wimble_bench --physics-run --scene <file> --threads T --substeps 2|4|6|8 --out <record> "
                  "[--spread 1] [--pace 60]");
        return 2;
    }

    samples::physics::SceneData scene;
    if (!samples::physics::read_scene(scene_path, scene)) {
        return 1;
    }
    const u32 steps = scene.header.step_count;
    if (steps == 0) {
        log_error("%s has no steps", scene_path);
        return 1;
    }
    JobSystem jobs;
    jobs.init({.worker_count = threads});

    // The rounds do the same work bit for bit: the median of each step filters out steps interrupted by other work on
    // the computer. The positions are read in a separate, unmeasured round, so copying them does not change the cache
    // or the workers' sleep.
    std::vector<u64> measured[rounds];
    u64 hashes[rounds] = {};
    u64 part_ns[rounds + 1][part_count] = {};
    for (u32 round = 0; round < rounds; ++round) {
        measured[round].reserve(steps);
        if (!run_round(scene, jobs, substeps, spread, paced, measured[round], part_ns[round], nullptr, hashes[round])) {
            return 1;
        }
    }
    samples::physics::RecordData record;
    record.poses.reserve(static_cast<usize>(steps) * scene.bodies.size());
    std::vector<u64> unused_ns;
    u64 recorded_hash = 0;
    if (!run_round(scene, jobs, substeps, spread, false, unused_ns, part_ns[rounds], &record, recorded_hash)) {
        return 1;
    }
    for (const u64 hash : hashes) {
        if (hash != recorded_hash) {
            log_error("rounds did not compute the same scene");
            return 1;
        }
    }
    // Where the time goes, microseconds per step, the median round of each part.
    for (usize i = 0; i < part_count; ++i) {
        u64 values[rounds];
        for (u32 round = 0; round < rounds; ++round) {
            values[round] = part_ns[round][i];
        }
        std::sort(values, values + rounds);
        std::printf("%s %.1f%s", step_parts[i].name, static_cast<f64>(values[rounds / 2]) / steps / 1000.0,
                    i + 1 == part_count ? "\n" : "  ");
    }
    for (u32 step = 0; step < steps; ++step) {
        u64 values[rounds];
        for (u32 round = 0; round < rounds; ++round) {
            values[round] = measured[round][step];
        }
        std::sort(values, values + rounds);
        record.step_ns.push_back(values[rounds / 2]);
    }

    record.header.content_id = scene.header.content_id;
    std::snprintf(record.header.engine, sizeof(record.header.engine), "wimble");
    std::snprintf(record.header.settings, sizeof(record.header.settings), "substeps=%u%s preset=%s", substeps,
                  spread ? " spread" : "", WIMBLE_PRESET_NAME);
    record.header.body_count = static_cast<u32>(scene.bodies.size());
    record.header.thread_count = threads;
    record.header.rounds = rounds;
    record.header.pace_hz = paced ? 60 : 0;
    return samples::physics::write_record(record_path, record) ? 0 : 1;
}

} // namespace wimble::bench
