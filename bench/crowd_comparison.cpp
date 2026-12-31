#include "crowd_comparison.h"

#include "crowd/simulation.h"
#include "crowd/state.h"
#include "process_meter.h"
#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/file.h"
#include "wimble/core/log.h"
#include "wimble/core/platform.h"
#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <vector>

namespace wimble::bench {

namespace {

constexpr u32 warmup_steps = 60;
constexpr u32 last_step = 360;
constexpr u64 time_limit_ns = 60'000'000'000;
constexpr u64 frame_ns = 1'000'000'000 / 60;

// 0 unless it is a number between 1 and limit.
u32 parse_count(const char* text, u32 limit) {
    char* end = nullptr;
    const unsigned long value = std::strtoul(text, &end, 10);
    return end != text && *end == '\0' && value <= limit ? static_cast<u32>(value) : 0;
}

bool read_states(const char* path, std::vector<crowd::StateRecord>& states) {
    std::FILE* const file = std::fopen(path, "rb");
    if (file == nullptr) {
        log_error("cannot open %s", path);
        return false;
    }
    crowd::StateRecord record{};
    usize bytes = std::fread(&record, 1, sizeof(record), file);
    for (; bytes == sizeof(record); bytes = std::fread(&record, 1, sizeof(record), file)) {
        states.push_back(record);
    }
    const bool whole = bytes == 0 && std::ferror(file) == 0 && !states.empty();
    std::fclose(file);
    if (!whole) {
        log_error("%s is not a crowd state file", path);
    }
    return whole;
}

} // namespace

int run_crowd(int argc, char** argv) {
    u32 agents = 0;
    u32 threads = 0;
    const char* result_path = nullptr;
    const char* state_path = nullptr;
    bool paced = false;
    bool known = argc % 2 == 0;
    for (int i = 0; known && i < argc; i += 2) {
        const std::string_view name = argv[i];
        const char* const value = argv[i + 1];
        if (name == "--agents") {
            agents = parse_count(value, crowd::Simulation::max_agents);
        } else if (name == "--threads") {
            threads = parse_count(value, JobSystem::max_workers);
        } else if (name == "--out") {
            result_path = value;
        } else if (name == "--state") {
            state_path = value;
        } else if (name == "--pace") {
            paced = std::string_view(value) == "60";
            known = paced;
        } else {
            known = false;
        }
    }
    if (!known || agents == 0 || threads == 0 || result_path == nullptr || state_path == nullptr) {
        log_error("usage: wimble_bench --crowd --agents N --threads T --out <json> --state <bin> [--pace 60]");
        return 2;
    }

    const u64 cycles_per_second = process_meter::measure_cycles_per_second();
    std::vector<u64> step_ns;
    step_ns.reserve(last_step - warmup_steps);

    JobSystem jobs;
    jobs.init({.worker_count = threads});
    crowd::Simulation simulation;
    simulation.init(jobs);
    const u64 private_base = process_meter::private_bytes();
    simulation.spawn(agents);

    u32 steps_done = 0;
    const u64 deadline = process_meter::now_ns() + time_limit_ns;
    while (steps_done < warmup_steps && process_meter::now_ns() < deadline) {
        simulation.step();
        ++steps_done;
    }
    if (steps_done < warmup_steps) {
        log_error("time limit reached after %u of %u warmup steps", steps_done, warmup_steps);
        return 1;
    }
    if (!simulation.write_state(state_path)) {
        log_error("cannot write %s", state_path);
        return 1;
    }

    const u64 cycles_before = process_meter::process_cycles();
    u64 next_frame = process_meter::now_ns();
    while (steps_done < last_step && process_meter::now_ns() < deadline) {
        // As in a game: the workers sleep between steps, and waking them counts towards the time.
        while (paced && process_meter::now_ns() < next_frame) {
            cpu_relax();
        }
        next_frame += frame_ns;
        const u64 start = process_meter::now_ns();
        simulation.step();
        step_ns.push_back(process_meter::now_ns() - start);
        ++steps_done;
    }
    const u64 cycles_after = process_meter::process_cycles();
    const u64 private_end = process_meter::private_bytes();
    WIMBLE_CHECK(cycles_per_second != 0 && cycles_before != 0 && cycles_after != 0 && private_base != 0 &&
                     private_end != 0,
                 "process measurements failed");

    char mask[32];
    std::snprintf(mask, sizeof(mask), "0x%llX", platform::query_cpu_topology().process_mask);
    constexpr bool release_build = std::string_view(WIMBLE_PRESET_NAME) == "release";
    std::string text = "{\n  \"variant\": \"wimble\",\n";
    text += "  \"agents\": " + std::to_string(agents) + ",\n";
    text += "  \"threads\": " + std::to_string(threads) + ",\n";
    text += "  \"warmup_steps\": " + std::to_string(warmup_steps) + ",\n";
    text += "  \"steps_done\": " + std::to_string(steps_done) + ",\n";
    // In a paced measurement the waiting itself uses the CPU, so the number would be meaningless.
    if (!paced) {
        text += "  \"cpu_cycles\": " + std::to_string(cycles_after - cycles_before) + ",\n";
    }
    text += "  \"cycles_per_second\": " + std::to_string(cycles_per_second) + ",\n";
    text += "  \"private_base_bytes\": " + std::to_string(private_base) + ",\n";
    text += "  \"private_end_bytes\": " + std::to_string(private_end) + ",\n";
    text += "  \"process_mask\": \"" + std::string(mask) + "\",\n";
    text += std::string("  \"release_build\": ") + (release_build ? "true" : "false") + ",\n";
    text += "  \"step_ns\": [";
    for (usize i = 0; i < step_ns.size(); ++i) {
        text += (i == 0 ? "" : ", ") + std::to_string(step_ns[i]);
    }
    text += "]\n}\n";
    if (!write_file(result_path, text.data(), text.size())) {
        log_error("cannot write %s", result_path);
        return 1;
    }
    return 0;
}

int compare_crowd_states(const char* path_a, const char* path_b) {
    std::vector<crowd::StateRecord> a;
    std::vector<crowd::StateRecord> b;
    if (!read_states(path_a, a) || !read_states(path_b, b)) {
        return 2;
    }
    if (a.size() != b.size()) {
        log_error("agent counts differ: %zu and %zu", a.size(), b.size());
        return 2;
    }
    const crowd::StateComparison result = crowd::compare_states(a.data(), b.data(), a.size());
    // JSON has no infinity.
    char max_deviation[32] = "null";
    if (std::isfinite(result.max_deviation)) {
        std::snprintf(max_deviation, sizeof(max_deviation), "%.9g", result.max_deviation);
    }
    std::printf("{\"valid\": %s, \"agents\": %zu, \"deviating_agents\": %zu, \"deviating_ratio\": %.9g, "
                "\"max_deviation_m\": %s, \"goal_mismatches\": %zu}\n",
                result.valid ? "true" : "false", a.size(), result.deviating,
                static_cast<double>(result.deviating) / static_cast<double>(a.size()), max_deviation,
                result.goal_mismatches);
    return result.valid ? 0 : 1;
}

} // namespace wimble::bench
