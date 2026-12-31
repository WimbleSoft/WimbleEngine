#include "bench.h"
#include "crowd/simulation.h"
#include "wimble/core/platform.h"
#include "wimble/jobs/job_system.h"

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

using namespace wimble;

namespace {

double median_of(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    return (values[(values.size() - 1) / 2] + values[values.size() / 2]) / 2;
}

} // namespace

// Time per step. The wall and work times of the systems are the medians of the same steps.
WIMBLE_BENCHMARK(crowd_step,
                 {.count = 1'000}, {.count = 1'000, .workers = 8},
                 {.count = 1'000, .workers = 16}, {.count = 1'000, .workers = 32},
                 {.count = 10'000}, {.count = 10'000, .workers = 8},
                 {.count = 10'000, .workers = 16}, {.count = 10'000, .workers = 32},
                 {.count = 50'000}, {.count = 50'000, .workers = 8},
                 {.count = 50'000, .workers = 16}, {.count = 50'000, .workers = 32},
                 {.count = 100'000}, {.count = 100'000, .workers = 8},
                 {.count = 100'000, .workers = 16}, {.count = 100'000, .workers = 32}) {
    constexpr u32 warmup_steps = 60;
    constexpr u32 measured_steps = 300;
    constexpr u32 system_count = crowd::Simulation::system_count;

    JobSystem jobs;
    jobs.init({.worker_count = state.workers()});
    crowd::Simulation simulation;
    simulation.init(jobs);
    simulation.spawn(static_cast<u32>(state.count()));
    for (u32 step = 0; step < warmup_steps; ++step) {
        simulation.step();
    }

    std::vector<double> samples(measured_steps);
    std::vector<double> wall[system_count];
    std::vector<double> work[system_count];
    for (u32 system = 0; system < system_count; ++system) {
        wall[system].resize(measured_steps);
        work[system].resize(measured_steps);
    }
    for (u32 step = 0; step < measured_steps; ++step) {
        const u64 start = platform::now_ns();
        simulation.step();
        samples[step] = static_cast<double>(platform::now_ns() - start);
        for (u32 system = 0; system < system_count; ++system) {
            const SystemTimes times = simulation.system_times(system);
            wall[system][step] = static_cast<double>(times.wall_ns);
            work[system][step] = static_cast<double>(times.work_ns);
        }
    }

    for (u32 system = 0; system < system_count; ++system) {
        const std::string name = crowd::Simulation::system_names[system];
        state.set_field(name + "_wall_median_ns", median_of(wall[system]));
        state.set_field(name + "_work_median_ns", median_of(work[system]));
    }
    state.set_samples(std::move(samples), 1);
    std::vector<u64> masks;
    for (u32 worker = 0; worker < jobs.worker_count(); ++worker) {
        masks.push_back(jobs.worker_mask(worker));
    }
    state.set_worker_masks(std::move(masks));
}
