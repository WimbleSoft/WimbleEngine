#include "bench.h"
#include "simd.h"
#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/jobs/job_system.h"

#include <algorithm>
#include <execution>
#include <thread>
#include <utility>
#include <vector>

using namespace wimble;

namespace {

std::vector<u64> masks_of(const JobSystem& system) {
    std::vector<u64> masks;
    for (u32 i = 0; i < system.worker_count(); ++i) {
        masks.push_back(system.worker_mask(i));
    }
    return masks;
}

u64 inline_jobs(const JobSystem& system) {
    u64 total = 0;
    for (u32 i = 0; i < system.worker_count(); ++i) {
        total += system.snapshot(i).stats.executed_inline;
    }
    return total;
}

// If the queue overflowed, the thing measured would be a plain function call, not submission.
void finish_job_bench(bench::State& state, const JobSystem& system) {
    WIMBLE_CHECK(inline_jobs(system) == 0, "jobs ran inline");
    state.set_worker_masks(masks_of(system));
}

double median_of(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    return (values[(values.size() - 1) / 2] + values[values.size() / 2]) / 2;
}

} // namespace

// --- Empty job ---

// Submitting, running and finishing, per job.
WIMBLE_BENCHMARK(jobs_empty_batch, {.count = 1'000}, {.count = 1'000, .workers = 8}, {.count = 1'000, .workers = 32}) {
    JobSystem system;
    system.init({.worker_count = state.workers()});
    const u64 count = state.count();
    state.measure(count, [&] {
        JobCounter counter;
        for (u64 i = 0; i < count; ++i) {
            system.submit(&counter, [](u32) {});
        }
        system.wait(counter);
    });
    finish_job_bench(state, system);
}

WIMBLE_BENCHMARK(jobs_empty_submit_and_wait, {}, {.workers = 8}, {.workers = 32}) {
    JobSystem system;
    system.init({.worker_count = state.workers()});
    state.measure(1, [&] {
        JobCounter counter;
        system.submit(&counter, [](u32) {});
        system.wait(counter);
    });
    finish_job_bench(state, system);
}

// Submission time only, all other workers go to sleep before each sample.
WIMBLE_BENCHMARK(jobs_submit_while_others_sleep, {.count = 1, .workers = 8}, {.count = 100, .workers = 8},
                 {.count = 1, .workers = 32}, {.count = 100, .workers = 32}) {
    constexpr usize warmup = 20;
    constexpr usize sample_count = 500;
    JobSystem system;
    system.init({.worker_count = state.workers()});
    const u64 count = state.count();
    std::vector<double> samples;
    u64 wakes = 0;
    for (usize sample = 0; sample < warmup + sample_count; ++sample) {
        for (u32 i = 1; i < system.worker_count(); ++i) {
            while (system.snapshot(i).state != WorkerState::sleeping) {
                cpu_relax();
            }
        }
        // The state is written right before the sleep call, this gives the kernel time to really put the thread to
        // sleep.
        const u64 settled = platform::now_ns() + 50'000;
        while (platform::now_ns() < settled) {
            cpu_relax();
        }

        JobCounter counter;
        const u64 wakes_before = system.snapshot(0).stats.wakes;
        const u64 start = platform::now_ns();
        for (u64 i = 0; i < count; ++i) {
            system.submit(&counter, [](u32) {});
        }
        const u64 elapsed = platform::now_ns() - start;
        const u64 wakes_after = system.snapshot(0).stats.wakes;
        system.wait(counter);
        if (sample >= warmup) {
            samples.push_back(static_cast<double>(elapsed));
            wakes += wakes_after - wakes_before;
        }
    }
    state.set_samples(std::move(samples), count);
    state.set_field("wakes_per_job", static_cast<double>(wakes) / static_cast<double>(sample_count * count));
    finish_job_bench(state, system);
}

// Per item, grain 1.
WIMBLE_BENCHMARK(jobs_parallel_for, {.count = 1'000}, {.count = 1'000, .workers = 8},
                 {.count = 1'000, .workers = 32}) {
    JobSystem system;
    system.init({.worker_count = state.workers()});
    std::vector<u32> values(state.count());
    u32* const out = values.data();
    state.measure(state.count(), [&] {
        system.parallel_for(values.size(), 1, [out](usize begin, usize, u32) { ++out[begin]; });
    });
    bench::keep(*out);
    finish_job_bench(state, system);
}

// Baseline: creating and waiting, per thread.
WIMBLE_BENCHMARK(jobs_baseline_std_thread, {.count = 1}, {.count = 31}) {
    const u64 count = state.count();
    std::vector<std::thread> threads;
    threads.reserve(count);
    state.measure(count, [&] {
        for (u64 i = 0; i < count; ++i) {
            threads.emplace_back([] {});
        }
        for (std::thread& thread : threads) {
            thread.join();
        }
        threads.clear();
    });
}

// Baseline: the same body as jobs_parallel_for. Worker count 0: Windows's own pool picks the threads.
WIMBLE_BENCHMARK(jobs_baseline_std_for_each_par, {.count = 1'000, .workers = 0}) {
    std::vector<u32> values(state.count());
    state.measure(state.count(), [&] {
        std::for_each(std::execution::par, values.begin(), values.end(), [](u32& value) { ++value; });
    });
    bench::keep(values[0]);
}

// --- Scaling ---

namespace {

constexpr usize scaling_chunks = 4096;

// Multiply and add that never leaves the registers. Twelve independent chains cover the latency, so throughput is the
// limit.
float spin_simd(u32 iterations, float seed) {
    using namespace wimble::bench;
    const Float4 scale = splat4(0.999f);
    const Float4 offset = splat4(0.001f);
    Float4 a = splat4(seed);
    Float4 b = splat4(seed + 1.0f);
    Float4 c = splat4(seed + 2.0f);
    Float4 d = splat4(seed + 3.0f);
    Float4 e = splat4(seed + 4.0f);
    Float4 f = splat4(seed + 5.0f);
    Float4 g = splat4(seed + 6.0f);
    Float4 h = splat4(seed + 7.0f);
    Float4 i = splat4(seed + 8.0f);
    Float4 j = splat4(seed + 9.0f);
    Float4 k = splat4(seed + 10.0f);
    Float4 l = splat4(seed + 11.0f);
    for (u32 turn = 0; turn < iterations; ++turn) {
        a = add4(mul4(a, scale), offset);
        b = add4(mul4(b, scale), offset);
        c = add4(mul4(c, scale), offset);
        d = add4(mul4(d, scale), offset);
        e = add4(mul4(e, scale), offset);
        f = add4(mul4(f, scale), offset);
        g = add4(mul4(g, scale), offset);
        h = add4(mul4(h, scale), offset);
        i = add4(mul4(i, scale), offset);
        j = add4(mul4(j, scale), offset);
        k = add4(mul4(k, scale), offset);
        l = add4(mul4(l, scale), offset);
    }
    const Float4 ab = add4(add4(a, b), add4(c, d));
    const Float4 cd = add4(add4(e, f), add4(g, h));
    const Float4 ef = add4(add4(i, j), add4(k, l));
    return first4(add4(add4(ab, cd), ef));
}

struct alignas(64) WorkerSum {
    float value = 0;
};

std::vector<double> measure_scaling(JobSystem& system, usize warmup, usize sample_count) {
    std::vector<WorkerSum> sums(system.worker_count());
    WorkerSum* const out = sums.data();
    std::vector<double> samples;
    for (usize sample = 0; sample < warmup + sample_count; ++sample) {
        const u64 start = platform::now_ns();
        system.parallel_for(scaling_chunks, 1, [out](usize begin, usize, u32 worker) {
            out[worker].value += spin_simd(4000, static_cast<float>(begin));
        });
        const u64 elapsed = platform::now_ns() - start;
        if (sample >= warmup) {
            samples.push_back(static_cast<double>(elapsed));
        }
    }
    bench::keep(*out);
    return samples;
}

} // namespace

// Time per part. Efficiency is T1 / (n * Tn), from the medians. T1 is measured again on every line and with the same
// pinning rule.
WIMBLE_BENCHMARK(jobs_scaling, {.count = scaling_chunks, .workers = 2}, {.count = scaling_chunks, .workers = 4},
                 {.count = scaling_chunks, .workers = 8}, {.count = scaling_chunks, .workers = 16},
                 {.count = scaling_chunks, .workers = 32}) {
    double single = 0;
    {
        JobSystem system;
        system.init({.worker_count = 1});
        single = median_of(measure_scaling(system, 3, 30));
    }
    JobSystem system;
    system.init({.worker_count = state.workers()});
    std::vector<double> samples = measure_scaling(system, 20, 200);
    const double parallel = median_of(samples);
    state.set_samples(std::move(samples), scaling_chunks);
    state.set_field("efficiency", single / (static_cast<double>(state.workers()) * parallel));
    state.set_field("single_worker_ns", single / static_cast<double>(scaling_chunks));
    finish_job_bench(state, system);
}
