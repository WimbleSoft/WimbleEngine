#include "bench.h"
#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/jobs/job_system.h"

#include <algorithm>
#include <execution>
#include <thread>
#include <utility>
#include <vector>

#include <emmintrin.h>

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

// Kuyruk taşarsa ölçülen şey gönderme değil, düz fonksiyon çağrısı olurdu.
void finish_job_bench(bench::State& state, const JobSystem& system) {
    WIMBLE_CHECK(inline_jobs(system) == 0, "jobs ran inline");
    state.set_worker_masks(masks_of(system));
}

double median_of(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    return (values[(values.size() - 1) / 2] + values[values.size() / 2]) / 2;
}

} // namespace

// --- Boş iş ---

// İş başına gönderme, çalıştırma ve bitirme.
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

// Yalnızca gönderme süresi, her örnekten önce diğer bütün worker'lar uyur.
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
        // Durum uyku çağrısından hemen önce yazılır, çekirdeğin thread'i gerçekten uyutmasına süre tanınır.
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

// Öğe başına, tane 1.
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

// Temel: thread başına oluşturma ve bekleme.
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

// Temel: jobs_parallel_for ile aynı gövde. Worker sayısı 0: thread'leri Windows'un kendi havuzu seçer.
WIMBLE_BENCHMARK(jobs_baseline_std_for_each_par, {.count = 1'000, .workers = 0}) {
    std::vector<u32> values(state.count());
    state.measure(state.count(), [&] {
        std::for_each(std::execution::par, values.begin(), values.end(), [](u32& value) { ++value; });
    });
    bench::keep(values[0]);
}

// --- Ölçekleme ---

namespace {

constexpr usize scaling_chunks = 4096;

// Yazmaçlardan çıkmayan çarpma ve toplama. On iki bağımsız zincir gecikmeyi örter, sınır işlem hacmidir.
float spin_simd(u32 iterations, float seed) {
    const __m128 scale = _mm_set1_ps(0.999f);
    const __m128 offset = _mm_set1_ps(0.001f);
    __m128 a = _mm_set1_ps(seed);
    __m128 b = _mm_set1_ps(seed + 1.0f);
    __m128 c = _mm_set1_ps(seed + 2.0f);
    __m128 d = _mm_set1_ps(seed + 3.0f);
    __m128 e = _mm_set1_ps(seed + 4.0f);
    __m128 f = _mm_set1_ps(seed + 5.0f);
    __m128 g = _mm_set1_ps(seed + 6.0f);
    __m128 h = _mm_set1_ps(seed + 7.0f);
    __m128 i = _mm_set1_ps(seed + 8.0f);
    __m128 j = _mm_set1_ps(seed + 9.0f);
    __m128 k = _mm_set1_ps(seed + 10.0f);
    __m128 l = _mm_set1_ps(seed + 11.0f);
    for (u32 turn = 0; turn < iterations; ++turn) {
        a = _mm_add_ps(_mm_mul_ps(a, scale), offset);
        b = _mm_add_ps(_mm_mul_ps(b, scale), offset);
        c = _mm_add_ps(_mm_mul_ps(c, scale), offset);
        d = _mm_add_ps(_mm_mul_ps(d, scale), offset);
        e = _mm_add_ps(_mm_mul_ps(e, scale), offset);
        f = _mm_add_ps(_mm_mul_ps(f, scale), offset);
        g = _mm_add_ps(_mm_mul_ps(g, scale), offset);
        h = _mm_add_ps(_mm_mul_ps(h, scale), offset);
        i = _mm_add_ps(_mm_mul_ps(i, scale), offset);
        j = _mm_add_ps(_mm_mul_ps(j, scale), offset);
        k = _mm_add_ps(_mm_mul_ps(k, scale), offset);
        l = _mm_add_ps(_mm_mul_ps(l, scale), offset);
    }
    const __m128 ab = _mm_add_ps(_mm_add_ps(a, b), _mm_add_ps(c, d));
    const __m128 cd = _mm_add_ps(_mm_add_ps(e, f), _mm_add_ps(g, h));
    const __m128 ef = _mm_add_ps(_mm_add_ps(i, j), _mm_add_ps(k, l));
    return _mm_cvtss_f32(_mm_add_ps(_mm_add_ps(ab, cd), ef));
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

// Parça başına süre. Verim T1 / (n * Tn), ortancalarla. T1 her satırda yeniden ve aynı bağlama kuralıyla ölçülür.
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
