#pragma once

#include "wimble/core/platform.h"
#include "wimble/core/types.h"

#include <algorithm>
#include <atomic>
#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

namespace wimble::bench {

struct Params {
    u64 count = 0; // item count, not written when 0
    u32 workers = 1;
};

struct Field {
    std::string name;
    double value;
};

struct Result {
    std::string name;
    Params params;
    u64 operations_per_sample = 0;
    usize sample_count = 0;
    // Nanoseconds per operation.
    double median_ns = 0;
    double min_ns = 0;
    double p99_ns = 0;
    std::vector<Field> fields;
    std::vector<u64> worker_masks;
};

// One run of a benchmark with one set of parameters. The body calls measure or set_samples exactly once.
class State {
public:
    State(const char* name, const Params& params);

    [[nodiscard]] u64 count() const { return result_.params.count; }
    [[nodiscard]] u32 workers() const { return result_.params.workers; }

    // body() does `operations` operations per call. Warms up, brings one sample to about 1 ms, repeats.
    template <class Body>
    void measure(u64 operations, Body&& body) {
        constexpr double warmup_ns = 50e6;
        constexpr double sample_ns = 1e6;
        constexpr double total_ns = 1e9;

        u64 calls = 0;
        double elapsed = 0;
        const u64 warmup_start = platform::now_ns();
        do {
            body();
            ++calls;
            elapsed = static_cast<double>(platform::now_ns() - warmup_start);
        } while (elapsed < warmup_ns);

        const double call_ns = elapsed / static_cast<double>(calls);
        const u64 repeats = std::max<u64>(1, static_cast<u64>(sample_ns / call_ns));
        const double samples_that_fit = total_ns / (call_ns * static_cast<double>(repeats));
        const usize sample_count = static_cast<usize>(std::clamp(samples_that_fit, 10.0, 500.0));

        std::vector<double> samples(sample_count);
        for (double& sample : samples) {
            const u64 start = platform::now_ns();
            for (u64 i = 0; i < repeats; ++i) {
                body();
            }
            sample = static_cast<double>(platform::now_ns() - start);
        }
        set_samples(std::move(samples), operations * repeats);
    }

    // For code that measures its own time, for example times per frame. Warming up is the caller's job.
    void set_samples(std::vector<double> sample_ns, u64 operations_per_sample);

    // An extra numeric field, for example wakes per job.
    void set_field(std::string name, double value);
    // When not given, the process mask is written for single worker measurements.
    void set_worker_masks(std::vector<u64> masks);

    [[nodiscard]] const Result& result() const { return result_; }

private:
    Result result_;
};

using BenchFunction = void (*)(State& state);

struct Registration {
    Registration(const char* bench_name, BenchFunction bench_function, std::initializer_list<Params> bench_params);

    const char* name;
    BenchFunction function;
    std::vector<Params> params;
    const Registration* next;
};

// Sorted by name.
[[nodiscard]] std::vector<const Registration*> registrations();

struct Environment {
    std::string preset;
    std::string machine;
    std::string compiler;
    std::string commit;
    platform::CpuTopology topology;
};

void print_environment(const Environment& environment);
void print_result(const Result& result);
[[nodiscard]] bool write_json(const char* path, const Environment& environment, const std::vector<Result>& results);

inline const void* volatile g_kept_address = nullptr;

// Forces the value into memory, so the computation behind it cannot be removed.
template <class T>
void keep(const T& value) {
    g_kept_address = &value;
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

} // namespace wimble::bench

// WIMBLE_BENCHMARK(name, {.count = 1000}, {.count = 1000, .workers = 8}) { state.measure(...); }
#define WIMBLE_BENCHMARK(name, ...)                                                            \
    static void name(::wimble::bench::State& state);                                           \
    static const ::wimble::bench::Registration name##_registration{#name, name, {__VA_ARGS__}}; \
    static void name(::wimble::bench::State& state)
