#include "bench.h"

#include "wimble/core/assert.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace wimble::bench {

namespace {

constinit const Registration* g_registrations = nullptr;

std::string hex(u64 value) {
    char text[32];
    std::snprintf(text, sizeof(text), "0x%llX", value);
    return text;
}

std::string json_string(const std::string& value) {
    std::string text = "\"";
    for (const char c : value) {
        if (c == '"' || c == '\\') {
            text += '\\';
            text += c;
        } else if (static_cast<unsigned char>(c) < 0x20) {
            char escaped[8];
            std::snprintf(escaped, sizeof(escaped), "\\u%04x", static_cast<unsigned>(c));
            text += escaped;
        } else {
            text += c;
        }
    }
    text += '"';
    return text;
}

std::string json_number(double value) {
    // JSON'da NaN ve sonsuz yok.
    if (!std::isfinite(value)) {
        return "null";
    }
    char text[64];
    std::snprintf(text, sizeof(text), "%.6g", value);
    return text;
}

std::string json_masks(const std::vector<u64>& masks) {
    std::string text = "[";
    for (usize i = 0; i < masks.size(); ++i) {
        text += (i == 0 ? "" : ", ") + json_string(hex(masks[i]));
    }
    return text + "]";
}

std::string json_result(const Result& result) {
    std::string text = "    {\"name\": " + json_string(result.name);
    text += ", \"count\": " + std::to_string(result.params.count);
    text += ", \"workers\": " + std::to_string(result.params.workers);
    text += ", \"worker_masks\": " + json_masks(result.worker_masks);
    text += ", \"samples\": " + std::to_string(result.sample_count);
    text += ", \"operations_per_sample\": " + std::to_string(result.operations_per_sample);
    text += ", \"median_ns\": " + json_number(result.median_ns);
    text += ", \"min_ns\": " + json_number(result.min_ns);
    text += ", \"p99_ns\": " + json_number(result.p99_ns);
    text += ", \"fields\": {";
    for (usize i = 0; i < result.fields.size(); ++i) {
        text += (i == 0 ? "" : ", ") + json_string(result.fields[i].name) + ": " + json_number(result.fields[i].value);
    }
    return text + "}}";
}

} // namespace

State::State(const char* name, const Params& params) {
    result_.name = name;
    result_.params = params;
}

void State::set_samples(std::vector<double> sample_ns, u64 operations_per_sample) {
    WIMBLE_CHECK(!sample_ns.empty() && operations_per_sample != 0);
    WIMBLE_CHECK(result_.sample_count == 0, "%s reported samples twice", result_.name.c_str());
    std::sort(sample_ns.begin(), sample_ns.end());
    const usize total = sample_ns.size();
    const double operations = static_cast<double>(operations_per_sample);
    const usize p99_rank = (total * 99 + 99) / 100; // yukarı yuvarlanmış sıra, 1'den başlar

    result_.operations_per_sample = operations_per_sample;
    result_.sample_count = total;
    result_.median_ns = (sample_ns[(total - 1) / 2] + sample_ns[total / 2]) / 2 / operations;
    result_.min_ns = sample_ns.front() / operations;
    result_.p99_ns = sample_ns[p99_rank - 1] / operations;
}

void State::set_field(std::string name, double value) {
    result_.fields.push_back({std::move(name), value});
}

void State::set_worker_masks(std::vector<u64> masks) {
    result_.worker_masks = std::move(masks);
}

Registration::Registration(const char* bench_name, BenchFunction bench_function,
                           std::initializer_list<Params> bench_params)
    : name(bench_name), function(bench_function), params(bench_params), next(g_registrations) {
    if (params.empty()) {
        params.push_back({});
    }
    g_registrations = this;
}

std::vector<const Registration*> registrations() {
    std::vector<const Registration*> all;
    for (const Registration* it = g_registrations; it != nullptr; it = it->next) {
        all.push_back(it);
    }
    std::sort(all.begin(), all.end(), [](const Registration* a, const Registration* b) {
        return std::strcmp(a->name, b->name) < 0;
    });
    return all;
}

void print_environment(const Environment& environment) {
    const platform::CpuTopology& topology = environment.topology;
    std::printf("preset:       %s\n", environment.preset.c_str());
    std::printf("machine:      %s\n", environment.machine.c_str());
    std::printf("compiler:     %s\n", environment.compiler.c_str());
    std::printf("commit:       %s\n", environment.commit.c_str());
    std::printf("process mask: %s (%u cores, %u logical)\n", hex(topology.process_mask).c_str(), topology.core_count,
                topology.logical_count);
    for (u32 i = 0; i < topology.group_count; ++i) {
        const platform::CacheGroup& group = topology.groups[i];
        std::printf("L3 group %u:   %s (%u cores, %llu MB)\n", i, hex(group.logical_mask).c_str(), group.core_count,
                    group.l3_bytes / mib);
    }
    std::printf("\n%-40s %10s %7s %12s %12s %12s %7s\n", "benchmark", "count", "workers", "median ns", "min ns",
                "p99 ns", "samples");
}

void print_result(const Result& result) {
    std::printf("%-40s %10llu %7u %12.2f %12.2f %12.2f %7zu\n", result.name.c_str(), result.params.count,
                result.params.workers, result.median_ns, result.min_ns, result.p99_ns, result.sample_count);
    for (const Field& field : result.fields) {
        std::printf("    %s = %.6g\n", field.name.c_str(), field.value);
    }
    std::string masks;
    for (const u64 mask : result.worker_masks) {
        masks += " " + hex(mask);
    }
    std::printf("    worker masks:%s\n", masks.empty() ? " not reported" : masks.c_str());
    std::fflush(stdout);
}

bool write_json(const char* path, const Environment& environment, const std::vector<Result>& results) {
    const platform::CpuTopology& topology = environment.topology;
    std::string text = "{\n";
    text += "  \"preset\": " + json_string(environment.preset) + ",\n";
    text += "  \"machine\": " + json_string(environment.machine) + ",\n";
    text += "  \"compiler\": " + json_string(environment.compiler) + ",\n";
    text += "  \"commit\": " + json_string(environment.commit) + ",\n";
    text += "  \"process_mask\": " + json_string(hex(topology.process_mask)) + ",\n";
    text += "  \"physical_cores\": " + std::to_string(topology.core_count) + ",\n";
    text += "  \"logical_cores\": " + std::to_string(topology.logical_count) + ",\n";
    text += "  \"results\": [\n";
    for (usize i = 0; i < results.size(); ++i) {
        text += json_result(results[i]) + (i + 1 < results.size() ? ",\n" : "\n");
    }
    text += "  ]\n}\n";

    std::FILE* const file = std::fopen(path, "wb");
    if (file == nullptr) {
        return false;
    }
    const bool written = std::fwrite(text.data(), 1, text.size(), file) == text.size();
    return std::fclose(file) == 0 && written;
}

} // namespace wimble::bench
