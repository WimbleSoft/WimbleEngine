#include "bench.h"
#include "crowd_comparison.h"
#include "physics_comparison.h"
#include "support/heap_counter.h"
#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/log.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>

using namespace wimble;

namespace {

std::string environment_variable(const char* name) {
    const char* const value = std::getenv(name);
    return value != nullptr && value[0] != '\0' ? value : "unknown";
}

} // namespace

int main(int argc, char** argv) {
    test::configure_crt();

    const std::string_view mode = argc > 1 ? argv[1] : "";
    if (mode == "--crowd") {
        return bench::run_crowd(argc - 2, argv + 2);
    }
    if (mode == "--crowd-compare" && argc == 4) {
        return bench::compare_crowd_states(argv[2], argv[3]);
    }
    if (mode == "--physics-scenes" && argc == 3) {
        return bench::write_physics_scenes(argv[2]);
    }
    if (mode == "--physics-run") {
        return bench::run_physics(argc - 2, argv + 2);
    }

    const char* filter = "";
    const char* json_path = nullptr;
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument = argv[i];
        const bool has_value = i + 1 < argc;
        if (argument == "--filter" && has_value) {
            filter = argv[++i];
        } else if (argument == "--json" && has_value) {
            json_path = argv[++i];
        } else {
            log_error("usage: wimble_bench [--filter name] [--json file]\n"
                      "       wimble_bench --crowd --agents N --threads T --out <json> --state <bin> [--pace 60]\n"
                      "       wimble_bench --crowd-compare <a.bin> <b.bin>\n"
                      "       wimble_bench --physics-scenes <folder>\n"
                      "       wimble_bench --physics-run --scene <file> --threads T --substeps 2|4|6|8 --out <record> "
                      "[--spread 1] [--pace 60]");
            return 2;
        }
    }

    const bench::Environment environment{
        .preset = WIMBLE_PRESET_NAME,
        .machine = environment_variable("PROCESSOR_IDENTIFIER"),
        .compiler = WIMBLE_COMPILER,
        .commit = environment_variable("WIMBLE_COMMIT"),
        .topology = platform::query_cpu_topology(),
    };
    if (environment.preset != "release") {
        std::printf("WARNING: preset is not release, these numbers say nothing about performance\n");
    }
    bench::print_environment(environment);

    std::vector<bench::Result> results;
    for (const bench::Registration* const it : bench::registrations()) {
        if (std::strstr(it->name, filter) == nullptr) {
            continue;
        }
        for (const bench::Params& params : it->params) {
            bench::State state(it->name, params);
            it->function(state);
            bench::Result result = state.result();
            WIMBLE_CHECK(result.sample_count != 0, "%s reported no samples", it->name);
            if (result.worker_masks.empty() && params.workers == 1) {
                result.worker_masks.push_back(environment.topology.process_mask);
            }
            bench::print_result(result);
            results.push_back(std::move(result));
        }
    }
    if (results.empty()) {
        log_error("no benchmark matches '%s'", filter);
        return 1;
    }
    if (json_path != nullptr && !bench::write_json(json_path, environment, results)) {
        log_error("cannot write %s", json_path);
        return 1;
    }
    return 0;
}
