#include "support/heap_counter.h"
#include "support/test.h"
#include "wimble/core/log.h"
#include "wimble/core/platform.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

namespace wimble::test {

namespace {

// The entries are added in static initialization, so all of this must be set up at compile time.
constinit const Registration* g_registrations = nullptr;
constinit std::atomic<u64> g_progress{0};
constinit std::atomic<u64> g_watchdog_limit_ns{30'000'000'000};
constinit std::atomic<const char*> g_current_case{"(none)"};
constinit std::atomic<bool> g_watchdog_stop{false};
constinit std::atomic<bool> g_child_running{false};
const char* g_program = "";

struct ReportEntry {
    WatchdogReport report;
    const void* context;
};
std::mutex g_reports_mutex;
std::vector<ReportEntry> g_reports;

void watchdog() {
    u64 seen = g_progress.load(std::memory_order_relaxed);
    u64 seen_at = platform::now_ns();
    while (!g_watchdog_stop.load(std::memory_order_acquire)) {
        // The wait of platform is not used: if the tested code were broken the watchdog would sleep forever too.
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        // The child has its own watchdog, no time is counted here.
        if (g_child_running.load(std::memory_order_relaxed)) {
            progress();
        }
        const u64 value = g_progress.load(std::memory_order_relaxed);
        const u64 now = platform::now_ns();
        if (value != seen) {
            seen = value;
            seen_at = now;
        } else if (now - seen_at > g_watchdog_limit_ns.load(std::memory_order_relaxed)) {
            log_error("watchdog: no progress for %llu ms, case=%s progress=%llu", (now - seen_at) / 1'000'000,
                      g_current_case.load(std::memory_order_relaxed), value);
            // The line above must be visible even if the report is cut short.
            std::fflush(nullptr);
            {
                const std::lock_guard<std::mutex> lock(g_reports_mutex);
                for (const ReportEntry& entry : g_reports) {
                    entry.report(entry.context);
                }
            }
            std::fflush(nullptr);
            platform::terminate_process(3);
        }
    }
}

void run_case(const Registration& registration) {
    g_current_case.store(registration.name, std::memory_order_relaxed);
    progress();
    registration.function();
}

std::vector<const Registration*> collect(CaseKind kind) {
    std::vector<const Registration*> cases;
    for (const Registration* it = g_registrations; it != nullptr; it = it->next) {
        if (it->kind == kind) {
            cases.push_back(it);
        }
    }
    // The order of static initialization between files is undefined, so they are sorted by name.
    std::sort(cases.begin(), cases.end(), [](const Registration* a, const Registration* b) {
        return std::strcmp(a->name, b->name) < 0;
    });
    return cases;
}

std::string temporary_path() {
    char path[L_tmpnam];
    if (std::tmpnam(path) == nullptr) {
        fail(__FILE__, __LINE__, "tmpnam failed");
    }
    return path;
}

std::string read_and_remove(const std::string& path) {
    std::string text;
    if (std::FILE* const file = std::fopen(path.c_str(), "rb")) {
        char buffer[4096];
        for (usize count = std::fread(buffer, 1, sizeof(buffer), file); count != 0;
             count = std::fread(buffer, 1, sizeof(buffer), file)) {
            text.append(buffer, count);
        }
        std::fclose(file);
        std::remove(path.c_str());
    }
    return text;
}

int run_child_case(const char* name) {
    for (const Registration* const it : collect(CaseKind::child)) {
        if (std::strcmp(it->name, name) == 0) {
            run_case(*it);
            return 0;
        }
    }
    log_error("unknown child case: %s", name);
    return 2;
}

int run_tests(const std::vector<const Registration*>& tests, unsigned long repeat) {
    for (unsigned long turn = 0; turn < repeat; ++turn) {
        for (const Registration* const it : tests) {
            // If the test crashes the process its name must be visible.
            std::printf("[ .. ] %s\n", it->name);
            std::fflush(stdout);
            const u64 start = platform::now_ns();
            run_case(*it);
            std::printf("[ ok ] %s (%.1f ms)\n", it->name, static_cast<double>(platform::now_ns() - start) / 1e6);
        }
    }
    std::printf("%zu tests passed, %lu round(s)\n", tests.size(), repeat);
    return 0;
}

int usage() {
    log_error("usage: wimble_tests [--filter name] [--list] [--repeat n]");
    return 2;
}

int run(int argc, char** argv) {
    const char* filter = "";
    const char* child = nullptr;
    bool list = false;
    unsigned long repeat = 1;
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument = argv[i];
        const bool has_value = i + 1 < argc;
        if (argument == "--list") {
            list = true;
        } else if (argument == "--filter" && has_value) {
            filter = argv[++i];
        } else if (argument == "--child" && has_value) {
            child = argv[++i];
        } else if (argument == "--repeat" && has_value) {
            repeat = std::strtoul(argv[++i], nullptr, 10);
            if (repeat == 0) {
                return usage();
            }
        } else {
            return usage();
        }
    }

    std::vector<const Registration*> tests = collect(CaseKind::test);
    std::erase_if(tests, [&](const Registration* it) { return std::strstr(it->name, filter) == nullptr; });
    if (list) {
        for (const Registration* const it : tests) {
            std::printf("%s\n", it->name);
        }
        return 0;
    }
    if (child == nullptr && tests.empty()) {
        log_error("no test matches '%s'", filter);
        return 1;
    }

    std::thread watchdog_thread(watchdog);
    const int result = child != nullptr ? run_child_case(child) : run_tests(tests, repeat);
    g_watchdog_stop.store(true, std::memory_order_release);
    watchdog_thread.join();
    return result;
}

} // namespace

Registration::Registration(const char* case_name, TestFunction case_function, CaseKind case_kind)
    : name(case_name), function(case_function), kind(case_kind), next(g_registrations) {
    g_registrations = this;
}

void progress() {
    g_progress.fetch_add(1, std::memory_order_relaxed);
}

void set_watchdog_limit(u64 limit_ns) {
    g_watchdog_limit_ns.store(limit_ns, std::memory_order_relaxed);
}

void add_watchdog_report(WatchdogReport report, const void* context) {
    const std::lock_guard<std::mutex> lock(g_reports_mutex);
    g_reports.push_back({report, context});
}

void remove_watchdog_report(const void* context) {
    const std::lock_guard<std::mutex> lock(g_reports_mutex);
    std::erase_if(g_reports, [context](const ReportEntry& entry) { return entry.context == context; });
}

void fail(const char* file, int line, const std::string& message) {
    log_error("[FAIL] %s\n  at %s:%d\n  %s", g_current_case.load(std::memory_order_relaxed), file, line,
              message.c_str());
    std::fflush(nullptr);
    platform::terminate_process(1);
}

ChildResult run_child(const char* name, u64 affinity_mask) {
    const std::string output_path = temporary_path();
    const std::string error_path = temporary_path();

    // cmd /c drops the first and last quote, so the whole command is quoted once more.
    std::string command = "\"";
    if (affinity_mask != 0) {
        char prefix[64];
        std::snprintf(prefix, sizeof(prefix), "start \"\" /b /wait /affinity %llX ", affinity_mask);
        command += prefix;
    }
    command += "\"" + std::string(g_program) + "\" --child " + name;
    command += " >\"" + output_path + "\" 2>\"" + error_path + "\"";
    if (affinity_mask != 0) {
        // start writes the exit code only to errorlevel, cmd itself would return 0.
        command += " & call exit %^errorlevel%";
    }
    command += "\"";

    std::fflush(nullptr);
    progress();
    g_child_running.store(true, std::memory_order_relaxed);
    const int exit_code = std::system(command.c_str());
    progress();
    g_child_running.store(false, std::memory_order_relaxed);
    return {exit_code, read_and_remove(output_path), read_and_remove(error_path)};
}

void require_child_stops(const char* name, std::string_view text) {
    const ChildResult result = run_child(name);
    if (result.exit_code != 3 || result.error.find(text) == std::string::npos) {
        fail(__FILE__, __LINE__,
             std::string(name) + " should exit with 3 and print \"" + std::string(text) + "\"\n  exit code: " +
                 std::to_string(result.exit_code) + "\n  stderr: " + result.error);
    }
}

} // namespace wimble::test

int main(int argc, char** argv) {
    wimble::test::configure_crt();
    wimble::test::g_program = argv[0];
    return wimble::test::run(argc, argv);
}
