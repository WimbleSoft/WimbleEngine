#include "crowd/simulation.h"
#include "viewer/crowd_scene.h"
#include "viewer/physics_scene.h"
#include "viewer/scene.h"
#include "viewer/triangle_scene.h"
#include "wimble/core/file.h"
#include "wimble/core/log.h"
#include "wimble/core/platform.h"
#include "wimble/core/types.h"
#include "wimble/gpu/device.h"
#include "wimble/image/png.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"
#include "wimble/memory/budget.h"
#include "wimble/window/window.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace wimble {

namespace {

constexpr u64 step_ns = 1'000'000'000 / 60;
constexpr u64 warmup_frames = 60; // not written to the statistics
constexpr u64 title_period_ns = 1'000'000'000;
constexpr gpu::Color triangle_background{0.02f, 0.03f, 0.05f, 1.0f};

struct Options {
    gpu::Api api = gpu::Api::dx12;
    bool has_api = false;
    std::string_view scene;
    u32 agents = 10'000;
    u32 threads = 0; // all if 0
    u32 width = 1920;
    u32 height = 1080;
    u32 adapter = 0;
    bool vsync = true;
    u32 frames = 0; // 0 means until the window closes
    bool headless = false;
    const char* capture_path = nullptr;
    const char* stats_path = nullptr;
};

// strtoul is not used: it accepts a minus sign and wraps the number around.
bool parse_number(std::string_view text, u32 lowest, u32 highest, u32& result) {
    u64 value = 0;
    for (const char c : text) {
        if (c < '0' || c > '9') {
            return false;
        }
        value = value * 10 + static_cast<u64>(c - '0');
        if (value > highest) {
            return false;
        }
    }
    if (text.empty() || value < lowest) {
        return false;
    }
    result = static_cast<u32>(value);
    return true;
}

// The name of the next option must not be taken as the file name when a value is forgotten.
bool parse_path(const char* text, const char*& result) {
    const std::string_view value = text;
    result = text;
    return !value.empty() && !value.starts_with("--");
}

bool parse_value(std::string_view name, const char* text, Options& options) {
    const std::string_view value = text;
    if (name == "--api") {
        options.api = value == "vulkan" ? gpu::Api::vulkan : gpu::Api::dx12;
        options.has_api = value == "dx12" || value == "vulkan";
        return options.has_api;
    }
    if (name == "--scene") {
        options.scene = value;
        return value == "triangle" || value == "crowd" || value == "physics";
    }
    if (name == "--agents") {
        return parse_number(text, 1, crowd::Simulation::max_agents, options.agents);
    }
    if (name == "--threads") {
        return parse_number(text, 1, JobSystem::max_workers, options.threads);
    }
    if (name == "--width") {
        return parse_number(text, 1, 16384, options.width);
    }
    if (name == "--height") {
        return parse_number(text, 1, 16384, options.height);
    }
    if (name == "--adapter") {
        return parse_number(text, 0, 63, options.adapter);
    }
    if (name == "--vsync") {
        u32 vsync = 0;
        const bool ok = parse_number(text, 0, 1, vsync);
        options.vsync = vsync == 1;
        return ok;
    }
    if (name == "--frames") {
        return parse_number(text, 1, 10'000'000, options.frames);
    }
    if (name == "--capture") {
        return parse_path(text, options.capture_path);
    }
    if (name == "--stats") {
        return parse_path(text, options.stats_path);
    }
    return false;
}

bool parse_options(int argc, char** argv, Options& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string_view name = argv[i];
        if (name == "--headless") {
            options.headless = true;
        } else if (i + 1 == argc || !parse_value(name, argv[i + 1], options)) {
            log_error("bad argument: %s %s", argv[i], i + 1 == argc ? "" : argv[i + 1]);
            return false;
        } else {
            ++i;
        }
    }
    if (!options.has_api || options.scene.empty()) {
        log_error("--api and --scene are required");
        return false;
    }
    if (options.headless && options.frames == 0) {
        log_error("--headless needs --frames, there is no window to close");
        return false;
    }
    return true;
}

struct FrameTimes {
    u64 frame = 0;
    u64 simulate = 0;
    u64 upload = 0;
    u64 record = 0;
    u64 wait = 0;
};

// Arrays per frame. The warm-up frames are dropped here.
class Stats {
public:
    explicit Stats(usize frame_count) {
        for (std::vector<u64>* const series : {&frame_, &simulate_, &upload_, &record_, &wait_, &gpu_}) {
            series->reserve(frame_count);
        }
        reserved_ = frame_count;
    }

    void add_cpu(u64 frame, const FrameTimes& times) {
        if (frame <= warmup_frames) {
            return;
        }
        frame_.push_back(times.frame);
        simulate_.push_back(times.simulate);
        upload_.push_back(times.upload);
        record_.push_back(times.record);
        wait_.push_back(times.wait);
    }

    void add_gpu(const gpu::GpuTimings& timings) {
        if (timings.frame <= warmup_frames) {
            return;
        }
        for (u32 i = 0; i < timings.zone_count; ++i) {
            const gpu::GpuZone& zone = timings.zones[i];
            std::vector<u64>& values = zone_values(zone.name);
            // Frames without the zone are zero; if the same name repeats in a frame, the times are added up.
            values.resize(gpu_.size() + 1);
            values.back() += zone.ns;
        }
        gpu_.push_back(timings.total_ns);
    }

    // physics only in the physics scene, null in the others.
    [[nodiscard]] std::string to_json(const Options& options, const gpu::Device& device, WindowSize size,
                                      const viewer::PhysicsScene* physics) const {
        const gpu::AdapterInfo& info = device.info();
        const bool has_agents = options.scene == "crowd";
        const u32 threads = options.threads != 0 ? options.threads : platform::query_cpu_topology().logical_count;
        std::string text = "{\n";
        text += "  \"api\": " + quote(gpu::api_name(options.api)) + ",\n";
        text += "  \"adapter\": " + quote(info.name) + ",\n";
        text += "  \"driver\": " + quote(info.driver) + ",\n";
        text += "  \"width\": " + std::to_string(size.width) + ",\n";
        text += "  \"height\": " + std::to_string(size.height) + ",\n";
        text += "  \"scene\": " + quote(options.scene) + ",\n";
        text += "  \"agents\": " + std::to_string(has_agents ? options.agents : 0) + ",\n";
        text += "  \"threads\": " + std::to_string(threads) + ",\n";
        text += "  \"preset\": " + quote(WIMBLE_PRESET_NAME) + ",\n";
        text += "  \"validation_messages\": " + std::to_string(device.validation_message_count()) + ",\n";
        if (physics != nullptr) {
            // Times are from the last 60 steps, counts from the last step.
            const viewer::PhysicsScene::StepSummary summary = physics->step_summary();
            text += "  \"physics\": {\"step_average_ns\": " + std::to_string(summary.average_ns) +
                    ", \"step_worst_ns\": " + std::to_string(summary.worst_ns) +
                    ", \"moving_bodies\": " + std::to_string(summary.moving_bodies) +
                    ", \"manifolds\": " + std::to_string(summary.manifolds) + "},\n";
        }
        text += "  \"frame_ns\": " + list(frame_) + ",\n";
        text += "  \"simulate_ns\": " + list(simulate_) + ",\n";
        text += "  \"upload_ns\": " + list(upload_) + ",\n";
        text += "  \"record_ns\": " + list(record_) + ",\n";
        text += "  \"wait_ns\": " + list(wait_) + ",\n";
        text += "  \"gpu_ns\": " + list(gpu_) + ",\n";
        text += "  \"gpu_zones_ns\": {";
        for (usize i = 0; i < zones_.size(); ++i) {
            std::vector<u64> values = zones_[i].values;
            values.resize(gpu_.size());
            text += (i == 0 ? "\n    " : ",\n    ") + quote(zones_[i].name) + ": " + list(values);
        }
        text += zones_.empty() ? "}\n}\n" : "\n  }\n}\n";
        return text;
    }

private:
    struct Zone {
        const char* name;
        std::vector<u64> values;
    };

    std::vector<u64>& zone_values(const char* name) {
        for (Zone& zone : zones_) {
            if (std::strcmp(zone.name, name) == 0) {
                return zone.values;
            }
        }
        zones_.push_back({name, {}});
        zones_.back().values.reserve(reserved_);
        return zones_.back().values;
    }

    static std::string quote(std::string_view text) {
        std::string result = "\"";
        for (const char c : text) {
            if (c == '"' || c == '\\') {
                result += '\\';
            }
            result += c;
        }
        return result + "\"";
    }

    static std::string list(const std::vector<u64>& values) {
        std::string result = "[";
        for (usize i = 0; i < values.size(); ++i) {
            result += (i == 0 ? "" : ", ") + std::to_string(values[i]);
        }
        return result + "]";
    }

    usize reserved_ = 0;
    std::vector<u64> frame_;
    std::vector<u64> simulate_;
    std::vector<u64> upload_;
    std::vector<u64> record_;
    std::vector<u64> wait_;
    std::vector<u64> gpu_;
    std::vector<Zone> zones_;
};

// The one-second averages in the title.
class Title {
public:
    // physics only in the physics scene, null in the others.
    Title(const Options& options, const viewer::PhysicsScene* physics)
        : api_(gpu::api_name(options.api)), agents_(options.scene == "crowd" ? options.agents : 0),
          physics_(physics) {}

    void add_cpu(Window& window, const FrameTimes& times) {
        frame_ns_ += times.frame;
        wait_ns_ += times.wait;
        ++frames_;
        if (frame_ns_ < title_period_ns) {
            return;
        }
        char content[120];
        if (physics_ != nullptr) {
            const viewer::PhysicsScene::StepSummary summary = physics_->step_summary();
            std::snprintf(content, sizeof(content), "%u moving bodies | %u manifolds | step %.2f ms, worst %.2f ms",
                          summary.moving_bodies, summary.manifolds, static_cast<f64>(summary.average_ns) * 1e-6,
                          static_cast<f64>(summary.worst_ns) * 1e-6);
        } else {
            std::snprintf(content, sizeof(content), "%u agents", agents_);
        }
        char text[256];
        const f64 scale = 1e-6 / static_cast<f64>(frames_);
        const f64 gpu_scale = gpu_frames_ != 0 ? 1e-6 / static_cast<f64>(gpu_frames_) : 0.0;
        const u64 cpu_ns = frame_ns_ > wait_ns_ ? frame_ns_ - wait_ns_ : 0;
        std::snprintf(text, sizeof(text), "Wimble | %s | %s | frame %.2f ms | CPU %.2f ms | GPU %.2f ms", api_,
                      content, static_cast<f64>(frame_ns_) * scale, static_cast<f64>(cpu_ns) * scale,
                      static_cast<f64>(gpu_ns_) * gpu_scale);
        window.set_title(text);
        frame_ns_ = 0;
        wait_ns_ = 0;
        gpu_ns_ = 0;
        frames_ = 0;
        gpu_frames_ = 0;
    }

    void add_gpu(const gpu::GpuTimings& timings) {
        gpu_ns_ += timings.total_ns;
        ++gpu_frames_;
    }

private:
    const char* api_;
    u32 agents_;
    const viewer::PhysicsScene* physics_;
    u64 frame_ns_ = 0;
    u64 wait_ns_ = 0;
    u64 gpu_ns_ = 0;
    u32 frames_ = 0;
    u32 gpu_frames_ = 0;
};

// Divides the real time that passed into steps. The excess is dropped when it falls behind, otherwise the simulation
// could never catch up.
class StepClock {
public:
    explicit StepClock(u32 max_steps) : max_steps_(max_steps) {}

    [[nodiscard]] u32 steps(u64 now) {
        pending_ns_ += now - last_;
        last_ = now;
        const u64 due = pending_ns_ / step_ns;
        if (due > max_steps_) {
            pending_ns_ = 0;
            return max_steps_;
        }
        pending_ns_ -= due * step_ns;
        return static_cast<u32>(due);
    }

    // The time left over from the last steps call, as a fraction of a step, [0, 1).
    [[nodiscard]] f32 alpha() const { return static_cast<f32>(pending_ns_) / static_cast<f32>(step_ns); }

    void restart(u64 now) { last_ = now; }

private:
    u32 max_steps_;
    u64 last_ = platform::now_ns();
    u64 pending_ns_ = 0;
};

gpu::TextureHandle create_target(gpu::Device& device, WindowSize size, gpu::Color clear_color) {
    return device.create_texture({.width = size.width,
                                  .height = size.height,
                                  .format = gpu::Format::rgba8_srgb,
                                  .clear_color = clear_color,
                                  .name = "scene color"});
}

// If an image was requested, does the budget have room for the PNG right now? Logs if not.
bool capture_fits(const Options& options, WindowSize size) {
    if (options.capture_path == nullptr) {
        return true;
    }
    const usize bytes = png_file_bytes(size.width, size.height, PngFormat::rgba8);
    const MemoryUsage usage = memory_usage(MemoryTag::samples);
    const usize available = usage.limit - usage.current;
    // The arena spends the budget in commit steps.
    if (bytes == 0 || align_up(bytes, ArenaDesc{}.commit_step) > available) {
        log_error("--capture: %ux%u is too large, the image must fit in the %zu MB left in the memory budget",
                  size.width, size.height, available / mib);
        return false;
    }
    return true;
}

// target must still be in copy_source use from the last frame.
bool write_capture(gpu::Device& device, gpu::TextureHandle target, WindowSize size, const char* path) {
    const gpu::ReadbackLayout layout = gpu::readback_layout(size.width, size.height);
    const gpu::BufferHandle readback =
        device.create_buffer({.bytes = layout.bytes, .memory = gpu::BufferMemory::readback, .name = "capture"});
    Arena scratch;
    const usize file_bytes = png_file_bytes(size.width, size.height, PngFormat::rgba8);
    // The window may have been resized while running.
    if (!readback.valid() || file_bytes == 0 ||
        !scratch.init({.tag = MemoryTag::samples, .reserve_bytes = file_bytes})) {
        log_error("no memory for the capture");
        return false;
    }
    device.begin_frame();
    gpu::CommandList& list = device.begin_commands();
    list.copy_texture_to_buffer(readback, target);
    list.transition(readback, gpu::BufferUse::copy_dest, gpu::BufferUse::host_read);
    device.end_frame();
    device.wait_idle();
    return write_png(path,
                     {.pixels = device.readback_data(readback),
                      .width = size.width,
                      .height = size.height,
                      .row_bytes = layout.row_bytes,
                      .format = PngFormat::rgba8},
                     scratch);
}

// physics is the scene itself if it is the physics scene: the title and the statistics read the step timing from it.
int run(const Options& options, viewer::Scene& scene, usize upload_bytes, gpu::Color clear_color,
        const viewer::PhysicsScene* physics = nullptr) {
    enable_dpi_awareness();
    // Before the device: the window must close after it.
    Window window;
    WindowSize size{options.width, options.height};
    if (!options.headless) {
        if (!window.open({.title = "Wimble", .size = size})) {
            return 1;
        }
        size = window.size();
    }
    gpu::DeviceOwner device;
    if (!device.init({.api = options.api,
                      .adapter = options.adapter,
                      .upload_bytes = upload_bytes,
                      .window = window.native_handle(),
                      .window_width = size.width,
                      .window_height = size.height,
                      .vsync = options.vsync}) ||
        !scene.init(*device)) {
        return 1;
    }
    // The scene also took memory from the same budget after the check in main.
    if (!capture_fits(options, size)) {
        return 2;
    }
    if (!scene.resize(size.width, size.height)) {
        return 1;
    }
    gpu::TextureHandle target = create_target(*device, size, clear_color);
    if (!target.valid()) {
        return 1;
    }

    // In a run without a set length the arrays are still allocated up front, so they do not grow inside a frame.
    Stats stats(options.stats_path == nullptr ? 0 : options.frames != 0 ? options.frames : 1'000'000);
    Title title(options, physics);
    const auto add_gpu = [&](u64 frame) {
        if (const gpu::GpuTimings* const timings = device->gpu_timings(frame)) {
            title.add_gpu(*timings);
            if (options.stats_path != nullptr) {
                stats.add_gpu(*timings);
            }
        }
    };

    StepClock step_clock(scene.max_steps());
    u64 frame_start = platform::now_ns();
    while (options.frames == 0 || device->frame() < options.frames) {
        if (!options.headless) {
            const WindowEvents events = window.poll_events();
            if (events.close_requested || events.escape_pressed) {
                break;
            }
            if (window.minimized()) {
                window.wait_events();
                frame_start = platform::now_ns();
                step_clock.restart(frame_start);
                continue;
            }
            if (window.size() != size) {
                size = window.size();
                device->destroy(target);
                device->resize_window(size.width, size.height);
                target = create_target(*device, size, clear_color);
                if (!target.valid() || !scene.resize(size.width, size.height)) {
                    return 1;
                }
            }
        }

        FrameTimes times;
        u32 steps = 1;
        f32 alpha = 1.0f;
        if (options.frames == 0) {
            steps = step_clock.steps(platform::now_ns());
            alpha = step_clock.alpha();
        }
        times.simulate = scene.advance(steps, alpha);

        const u64 record_start = platform::now_ns();
        device->begin_frame();
        gpu::CommandList& list = device->begin_commands();
        list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
        times.upload = scene.record(list, target);
        list.transition(target, gpu::TextureUse::color_target, gpu::TextureUse::copy_source);
        if (!options.headless) {
            list.copy_to_window(target);
        }
        device->end_frame();
        const u64 record_end = platform::now_ns();
        times.wait = device->wait_ns();
        times.record = record_end - record_start - times.wait - times.upload;

        const u64 frame = device->frame();
        if (frame > gpu::frames_in_flight) {
            add_gpu(frame - gpu::frames_in_flight);
        }
        const u64 frame_end = platform::now_ns();
        times.frame = frame_end - frame_start;
        frame_start = frame_end;
        if (options.stats_path != nullptr) {
            stats.add_cpu(frame, times);
        }
        if (!options.headless) {
            title.add_cpu(window, times);
        }
    }

    device->wait_idle();
    const u64 last = device->frame();
    if (last > 1) {
        add_gpu(last - 1);
    }
    add_gpu(last);

    // Before the image: the measurement must not be lost if the image cannot be written.
    if (options.stats_path != nullptr) {
        const std::string text = stats.to_json(options, *device, size, physics);
        if (!write_file(options.stats_path, text.data(), text.size())) {
            log_error("cannot write %s", options.stats_path);
            return 1;
        }
    }
    if (options.capture_path != nullptr) {
        if (last == 0) {
            log_error("nothing was drawn, %s is not written", options.capture_path);
            return 1;
        }
        if (!write_capture(*device, target, size, options.capture_path)) {
            return 1;
        }
    }
    return 0;
}

} // namespace

} // namespace wimble

int main(int argc, char** argv) {
    using namespace wimble;
    Options options;
    if (!parse_options(argc, argv, options)) {
        log_error("usage: wimble_viewer --api dx12|vulkan --scene triangle|crowd|physics [--agents N] [--threads T]\n"
                  "  [--width W] [--height H] [--adapter N] [--vsync 0|1] [--frames N] [--headless]\n"
                  "  [--capture <png>] [--stats <json>]");
        return 2;
    }
    if (!capture_fits(options, {options.width, options.height})) {
        return 2;
    }
    if (options.scene == "crowd") {
        JobSystem jobs;
        jobs.init({.worker_count = options.threads});
        viewer::CrowdScene scene(jobs, options.agents);
        return run(options, scene, viewer::CrowdScene::upload_bytes(options.agents), viewer::CrowdScene::sky_color);
    }
    if (options.scene == "physics") {
        JobSystem jobs;
        jobs.init({.worker_count = options.threads});
        viewer::PhysicsScene scene(jobs);
        return run(options, scene, viewer::PhysicsScene::upload_bytes(), viewer::PhysicsScene::sky_color, &scene);
    }
    viewer::TriangleScene scene;
    return run(options, scene, gpu::DeviceDesc{}.upload_bytes, triangle_background);
}
