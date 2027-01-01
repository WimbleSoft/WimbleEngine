#include "rounds.h"

#include "process_meter.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <intrin.h>
#include <memory>
#include <string_view>
#include <vector>

namespace rivals {

namespace {

constexpr std::uint64_t frame_ns = 1'000'000'000 / 60;

} // namespace

bool parse_round_option(const char* name, const char* value, RoundOptions& options) {
    const std::string_view option = name;
    const auto number = static_cast<std::uint32_t>(std::strtoul(value, nullptr, 10));
    if (option == "--scene") {
        options.scene = value;
    } else if (option == "--out") {
        options.out = value;
    } else if (option == "--threads") {
        options.threads = number;
    } else if (option == "--rounds") {
        options.rounds = number;
    } else if (option == "--pace") {
        options.paced = number == 60;
    } else {
        return false;
    }
    return true;
}

bool complete(const RoundOptions& options) {
    return !options.scene.empty() && !options.out.empty() && options.threads != 0 && options.rounds != 0;
}

physics_scene::Pose kinematic_pose(const physics_scene::Body& body, double seconds) {
    physics_scene::Pose pose{};
    double spin = 0.0;
    for (int i = 0; i < 3; ++i) {
        pose.position[i] = body.position[i] + static_cast<double>(body.velocity[i]) * seconds;
        spin += static_cast<double>(body.angular_velocity[i]) * static_cast<double>(body.angular_velocity[i]);
    }
    spin = std::sqrt(spin);
    double turn[4] = {0.0, 0.0, 0.0, 1.0};
    if (spin > 0.0) {
        const double half = 0.5 * spin * seconds;
        for (int i = 0; i < 3; ++i) {
            turn[i] = static_cast<double>(body.angular_velocity[i]) / spin * std::sin(half);
        }
        turn[3] = std::cos(half);
    }
    const float (&q)[4] = body.rotation;
    pose.rotation[0] = static_cast<float>(turn[3] * q[0] + turn[0] * q[3] + turn[1] * q[2] - turn[2] * q[1]);
    pose.rotation[1] = static_cast<float>(turn[3] * q[1] - turn[0] * q[2] + turn[1] * q[3] + turn[2] * q[0]);
    pose.rotation[2] = static_cast<float>(turn[3] * q[2] + turn[0] * q[1] - turn[1] * q[0] + turn[2] * q[3]);
    pose.rotation[3] = static_cast<float>(turn[3] * q[3] - turn[0] * q[0] - turn[1] * q[1] - turn[2] * q[2]);
    return pose;
}

bool run_rounds(const samples::physics::SceneData& scene, const RoundOptions& options, const char* engine,
                const char* settings, SceneRun* (*make)(void* context), void* context) {
    const std::uint32_t steps = scene.header.step_count;
    std::vector<std::vector<std::uint64_t>> measured(options.rounds);
    samples::physics::RecordData record;
    for (std::uint32_t round = 0; round <= options.rounds; ++round) {
        const bool recording = round == options.rounds;
        const std::unique_ptr<SceneRun> run(make(context));
        if (run == nullptr) {
            return false;
        }
        std::uint64_t next_frame = process_meter::now_ns();
        for (std::uint32_t step = 1; step <= steps; ++step) {
            while (!recording && options.paced && process_meter::now_ns() < next_frame) {
                _mm_pause();
            }
            next_frame += frame_ns;
            const std::uint64_t start = process_meter::now_ns();
            run->step(step);
            const std::uint64_t end = process_meter::now_ns();
            if (recording) {
                run->append_poses(record);
                record.frame_steps.push_back(step);
            } else {
                measured[round].push_back(end - start);
            }
        }
    }
    for (std::uint32_t step = 0; step < steps; ++step) {
        std::vector<std::uint64_t> values;
        for (const std::vector<std::uint64_t>& round : measured) {
            values.push_back(round[step]);
        }
        std::sort(values.begin(), values.end());
        record.step_ns.push_back(values[values.size() / 2]);
    }
    record.header.content_id = scene.header.content_id;
    std::snprintf(record.header.engine, sizeof(record.header.engine), "%s", engine);
    std::snprintf(record.header.settings, sizeof(record.header.settings), "%s", settings);
    record.header.body_count = static_cast<std::uint32_t>(scene.bodies.size());
    record.header.thread_count = options.threads;
    record.header.rounds = options.rounds;
    record.header.pace_hz = options.paced ? 60 : 0;
    return samples::physics::write_record(options.out.c_str(), record);
}

} // namespace rivals
