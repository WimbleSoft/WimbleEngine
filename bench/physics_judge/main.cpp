#include "physics/scene_file.h"
#include "physics_judge/judge.h"
#include "wimble/core/file.h"
#include "wimble/core/log.h"

#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace {

std::string quoted(std::string_view text) {
    std::string result = "\"";
    for (const char c : text) {
        if (c == '"' || c == '\\') {
            result += '\\';
            result += c;
        } else if (static_cast<unsigned char>(c) < 0x20) {
            result += ' ';
        } else {
            result += c;
        }
    }
    return result + '"';
}

// JSON has no infinity.
std::string number(double value) {
    if (!std::isfinite(value)) {
        return "null";
    }
    char text[32];
    std::snprintf(text, sizeof(text), "%.6g", value);
    return text;
}

std::string millimeters(const std::optional<double>& meters) {
    return meters ? number(*meters * 1000.0) : "null";
}

const char* geometry_name(std::uint32_t kind) {
    switch (kind) {
    case physics_scene::geometry_sphere:
        return "sphere";
    case physics_scene::geometry_capsule:
        return "capsule";
    case physics_scene::geometry_box:
        return "box";
    case physics_scene::geometry_hull:
        return "hull";
    case physics_scene::geometry_height_field:
        return "height_field";
    default:
        return "unknown";
    }
}

std::string list_pairs(const std::vector<physics_judge::DeepPair>& pairs) {
    std::string text = "[";
    for (const physics_judge::DeepPair& pair : pairs) {
        text += text.size() == 1 ? "\n" : ",\n";
        text += "        {\"step\": " + std::to_string(pair.step) + ", \"body_a\": " + std::to_string(pair.body_a) +
                ", \"body_b\": " + std::to_string(pair.body_b) +
                ", \"shape_a\": " + quoted(geometry_name(pair.geometry_a)) +
                ", \"shape_b\": " + quoted(geometry_name(pair.geometry_b)) +
                ", \"depth_mm\": " + number(pair.depth * 1000.0) + "}";
    }
    return text + (pairs.empty() ? "]" : "\n      ]");
}

std::string describe(const char* path, const physics_scene::RecordHeader& header,
                     const physics_judge::Judgement& result) {
    const bool measured = result.finite && result.contacts != 0;
    const std::optional<double> none;
    std::string text = "    {\n";
    const auto add = [&text](const char* name, const std::string& value) {
        text += std::string("      \"") + name + "\": " + value + ",\n";
    };
    add("file", quoted(path));
    add("engine", quoted(header.engine));
    add("settings", quoted(header.settings));
    add("threads", std::to_string(header.thread_count));
    add("rounds", std::to_string(header.rounds));
    add("pace_hz", std::to_string(header.pace_hz));
    add("mean_ms", number(result.mean_ms));
    add("slowest_1_percent_ms", number(result.slowest_1_percent_ms));
    add("worst_ms", number(result.worst_ms));
    add("finite", result.finite ? "true" : "false");
    add("fallen_bodies", std::to_string(result.fallen_bodies));
    add("contacts", std::to_string(result.contacts));
    add("penetration_p99_mm", millimeters(measured ? result.penetration.p99 : none));
    add("penetration_max_mm", millimeters(measured ? result.penetration.most : none));
    add("drift_max_mm", millimeters(result.drift));
    add("joint_gap_p99_mm", millimeters(result.joint_gap ? result.joint_gap->p99 : none));
    add("joint_gap_max_mm", millimeters(result.joint_gap ? result.joint_gap->most : none));
    add("joint_samples_excluded_ratio", result.joint_gap ? number(result.excluded_joint_ratio) : "null");
    add("median_speed_m_s", result.median_speed ? number(*result.median_speed) : "null");
    if (!result.deepest.empty()) {
        add("deepest_pairs", list_pairs(result.deepest));
    }
    text += std::string("      \"passed\": ") + (result.passed ? "true" : "false") + "\n    }";
    return text;
}

} // namespace

// A failing record is not an error, the JSON says so. The exit code is 1 only if a file cannot be read or does not fit
// the scene.
int main(int argc, char** argv) {
    const char* scene_path = nullptr;
    const char* json_path = nullptr;
    std::vector<const char*> records;
    std::uint32_t pair_count = 0; // the deepest pairs to write per record
    bool known = true;
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument = argv[i];
        if (argument == "--scene" && i + 1 < argc) {
            scene_path = argv[++i];
        } else if (argument == "--out" && i + 1 < argc) {
            json_path = argv[++i];
        } else if (argument == "--pairs" && i + 1 < argc) {
            const std::string_view value = argv[++i];
            const auto [end, failure] = std::from_chars(value.data(), value.data() + value.size(), pair_count);
            known = known && failure == std::errc() && end == value.data() + value.size();
        } else {
            known = known && !argument.starts_with("--");
            records.push_back(argv[i]);
        }
    }
    if (!known || scene_path == nullptr || json_path == nullptr || records.empty()) {
        wimble::log_error("usage: wimble_physics_judge --scene <file> --out <json> [--pairs <count>] <record>...");
        return 2;
    }

    samples::physics::SceneData scene;
    if (!samples::physics::read_scene(scene_path, scene)) {
        return 1;
    }
    std::string text = "{\n  \"scene\": " + quoted(scene.header.name) + ",\n";
    text += "  \"steps\": " + std::to_string(scene.header.step_count) + ",\n";
    text += "  \"settled_seconds\": " + number(physics_judge::settled_seconds) + ",\n";
    // Overlap is measured not in every step but in one of this many steps of the settled time.
    text += "  \"penetration_step_stride\": " + std::to_string(physics_judge::penetration_stride) + ",\n";
    text += "  \"records\": [\n";
    for (std::size_t i = 0; i < records.size(); ++i) {
        samples::physics::RecordData record;
        physics_judge::Judgement result;
        std::string error;
        if (!samples::physics::read_record(records[i], record)) {
            return 1;
        }
        if (!physics_judge::judge(scene, record, result, error, pair_count)) {
            wimble::log_error("%s: %s", records[i], error.c_str());
            return 1;
        }
        text += (i == 0 ? "" : ",\n") + describe(records[i], record.header, result);
    }
    text += "\n  ]\n}\n";
    if (!wimble::write_file(json_path, text.data(), text.size())) {
        wimble::log_error("cannot write %s", json_path);
        return 1;
    }
    return 0;
}
