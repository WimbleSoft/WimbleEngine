#include "physics/scene_file.h"
#include "physics_judge/judge.h"
#include "wimble/core/file.h"
#include "wimble/core/log.h"

#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>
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

// JSON'da sonsuz yok.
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
    text += std::string("      \"passed\": ") + (result.passed ? "true" : "false") + "\n    }";
    return text;
}

} // namespace

// Kaydın kalması hata değildir, JSON'da yazar. Çıkış kodu yalnızca bir dosya okunamaz ya da sahneye uymazsa 1.
int main(int argc, char** argv) {
    const char* scene_path = nullptr;
    const char* json_path = nullptr;
    std::vector<const char*> records;
    bool known = true;
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument = argv[i];
        if (argument == "--scene" && i + 1 < argc) {
            scene_path = argv[++i];
        } else if (argument == "--out" && i + 1 < argc) {
            json_path = argv[++i];
        } else {
            known = known && !argument.starts_with("--");
            records.push_back(argv[i]);
        }
    }
    if (!known || scene_path == nullptr || json_path == nullptr || records.empty()) {
        wimble::log_error("usage: wimble_physics_judge --scene <file> --out <json> <record>...");
        return 2;
    }

    samples::physics::SceneData scene;
    if (!samples::physics::read_scene(scene_path, scene)) {
        return 1;
    }
    std::string text = "{\n  \"scene\": " + quoted(scene.header.name) + ",\n";
    text += "  \"steps\": " + std::to_string(scene.header.step_count) + ",\n";
    text += "  \"settled_seconds\": " + number(physics_judge::settled_seconds) + ",\n";
    // Gömülme her adımda değil, durulmuş sürenin bu kadar adımda birinde ölçülür.
    text += "  \"penetration_step_stride\": " + std::to_string(physics_judge::penetration_stride) + ",\n";
    text += "  \"records\": [\n";
    for (std::size_t i = 0; i < records.size(); ++i) {
        samples::physics::RecordData record;
        physics_judge::Judgement result;
        std::string error;
        if (!samples::physics::read_record(records[i], record)) {
            return 1;
        }
        if (!physics_judge::judge(scene, record, result, error)) {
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
