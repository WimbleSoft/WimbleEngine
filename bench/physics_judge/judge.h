#pragma once

#include "physics/scene_file.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// Measures, limits and exceptions: docs/physics-details.md, "Chaos". Looks only at the positions, not at which engine
// wrote the record.
namespace physics_judge {

inline constexpr double settled_seconds = 2.0; // the time at the end of the scene that counts as settled
inline constexpr std::uint32_t penetration_stride = 6; // overlap is measured on every this many steps of that time
// M, two shapes closer than this are in contact. The overlap of a separated contact is negative.
inline constexpr double touching = 0.001;

inline constexpr double max_penetration_p99 = 0.010; // m
inline constexpr double max_penetration = 0.030;
inline constexpr double max_drift = 0.010;
inline constexpr double max_joint_gap_p99 = 0.005;
inline constexpr double max_joint_gap = 0.030;
inline constexpr double max_median_speed = 0.02; // m/s

struct Quantiles {
    double p99;
    double most;
};

// A single contact in one step.
struct DeepPair {
    std::uint32_t step;
    std::uint32_t body_a;
    std::uint32_t body_b;
    std::uint32_t geometry_a; // physics_scene::geometry_*
    std::uint32_t geometry_b;
    double depth; // m
};

struct Judgement {
    // The first step is in none of the three: Chaos hands the bodies to the solver in that step, wimble sets them up
    // before the measurement.
    double mean_ms = 0.0;
    double slowest_1_percent_ms = 0.0;
    double worst_ms = 0.0;

    bool finite = true; // if not, the measures were not taken
    // Bodies that went 5 m below the lowest place of the scene: they sank more than 30 mm through a boundary and passed
    // it, but since they no longer touch anything they do not show in the overlap measure. Even one makes the record
    // fail.
    std::uint32_t fallen_bodies = 0;
    std::uint64_t contacts = 0; // the total of the measured steps. If 0 the record fails
    Quantiles penetration{0.0, 0.0};
    std::optional<double> drift; // if there is a body_track_drift body
    std::optional<Quantiles> joint_gap; // if there are joints
    double excluded_joint_ratio = 0.0; // share of the joint measurements not counted because of an impact
    std::optional<double> median_speed; // if there is no turning kinematic body
    // As many as requested, deepest first. The same pair counts separately in each measured step.
    std::vector<DeepPair> deepest;

    bool passed = false;
};

// Returns false and fills error if the scene and the record do not match or needed frames are missing. pair_count is
// the most that will be written to deepest.
[[nodiscard]] bool judge(const samples::physics::SceneData& scene, const samples::physics::RecordData& record,
                         Judgement& result, std::string& error, std::uint32_t pair_count = 0);

} // namespace physics_judge
