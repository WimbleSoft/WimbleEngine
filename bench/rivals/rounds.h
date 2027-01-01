#pragma once

#include "physics/scene_file.h"

#include <cstdint>
#include <string>

// What the programs of the other engines share: the same rounds and the same record as bench/physics_comparison.cpp.
namespace rivals {

class SceneRun {
public:
    virtual ~SceneRun() = default;
    // One step of the scene, counting from 1. Its whole time is measured.
    virtual void step(std::uint32_t step) = 0;
    virtual void append_poses(samples::physics::RecordData& record) const = 0;
};

struct RoundOptions {
    std::string scene;
    std::string out;
    std::uint32_t threads = 7;
    std::uint32_t rounds = 5;
    bool paced = false;
};

// Takes --scene, --out, --threads, --rounds and --pace. False if the name is not one of these.
[[nodiscard]] bool parse_round_option(const char* name, const char* value, RoundOptions& options);
[[nodiscard]] bool complete(const RoundOptions& options);

// Where a kinematic body is after that many seconds. Not added up step by step, so no error builds up.
[[nodiscard]] physics_scene::Pose kinematic_pose(const physics_scene::Body& body, double seconds);

// make(context) builds the scene again for every round. The step times are the median of the rounds, the poses come
// from one more round that is not measured. False, with the reason on stderr, if the record could not be written.
[[nodiscard]] bool run_rounds(const samples::physics::SceneData& scene, const RoundOptions& options, const char* engine,
                              const char* settings, SceneRun* (*make)(void* context), void* context);

} // namespace rivals
