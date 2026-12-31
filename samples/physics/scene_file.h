#pragma once

#include "physics/scene_format.h"

#include <cstdint>
#include <vector>

// The in-memory form of the scene and record files. The judge uses this too, so it does not depend on the physics
// engine.
namespace samples::physics {

// The counts in header are valid only in the file: write_scene and read_scene fill them from the tables.
struct SceneData {
    physics_scene::SceneHeader header{};
    std::vector<physics_scene::Material> materials;
    std::vector<physics_scene::Geometry> geometries;
    std::vector<physics_scene::Shape> shapes;
    std::vector<physics_scene::Body> bodies;
    std::vector<physics_scene::Joint> joints;
    std::vector<float> vertices; // three per point
    std::vector<std::uint32_t> indices;
    std::vector<float> heights;
};

struct RecordData {
    physics_scene::RecordHeader header{}; // the rule in SceneData applies to its counts, except body_count
    std::vector<std::uint64_t> step_ns;
    std::vector<physics_scene::Pose> poses; // frame by frame
    std::vector<std::uint32_t> frame_steps;
};

// A hash of all tables.
[[nodiscard]] std::uint64_t scene_content_id(const SceneData& scene);

// All of them write the reason to stderr on failure and return false. All numbers of a file that was read have been
// checked.
[[nodiscard]] bool write_scene(const char* path, const SceneData& scene);
[[nodiscard]] bool read_scene(const char* path, SceneData& scene);
[[nodiscard]] bool write_record(const char* path, const RecordData& record);
[[nodiscard]] bool read_record(const char* path, RecordData& record);

} // namespace samples::physics
