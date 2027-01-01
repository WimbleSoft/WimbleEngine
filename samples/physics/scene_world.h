#pragma once

#include "physics/scene_file.h"

#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

#include <vector>

// The Wimble side of the scene file.
namespace samples::physics {

inline constexpr const char* scene_names[] = {"S1", "S2", "S3", "S4"};

// The scene of the comparison, 600 steps. False if the name is not one of scene_names.
[[nodiscard]] bool make_scene(const char* name, SceneData& scene);

// How deep the deepest contact gets depends on rounding, so a setting is judged on several starts that differ by less
// than is visible. Moves every dynamic body by at most largest_variation along each axis, bodies connected by joints
// together. The same number always gives the same scene, 0 leaves it as it is.
inline constexpr wimble::u32 scene_variations = 5;
inline constexpr double largest_variation = 0.0001; // m
void vary_scene(SceneData& scene, wimble::u32 variation);

// A world built from a scene. Only as much memory as the scene needs, sleeping is off.
class SceneWorld {
public:
    // For a scene that cannot be built, writes the reason to stderr and returns false. Called once, from a worker of
    // jobs.
    [[nodiscard]] bool init(const SceneData& scene, wimble::JobSystem& jobs, wimble::u32 substeps,
                            bool spread_fast_contacts = false);

    [[nodiscard]] wimble::physics::World& world() { return world_; }
    // Adds the current places of all bodies as the frame with number step.
    void append_frame(wimble::u32 step, RecordData& record) const;

private:
    [[nodiscard]] bool cook_geometries(const SceneData& scene);
    [[nodiscard]] bool place_height_field(const SceneData& scene, const physics_scene::Body& body);
    void add_body(const SceneData& scene, const physics_scene::Body& body);
    void add_joint(const physics_scene::Joint& joint);

    wimble::Arena geometry_; // must be destroyed after the world
    wimble::physics::World world_;
    // Per geometry, one of them is filled according to its type.
    std::vector<const wimble::physics::Hull*> hulls_;
    std::vector<const wimble::physics::TriangleMesh*> meshes_;
    std::vector<wimble::physics::BodyId> bodies_; // invalid for a height field that became tiles
    std::vector<physics_scene::Pose> first_poses_;
};

} // namespace samples::physics
