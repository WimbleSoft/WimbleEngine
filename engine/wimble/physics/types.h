#pragma once

#include "wimble/core/types.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"

// Units are meters, kilograms, seconds, radians. Y is up.
namespace wimble::physics {

struct Hull;
struct TriangleMesh;
struct Terrain;
struct Tile;

inline constexpr f32 step_dt = 1.0f / 60.0f;
// A contact is made at this distance, the rest distance is 0.
inline constexpr f32 contact_margin = 0.02f;
inline constexpr u32 max_shapes_per_body = 32;
inline constexpr f64 max_body_position = 1e7; // m, on each axis
// In meters, from the shape's origin to its farthest point and from the body's origin to the shape.
inline constexpr f32 max_shape_size = 1000.0f;
inline constexpr u32 no_index = 0xFFFFFFFF;

// generation 0 is invalid.
struct BodyId {
    u32 index = 0;
    u32 generation = 0;
};

enum class BodyType : u8 { fixed, kinematic, dynamic };
// Terrain is only inside a tile, it is not given to a body.
enum class ShapeType : u8 { sphere, capsule, hull, mesh, terrain };

inline constexpr u32 max_materials = 255; // numbers are 0-254, in a terrain cell 255 means a hole

// The contact's value from those of the two materials that touch. If their rules differ the one later in the list wins:
// geometric mean < average < minimum < multiply < maximum. The last four are in Unreal's order. The default friction
// rule is at the bottom so that any rule chosen on purpose beats it.
enum class MaterialCombine : u8 { geometric_mean, average, minimum, multiply, maximum };

// Written to the world's table with World::set_material, a shape carries only its number.
struct Material {
    f32 friction = 0.6f;
    f32 restitution = 0.0f;
    MaterialCombine friction_combine = MaterialCombine::geometric_mean;
    MaterialCombine restitution_combine = MaterialCombine::maximum;
};

struct ShapeDesc {
    ShapeType type = ShapeType::hull;
    Vec3 offset{};
    Quat rotation{0.0f, 0.0f, 0.0f, 1.0f};
    f32 radius = 0.0f; // sphere and capsule
    f32 half_height = 0.0f; // half of the capsule's cylinder part, on its own Y axis
    const Hull* hull = nullptr; // not copied, must live until the body is removed
    const TriangleMesh* mesh = nullptr; // not copied either, only in a static body
    f32 density = 1000.0f;
    u8 material = 0; // the number in the table. In a mesh whose triangles carry materials, theirs apply
};

struct BodyDesc {
    BodyType type = BodyType::dynamic;
    DVec3 position{};
    Quat rotation{0.0f, 0.0f, 0.0f, 1.0f};
    // The velocity of the center of mass for a moving body, of the origin for a kinematic body.
    Vec3 velocity{};
    Vec3 angular_velocity{};
    const ShapeDesc* shapes = nullptr;
    u32 shape_count = 0;
    u64 user = 0; // returned unchanged in the events. The bridge writes the entity here
    bool debris = false; // rubble: falls asleep more easily once there are more than 2,000 moving bodies
    // A moving body that in one step moves a shape, by itself or by its rotation, by more than half of its inner radius
    // or 10 cm cannot pass through static bodies and tiles. Turned off for a part that does not need it because it is
    // attached to its body, like a ragdoll's arm.
    bool sweeps = true;
};

// generation 0 is invalid.
struct JointId {
    u32 index = 0;
    u32 generation = 0;
};

// The two bodies of a joint do not collide with each other. The connection point and the frame are at the body's origin
// and in its axes, the joint keeps the two points on top of each other. Angles are measured from the pose of the frames
// relative to each other, when they coincide all are 0. Friction torque is in N m.

// Shoulder, hip: turns in all directions. The bone is the Y axis of the frame.
struct SphericalDesc {
    BodyId a;
    BodyId b;
    Vec3 anchor_a{};
    Vec3 anchor_b{};
    Quat frame_a{0.0f, 0.0f, 0.0f, 1.0f};
    Quat frame_b{0.0f, 0.0f, 0.0f, 1.0f};
    f32 cone = 3.14159265f; // the largest angle between the two Y axes, unlimited if pi
    f32 twist = 3.14159265f; // the largest rotation around Y in either direction, unlimited if pi
    f32 friction_torque = 0.0f;
};

// Knee, elbow: turns only around the Y axis of the frame.
struct HingeDesc {
    BodyId a;
    BodyId b;
    Vec3 anchor_a{};
    Vec3 anchor_b{};
    Quat frame_a{0.0f, 0.0f, 0.0f, 1.0f};
    Quat frame_b{0.0f, 0.0f, 0.0f, 1.0f};
    f32 lower = -3.14159265f; // angle of B relative to A, [-pi, pi]. Unlimited if the range covers a full turn
    f32 upper = 3.14159265f;
    f32 friction_torque = 0.0f;
};

inline constexpr u32 any_core_group = 0xFFFFFFFF;

struct WorldDesc {
    u32 max_bodies = 32768;
    // Including kinematic ones. A group woken while it is full acts as static until there is space.
    u32 max_awake = 4096;
    u32 max_shapes = 65536;
    u32 max_pairs = 98304; // pairs of shapes close to each other, including those of sleepers
    u32 max_manifolds = 65536; // only the surfaces of touching pairs, including those of sleepers
    u32 max_joints = 8192;
    u32 substeps = 4;
    f32 gravity = 9.81f;
    bool allow_sleep = true;
    // Gives a pair of hulls that moves fast contact points on the other sides of the body too: a tumbling stone
    // sinks in less on the corner it lands on, but it still can. For piles that never rest; a drum full of stones gets
    // about a quarter slower.
    bool spread_fast_contacts = false;
    // The ground comes from tiles: if the tile below its center of mass is not loaded, a moving body waits where it is.
    bool has_tiles = false;
    // The number of the JobSystem group whose workers run the step. any_core_group, or a group without workers: the one
    // with the largest L3. Does not change the results.
    u32 core_group = any_core_group;
};

struct BodyState {
    DVec3 position; // the body's origin
    Quat rotation;
    Vec3 velocity;
    Vec3 angular_velocity;
};

// The measurement of the last step.
struct StepStats {
    u64 total_ns;
    u64 tree_ns; // the trees and everything outside the stages
    u64 pairs_ns; // the pair search and registering the new pairs
    u64 contacts_ns;
    u64 colors_ns; // ended pairs, colors and the solver's stage list
    u64 prepare_ns; // including the first substep's velocity integration and warm start
    u64 joints_ns; // including preparing the joints
    u64 solve_ns; // contacts and integrating the bodies
    u64 finish_ns;
    u64 events_ns; // collision and friction events
    u64 sleep_ns; // finding the groups, putting to sleep and waking
    // The part of the total always spent on one core; excludes stages like the overflow set and small colors, which
    // stay a single part because of their size.
    u64 serial_ns;
    u64 yields; // workers that waited long yielding to the operating system
    u32 colors; // not empty, excluding the overflow set
    u32 overflow_manifolds; // those that found no color and are solved on one core
    // Tried again in the next step, because there was no space in the solver or in the surface pool. Those with a body
    // that does not move are dropped last.
    u32 dropped_manifolds;
    u32 awake_bodies; // at the end of the step, including kinematic ones
    u32 sleeping_bodies;
    u32 joints; // of awake bodies
    u32 moved_shapes; // those that left their enlarged box
    u32 pairs; // at least one body is awake
    u32 new_pairs;
    u32 ended_pairs;
    // Not set up or taken out in this step because there was no space, searched in turn in the next steps.
    u32 dropped_pairs;
    u32 manifolds; // surfaces with contact points, excluding those of bodies that woke in this step
    u32 reused_manifolds;
    u32 points;
    u32 swept_bodies; // swept because they are fast
    u32 lifted_bodies; // whose center crossed the terrain from above in this step and was put back
};

} // namespace wimble::physics
