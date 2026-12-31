#pragma once

#include <cstdint>

// The two files of the physics comparison: scene and record. This header goes unchanged into the Unreal module too, so
// it uses no header of the engine.
//
// Little endian, structs are written as they are in memory. Units are meters, kilograms, seconds, radians; right-handed
// axes, Y up. The quaternion order is x, y, z, w. The tables follow one another and their places in the file may be
// unaligned: they must be read with memcpy.
namespace physics_scene {

inline constexpr std::uint32_t scene_magic = 0x43535057; // "WPSC"
inline constexpr std::uint32_t record_magic = 0x43525057; // "WPRC"
inline constexpr std::uint32_t format_version = 1;

// --- Scene file ---
//
// SceneHeader, Material[], Geometry[], Shape[], Body[], Joint[], vertices float[3][], triangle indices uint32[],
// heights float[]. There are no other bytes at the end of the file.
//
// The friction of a contact is the square root of the product of the two materials', its restitution the larger one.
// Sleeping is off. The two bodies of a joint do not collide with each other, parts of the same ragdoll that are not
// joined do.

struct SceneHeader {
    std::uint32_t magic;
    std::uint32_t version;
    std::uint64_t content_id; // a hash of the tables, copied unchanged into the record
    char name[16]; // "S1", zero-terminated
    double step_seconds;
    std::uint32_t step_count;
    float gravity; // in the -Y direction
    std::uint32_t material_count;
    std::uint32_t geometry_count;
    std::uint32_t shape_count;
    std::uint32_t body_count;
    std::uint32_t joint_count;
    std::uint32_t vertex_count;
    std::uint32_t index_count;
    std::uint32_t height_count;
};
static_assert(sizeof(SceneHeader) == 80);

struct Material {
    float friction;
    float restitution;
};
static_assert(sizeof(Material) == 8);

enum GeometryKind : std::uint32_t {
    geometry_sphere, // radius
    geometry_capsule, // radius, half_height: half of the cylinder part, on the Y axis
    geometry_box, // half_extents
    geometry_hull, // vertices: the convex hull around them. Not all of them have to be corners
    // Vertices and indices: three numbers per triangle (relative to first_vertex), counterclockwise from the front.
    geometry_mesh,
    // heights: [z * samples_x + x], located at (x * cell_size, height, z * cell_size). The diagonal of a cell goes from
    // (x, z) to (x + 1, z + 1). It is solid below.
    geometry_height_field,
};

// Many bodies use the same geometry, and the engines must also build it once and share it.
struct Geometry {
    std::uint32_t kind;
    float radius;
    float half_height;
    float half_extents[3];
    std::uint32_t first_vertex;
    std::uint32_t vertex_count;
    std::uint32_t first_index;
    std::uint32_t index_count;
    std::uint32_t first_height;
    std::uint32_t samples_x;
    std::uint32_t samples_z;
    float cell_size;
};
static_assert(sizeof(Geometry) == 56);

struct Shape {
    std::uint32_t geometry;
    std::uint32_t material;
    float density;
    float offset[3]; // at the body's origin
    float rotation[4];
};
static_assert(sizeof(Shape) == 40);

enum BodyType : std::uint32_t { body_fixed, body_kinematic, body_dynamic };

enum BodyFlags : std::uint32_t {
    body_track_drift = 1, // the judge measures the horizontal drift of this body
    // Read only by Wimble: it is not swept against static bodies when fast, which is cheaper. In Chaos the counterpart
    // is CCD being off for that body.
    body_no_sweep = 2,
};

struct Body {
    std::uint32_t type;
    std::uint32_t flags;
    double position[3]; // the origin, not the center of mass
    float rotation[4];
    float velocity[3]; // of the center of mass for a moving body, of the origin for a kinematic one
    float angular_velocity[3]; // in world axes. Constant for a kinematic body, it always turns at this rate
    // Values computed from the density of the shapes, 0 for one that does not move. Both engines must use these.
    float mass;
    float center[3]; // center of mass, at the origin
    float inertia[6]; // at the center of mass, in the body's axes: xx, yy, zz, xy, yz, zx
    std::uint32_t first_shape;
    std::uint32_t shape_count;
};
static_assert(sizeof(Body) == 120);

enum JointKind : std::uint32_t { joint_spherical, joint_hinge };

// The connection points and frames are at the origin of the bodies. Angles are measured from the difference of the two
// frames, 0 when they coincide.
struct Joint {
    std::uint32_t kind;
    std::uint32_t body_a;
    std::uint32_t body_b;
    float anchor_a[3];
    float anchor_b[3];
    float frame_a[4];
    float frame_b[4];
    float cone; // spherical: the largest angle between the two Y axes
    float twist; // spherical: the largest rotation around Y in either direction
    float lower; // hinge: the angle of B relative to A around Y
    float upper;
    float friction_torque; // N m
};
static_assert(sizeof(Joint) == 88);

// --- Record file ---
//
// RecordHeader, step times uint64[step_count] (ns), Pose[frame_count][body_count], the steps of the frames
// uint32[frame_count]. There are no other bytes at the end. A frame with step k is the state after step k has finished,
// the first is 1. The steps are in increasing order. The judge wants all of the last 2 seconds and the step before
// them; for the joint measure all steps must be written.

struct RecordHeader {
    std::uint32_t magic;
    std::uint32_t version;
    std::uint64_t content_id; // that of the scene
    char engine[16]; // zero-terminated
    char settings[64]; // zero-terminated
    std::uint32_t body_count; // including static ones, in the order of the scene
    std::uint32_t step_count;
    std::uint32_t frame_count;
    std::uint32_t thread_count;
    std::uint32_t rounds; // a step time is the median of how many rounds
    std::uint32_t pace_hz; // if 0 the steps run back to back
};
static_assert(sizeof(RecordHeader) == 120);

struct Pose {
    double position[3]; // the body's origin
    float rotation[4];
};
static_assert(sizeof(Pose) == 40);

} // namespace physics_scene
