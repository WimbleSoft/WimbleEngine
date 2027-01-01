#pragma once

#include "wimble/core/simd.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/types.h"

namespace wimble::physics {

// The position record. There are three copies of it, indexed by body number.
struct alignas(64) BodyRecord {
    DVec3 position; // center of mass for a moving body, the origin for the others
    Quat rotation;
    Vec3 velocity;
    Vec3 angular_velocity;
};
static_assert(sizeof(BodyRecord) == 64);

// The working copy of each moving body during the step. Slot 0 is the static world and is never written.
// The contact solver writes the first half, only position integration writes the second: a contact writes back a single
// 8-wide register.
struct alignas(64) SolverBody {
    Vec3 velocity;
    Vec3 angular_velocity;
    f32 gravity; // acceleration, 0 for a kinematic body
    f32 unused_0;
    Vec3 delta_position; // since the start of the step
    f32 unused_1;
    Quat delta_rotation;
};
static_assert(sizeof(SolverBody) == 64);

// The first half of a SolverBody.
struct alignas(simd_alignment) UnpushedMotion {
    f32 value[8];
};

// At the same number as the solver body. All 0 if it does not move.
struct alignas(simd_alignment) BodyInertia {
    f32 inverse_mass;
    f32 inverse_inertia[6]; // xx, yy, zz, xy, xz, yz, in world axes, at the start of the step
    f32 unused;
};
static_assert(sizeof(BodyInertia) == 32);

// What does not change during the step. The first eight floats are read as one 8-wide register.
struct alignas(64) Body {
    f32 inverse_mass; // 0 if it does not move
    f32 inverse_inertia[6]; // xx, yy, zz, xy, xz, yz, in the body's axes
    u32 generation; // the body is alive if odd
    u32 first_shape;
    Vec3 center; // where the recorded position is relative to the origin
    BodyType type;
    bool gyroscopic; // its principal inertias differ clearly from each other
    bool debris; // falls asleep more easily in a crowd
    bool suspended : 1; // no tile below it in this step, stays in place; its velocity stays in the record
    bool sweeps : 1; // swept against the static world when it is fast
    u32 first_joint; // joint number * 2 + side, or no_index
    u32 joint_colors; // the colors taken by the joints of a moving body
    f32 radius; // from the recorded position to its farthest point
};
static_assert(sizeof(Body) == 64);

// The surroundings of a segment on its own Y axis. In a sphere half_height is 0.
struct RoundShape {
    f32 radius;
    f32 half_height;
};

struct alignas(64) Shape {
    union {
        const Hull* hull; // if type is hull
        const TriangleMesh* mesh; // if type is mesh
        const Terrain* terrain; // if type is terrain
        RoundShape round; // if not
    };
    Vec3 offset; // relative to the recorded position
    Quat rotation;
    u32 body;
    u32 next; // the body's next shape or no_index
    f32 radius; // from the recorded position to the farthest point
    u8 material = 0; // the number in the table
    ShapeType type = ShapeType::hull;
};
static_assert(sizeof(Shape) == 64);

// A static shape made of triangles that can have more than one contact surface.
[[nodiscard]] inline bool is_made_of_triangles(const Shape& shape) {
    return shape.type == ShapeType::mesh || shape.type == ShapeType::terrain;
}

} // namespace wimble::physics
