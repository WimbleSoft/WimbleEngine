#pragma once

#include "wimble/core/types.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/hull.h"

// Where a point or convex body moving without rotation on a straight path first touches a single shape. The math is in
// 64 bits: between a 200 m floor and a 5 cm arm 32 bits cannot hold the millimeter.
namespace wimble::physics {

// The hull of the points with a margin of radius around it: one point for a sphere, two for a capsule, the corners for
// a hull.
struct Caster {
    DVec3 start; // in the world
    DVec3 direction; // unit
    f64 length;
    u32 point_count;
    f64 radius;
    DVec3 center; // which side of a triangle it is on is judged from here; this and the following are relative to start
    DVec3 lower; // including the radius
    DVec3 upper;
    // The check of a fast body: at a surface closer than radius at the start it stops half way. A body sliding on it
    // does not get stuck, one pressing in can never pass.
    bool shrinks;
    DVec3 points[Hull::vertex_capacity];
};

// A ray if the radius is 0. direction must be unit.
[[nodiscard]] Caster cast_sphere(const DVec3& start, const DVec3& direction, f64 length, f64 radius);
// type is sphere, capsule or hull. The radii are those of the shape, rotation must be unit.
[[nodiscard]] Caster cast_shape(ShapeType type, const RoundShape& round, const Hull* hull, const DVec3& start,
                                const Quat& rotation, const DVec3& direction, f64 length);

struct SurfaceHit {
    f64 distance;
    DVec3 position; // in the world, on the surface of the shape
    DVec3 normal; // outward from the shape; the opposite of the direction if it started inside
    u32 triangle; // on a shape made of triangles
};

// The first touch not farther than limit. One that starts inside the shape hits at distance 0. Triangles are one-sided:
// only what comes from the front hits. record is that of the shape's body.
[[nodiscard]] bool cast(const Caster& caster, const Shape& shape, const BodyRecord& record, f64 limit,
                        SurfaceHit& hit);
// Does caster touch the shape where it stands. Both sides of the triangles count, the inside of a mesh is hollow.
[[nodiscard]] bool is_touching(const Caster& caster, const Shape& shape, const BodyRecord& record);

} // namespace wimble::physics
