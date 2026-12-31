#pragma once

#include "wimble/math/mat3.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/mesh.h"

#include <cmath>

namespace wimble::physics {

// From the shape's origin to its farthest point.
[[nodiscard]] inline f32 outer_radius(const Shape& shape) {
    if (shape.type == ShapeType::mesh) {
        return shape.mesh->radius;
    }
    return shape.type == ShapeType::hull ? shape.hull->radius : shape.round.radius + shape.round.half_height;
}
// The sphere around the shape, centered where its box is.
[[nodiscard]] inline f32 bounds_radius(const Shape& shape) {
    if (shape.type == ShapeType::mesh) {
        return length(shape.mesh->bounds_extent);
    }
    return shape.type == ShapeType::hull ? shape.hull->bounds_radius : shape.round.radius + shape.round.half_height;
}
[[nodiscard]] inline f32 inner_radius(const Shape& shape) {
    if (is_made_of_triangles(shape)) {
        return 1e30f; // it has no inside, the other shape sets the limit
    }
    return shape.type == ShapeType::hull ? shape.hull->inner_radius : shape.round.radius;
}

struct RelativeBounds {
    Vec3 center;
    Vec3 extent;
};
// A tight box relative to the body's record, in world axes. rotation is the body's rotation. The box of a terrain is
// its tile's.
[[nodiscard]] inline RelativeBounds relative_bounds(const Shape& shape, const Quat& rotation) {
    const Vec3 center = rotate(rotation, shape.offset);
    if (shape.type == ShapeType::hull || shape.type == ShapeType::mesh) {
        const Mat3 turn = mat3_from_quat(rotation * shape.rotation);
        const bool is_hull = shape.type == ShapeType::hull;
        const Vec3 e = is_hull ? shape.hull->bounds_extent : shape.mesh->bounds_extent;
        return {center + turn * (is_hull ? shape.hull->bounds_center : shape.mesh->bounds_center),
                {std::abs(turn.cx.x) * e.x + std::abs(turn.cy.x) * e.y + std::abs(turn.cz.x) * e.z,
                 std::abs(turn.cx.y) * e.x + std::abs(turn.cy.y) * e.y + std::abs(turn.cz.y) * e.z,
                 std::abs(turn.cx.z) * e.x + std::abs(turn.cy.z) * e.y + std::abs(turn.cz.z) * e.z}};
    }
    const Vec3 core = rotate(rotation * shape.rotation, Vec3{0.0f, shape.round.half_height, 0.0f});
    const f32 r = shape.round.radius;
    return {center, {std::abs(core.x) + r, std::abs(core.y) + r, std::abs(core.z) + r}};
}

// A pair where at least one is a sphere or a capsule. rotation and position are the pose of shape B relative to shape
// A; their places in the bodies are not considered. Makes contacts up to contact_margin, beyond that the returned
// separation does not exceed the true distance.
[[nodiscard]] HullContact collide_round_shapes(const Shape& a, const Shape& b, const Quat& rotation,
                                               const Vec3& position);

} // namespace wimble::physics
