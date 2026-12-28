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

// Şeklin kökünden en uzak noktasına.
[[nodiscard]] inline f32 outer_radius(const Shape& shape) {
    if (shape.type == ShapeType::mesh) {
        return shape.mesh->radius;
    }
    return shape.type == ShapeType::hull ? shape.hull->radius : shape.round.radius + shape.round.half_height;
}
// Şekli saran, ortası kutusununkinde olan küre.
[[nodiscard]] inline f32 bounds_radius(const Shape& shape) {
    if (shape.type == ShapeType::mesh) {
        return length(shape.mesh->bounds_extent);
    }
    return shape.type == ShapeType::hull ? shape.hull->bounds_radius : shape.round.radius + shape.round.half_height;
}
[[nodiscard]] inline f32 inner_radius(const Shape& shape) {
    if (is_made_of_triangles(shape)) {
        return 1e30f; // içi yok, sınırı öbür şekil belirler
    }
    return shape.type == ShapeType::hull ? shape.hull->inner_radius : shape.round.radius;
}

struct RelativeBounds {
    Vec3 center;
    Vec3 extent;
};
// Gövdenin kaydına göre dar kutu, dünya eksenlerinde. rotation gövdenin dönüşü. Arazinin kutusu karonunkidir.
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

// En az biri küre ya da kapsül olan çift. rotation ve position, B şeklinin A şekline göre duruşudur; gövdelerdeki
// yerlerine bakılmaz. contact_margin'e kadar temas kurar, uzaktaysa dönen separation gerçek uzaklığı aşmaz.
[[nodiscard]] HullContact collide_round_shapes(const Shape& a, const Shape& b, const Quat& rotation,
                                               const Vec3& position);

} // namespace wimble::physics
