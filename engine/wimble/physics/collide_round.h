#pragma once

#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/hull.h"

namespace wimble::physics {

// Şeklin kökünden en uzak noktasına.
[[nodiscard]] inline f32 outer_radius(const Shape& shape) {
    return shape.type == ShapeType::hull ? shape.hull->radius : shape.round.radius + shape.round.half_height;
}
[[nodiscard]] inline f32 inner_radius(const Shape& shape) {
    return shape.type == ShapeType::hull ? shape.hull->inner_radius : shape.round.radius;
}

// En az biri küre ya da kapsül olan çift. rotation ve position, B şeklinin A şekline göre duruşudur; gövdelerdeki
// yerlerine bakılmaz. contact_margin'e kadar temas kurar, uzaktaysa dönen separation gerçek uzaklığı aşmaz.
[[nodiscard]] HullContact collide_round_shapes(const Shape& a, const Shape& b, const Quat& rotation,
                                               const Vec3& position);

} // namespace wimble::physics
