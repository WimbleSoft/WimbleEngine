#pragma once

#include "wimble/math/mat3.h"
#include "wimble/physics/types.h"

namespace wimble::physics {

struct MassProperties {
    f32 mass;
    Vec3 center; // gövdenin köküne göre
    Mat3 inertia; // ağırlık merkezine göre, gövdenin eksenlerinde
};

[[nodiscard]] MassProperties shape_mass(const ShapeDesc& shape);
// count en az 1, en çok max_shapes_per_body. Üst üste binen kısımlar iki kez sayılır.
[[nodiscard]] MassProperties body_mass(const ShapeDesc* shapes, u32 count);

} // namespace wimble::physics
