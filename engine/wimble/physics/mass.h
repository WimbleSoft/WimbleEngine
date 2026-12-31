#pragma once

#include "wimble/math/mat3.h"
#include "wimble/physics/types.h"

namespace wimble::physics {

struct MassProperties {
    f32 mass;
    Vec3 center; // relative to the body's origin
    Mat3 inertia; // relative to the center of mass, in the body's axes
};

[[nodiscard]] MassProperties shape_mass(const ShapeDesc& shape);
// count is at least 1, at most max_shapes_per_body. Overlapping parts count twice.
[[nodiscard]] MassProperties body_mass(const ShapeDesc* shapes, u32 count);

} // namespace wimble::physics
