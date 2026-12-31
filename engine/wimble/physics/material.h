#pragma once

#include "wimble/core/types.h"
#include "wimble/physics/types.h"

#include <cmath>
#include <limits>

namespace wimble::physics {

[[nodiscard]] inline f32 combine(f32 a, f32 b, MaterialCombine rule_a, MaterialCombine rule_b) {
    f32 value = 0.0f;
    switch (rule_a > rule_b ? rule_a : rule_b) {
    case MaterialCombine::geometric_mean:
        value = std::sqrt(a * b);
        break;
    case MaterialCombine::average:
        value = (a + b) * 0.5f;
        break;
    case MaterialCombine::minimum:
        value = a < b ? a : b;
        break;
    case MaterialCombine::multiply:
        value = a * b;
        break;
    case MaterialCombine::maximum:
        value = a > b ? a : b;
        break;
    }
    // The product of two very large numbers overflows to infinity, and on a border surface the difference would be NaN.
    constexpr f32 largest = std::numeric_limits<f32>::max();
    return value < largest ? value : largest;
}

struct SurfaceMaterial {
    f32 friction;
    f32 restitution;
};
[[nodiscard]] inline SurfaceMaterial combine(const Material& a, const Material& b) {
    return {combine(a.friction, b.friction, a.friction_combine, b.friction_combine),
            combine(a.restitution, b.restitution, a.restitution_combine, b.restitution_combine)};
}

} // namespace wimble::physics
