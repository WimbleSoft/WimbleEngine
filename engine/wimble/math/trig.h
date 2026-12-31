#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"

#include <cmath>

// The sin, cos and atan2 of the C library can change with version and processor, the ones here use only the four basic
// operations. The polynomial coefficients are from the single precision version of Cephes.
namespace wimble {

struct SinCos {
    f32 sin;
    f32 cos;
};

// In [-2 pi, 2 pi] the error is at most 1e-6. |radians| must be at most 8192.
[[nodiscard]] inline SinCos sin_cos(f32 radians) {
    WIMBLE_ASSERT(std::abs(radians) <= 8192.0f, "angle out of range: %g", static_cast<f64>(radians));
    const f32 turns = radians * 0.636619772f; // 2 / pi
    const i32 quadrant = static_cast<i32>(turns + (turns >= 0.0f ? 0.5f : -0.5f));
    const f32 k = static_cast<f32>(quadrant);
    // pi / 2 is subtracted in three parts: the products of the first two with k are not rounded.
    const f32 r = ((radians - k * 1.5703125f) - k * 4.837512969970703125e-4f) - k * 7.54978995489188216e-8f;
    const f32 z = r * r;
    const f32 s = ((-1.9515295891e-4f * z + 8.3321608736e-3f) * z - 1.6666654611e-1f) * z * r + r;
    const f32 c =
        ((2.443315711809948e-5f * z - 1.388731625493765e-3f) * z + 4.166664568298827e-2f) * z * z - 0.5f * z + 1.0f;
    switch (static_cast<u32>(quadrant) & 3u) {
    case 0:
        return {s, c};
    case 1:
        return {c, -s};
    case 2:
        return {-s, -c};
    default:
        return {-c, s};
    }
}

// The error is at most 1e-5 radians. The result is in [-pi, pi], 0 if both inputs are zero.
[[nodiscard]] inline f32 atan2_approx(f32 y, f32 x) {
    constexpr f32 pi = 3.14159265f;
    const f32 ax = std::abs(x);
    const f32 ay = std::abs(y);
    const f32 lower = ay < ax ? ay : ax;
    const f32 upper = ay < ax ? ax : ay;
    if (upper == 0.0f) {
        return 0.0f;
    }
    // When the ratio exceeds tan(pi / 8) it is expanded around pi / 4, the polynomial only sees small values.
    const bool shifted = lower > upper * 0.414213562f;
    const f32 t = shifted ? (lower - upper) / (lower + upper) : lower / upper;
    const f32 z = t * t;
    f32 angle =
        (((8.05374449538e-2f * z - 1.38776856032e-1f) * z + 1.99777106478e-1f) * z - 3.33329491539e-1f) * z * t + t;
    if (shifted) {
        angle += pi * 0.25f;
    }
    if (ay > ax) {
        angle = pi * 0.5f - angle;
    }
    if (x < 0.0f) {
        angle = pi - angle;
    }
    return std::copysign(angle, y);
}

} // namespace wimble
