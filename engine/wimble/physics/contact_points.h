#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"

#include <cmath>
#include <utility>

namespace wimble::physics {

inline constexpr f32 depth_tolerance = 0.0005f;

// At most four points to keep on a surface. The deepest point always stays, the others are chosen to make the area
// largest. position_of(i) is the place of point i. Returns the number chosen.
template <class PositionOf>
u32 choose_points(const PositionOf& position_of, const f32* separations, u32 count, const Vec3& normal,
                  u32 (&chosen)[4]) {
    constexpr f32 min_area = 1e-8f;
    if (count <= 4) {
        for (u32 i = 0; i < count; ++i) {
            chosen[i] = i;
        }
        return count;
    }
    const auto area = [&](u32 p, u32 q, u32 r) {
        return dot(normal, cross(position_of(q) - position_of(p), position_of(r) - position_of(p)));
    };

    u32 a = 0;
    for (u32 i = 1; i < count; ++i) {
        if (separations[i] < separations[a] - depth_tolerance) {
            a = i;
        }
    }
    u32 b = a;
    f32 farthest = 0.0f;
    for (u32 i = 0; i < count; ++i) {
        const Vec3 difference = position_of(i) - position_of(a);
        const f32 square = dot(difference, difference);
        if (square > farthest) {
            farthest = square;
            b = i;
        }
    }
    chosen[0] = a;
    if (b == a) {
        return 1;
    }
    chosen[1] = b;

    u32 c = a;
    f32 largest = min_area;
    for (u32 i = 0; i < count; ++i) {
        const f32 size = std::abs(area(a, b, i));
        if (size > largest) {
            largest = size;
            c = i;
        }
    }
    if (c == a) {
        return 2;
    }
    chosen[2] = c;

    if (area(a, b, c) < 0.0f) {
        std::swap(a, b);
    }
    u32 d = a;
    f32 outside = min_area;
    for (u32 i = 0; i < count; ++i) {
        const f32 sides[3] = {-area(a, b, i), -area(b, c, i), -area(c, a, i)};
        for (const f32 side : sides) {
            if (side > outside) {
                outside = side;
                d = i;
            }
        }
    }
    if (d == a) {
        return 3;
    }
    chosen[3] = d;
    return 4;
}

} // namespace wimble::physics
