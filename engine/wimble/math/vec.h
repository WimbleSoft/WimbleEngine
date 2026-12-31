#pragma once

#include "wimble/core/types.h"

#include <cmath>

namespace wimble {

struct Vec3 {
    f32 x;
    f32 y;
    f32 z;
};

[[nodiscard]] inline Vec3 operator+(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
[[nodiscard]] inline Vec3 operator-(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
[[nodiscard]] inline Vec3 operator-(const Vec3& a) {
    return {-a.x, -a.y, -a.z};
}
[[nodiscard]] inline Vec3 operator*(const Vec3& a, f32 scale) {
    return {a.x * scale, a.y * scale, a.z * scale};
}
[[nodiscard]] inline f32 dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
[[nodiscard]] inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
[[nodiscard]] inline f32 length(const Vec3& a) {
    return std::sqrt(dot(a, a));
}
// The result for a zero vector is zero.
[[nodiscard]] inline Vec3 normalize(const Vec3& a) {
    const f32 size = length(a);
    if (!(size > 0.0f)) {
        return {0.0f, 0.0f, 0.0f};
    }
    return {a.x / size, a.y / size, a.z / size};
}

// World position. Computations use the difference of two positions, in 32 bits; only queries stay in 64 bits.
struct DVec3 {
    f64 x;
    f64 y;
    f64 z;
};

[[nodiscard]] inline DVec3 operator+(const DVec3& a, const Vec3& b) {
    return {a.x + static_cast<f64>(b.x), a.y + static_cast<f64>(b.y), a.z + static_cast<f64>(b.z)};
}
[[nodiscard]] inline DVec3 operator-(const DVec3& a, const DVec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
[[nodiscard]] inline DVec3 operator+(const DVec3& a, const DVec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
[[nodiscard]] inline DVec3 operator*(const DVec3& a, f64 scale) {
    return {a.x * scale, a.y * scale, a.z * scale};
}
[[nodiscard]] inline f64 dot(const DVec3& a, const DVec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
[[nodiscard]] inline DVec3 cross(const DVec3& a, const DVec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
[[nodiscard]] inline f64 length(const DVec3& a) {
    return std::sqrt(dot(a, a));
}
[[nodiscard]] inline DVec3 to_dvec3(const Vec3& a) {
    return {static_cast<f64>(a.x), static_cast<f64>(a.y), static_cast<f64>(a.z)};
}
[[nodiscard]] inline Vec3 to_vec3(const DVec3& a) {
    return {static_cast<f32>(a.x), static_cast<f32>(a.y), static_cast<f32>(a.z)};
}

// Eight vectors side by side. W is f32x8 or f32x8_ref from core/simd.h.
template <class W>
struct Vec3W {
    W x;
    W y;
    W z;
};

template <class W>
[[nodiscard]] Vec3W<W> operator+(const Vec3W<W>& a, const Vec3W<W>& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
template <class W>
[[nodiscard]] Vec3W<W> operator-(const Vec3W<W>& a, const Vec3W<W>& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
template <class W>
[[nodiscard]] Vec3W<W> operator*(const Vec3W<W>& a, const W& scale) {
    return {a.x * scale, a.y * scale, a.z * scale};
}
// dot and cross use FMA: their last bits can differ from Vec3's.
template <class W>
[[nodiscard]] W dot(const Vec3W<W>& a, const Vec3W<W>& b) {
    return fma(a.z, b.z, fma(a.y, b.y, a.x * b.x));
}
template <class W>
[[nodiscard]] Vec3W<W> cross(const Vec3W<W>& a, const Vec3W<W>& b) {
    return {fnma(a.z, b.y, a.y * b.z), fnma(a.x, b.z, a.z * b.x), fnma(a.y, b.x, a.x * b.y)};
}

} // namespace wimble
