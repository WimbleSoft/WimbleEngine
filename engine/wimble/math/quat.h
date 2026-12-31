#pragma once

#include "wimble/math/vec.h"

namespace wimble {

// w is the real part. A quaternion that describes a rotation has unit length.
struct Quat {
    f32 x;
    f32 y;
    f32 z;
    f32 w;
};

// Rotates by b first, then by a.
[[nodiscard]] inline Quat operator*(const Quat& a, const Quat& b) {
    return {
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    };
}
[[nodiscard]] inline Quat conjugate(const Quat& q) {
    return {-q.x, -q.y, -q.z, q.w};
}
[[nodiscard]] inline f32 length(const Quat& q) {
    return std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
}
// The result for a zero quaternion is zero.
[[nodiscard]] inline Quat normalize(const Quat& q) {
    const f32 size = length(q);
    if (!(size > 0.0f)) {
        return {0.0f, 0.0f, 0.0f, 0.0f};
    }
    return {q.x / size, q.y / size, q.z / size, q.w / size};
}
// q must be unit.
[[nodiscard]] inline Vec3 rotate(const Quat& q, const Vec3& v) {
    const Vec3 axis{q.x, q.y, q.z};
    const Vec3 twice = cross(axis, v) * 2.0f;
    return v + twice * q.w + cross(axis, twice);
}
// The angular velocity is in world axes, radians per second. A first order step: if the angle turned is theta the error
// is theta^3 / 12.
[[nodiscard]] inline Quat integrate(const Quat& q, const Vec3& angular_velocity, f32 dt) {
    const Vec3 half = angular_velocity * (0.5f * dt);
    const Quat change = Quat{half.x, half.y, half.z, 0.0f} * q;
    return normalize(Quat{q.x + change.x, q.y + change.y, q.z + change.z, q.w + change.w});
}

} // namespace wimble
