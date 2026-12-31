#pragma once

#include "wimble/core/assert.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"

namespace wimble {

// Columns.
struct Mat3 {
    Vec3 cx;
    Vec3 cy;
    Vec3 cz;
};

[[nodiscard]] inline Vec3 operator*(const Mat3& m, const Vec3& v) {
    return m.cx * v.x + m.cy * v.y + m.cz * v.z;
}
[[nodiscard]] inline Mat3 operator*(const Mat3& a, const Mat3& b) {
    return {a * b.cx, a * b.cy, a * b.cz};
}
[[nodiscard]] inline Mat3 transpose(const Mat3& m) {
    return {{m.cx.x, m.cy.x, m.cz.x}, {m.cx.y, m.cy.y, m.cz.y}, {m.cx.z, m.cy.z, m.cz.z}};
}
// q must be unit.
[[nodiscard]] inline Mat3 mat3_from_quat(const Quat& q) {
    const f32 xx = q.x * q.x;
    const f32 yy = q.y * q.y;
    const f32 zz = q.z * q.z;
    const f32 xy = q.x * q.y;
    const f32 xz = q.x * q.z;
    const f32 yz = q.y * q.z;
    const f32 wx = q.w * q.x;
    const f32 wy = q.w * q.y;
    const f32 wz = q.w * q.z;
    return {
        {1.0f - 2.0f * (yy + zz), 2.0f * (xy + wz), 2.0f * (xz - wy)},
        {2.0f * (xy - wz), 1.0f - 2.0f * (xx + zz), 2.0f * (yz + wx)},
        {2.0f * (xz + wy), 2.0f * (yz - wx), 1.0f - 2.0f * (xx + yy)},
    };
}
// m must be symmetric and have an inverse, only its upper triangle is read.
[[nodiscard]] inline Mat3 inverse_symmetric(const Mat3& m) {
    // In the inertia of a long thin body the difference of the products loses its meaning in 32 bits.
    const f64 xx = m.cx.x;
    const f64 xy = m.cy.x;
    const f64 xz = m.cz.x;
    const f64 yy = m.cy.y;
    const f64 yz = m.cz.y;
    const f64 zz = m.cz.z;
    const f64 c_xx = yy * zz - yz * yz;
    const f64 c_xy = xz * yz - xy * zz;
    const f64 c_xz = xy * yz - xz * yy;
    const f64 determinant = xx * c_xx + xy * c_xy + xz * c_xz;
    WIMBLE_ASSERT(determinant != 0.0, "matrix has no inverse");
    const f64 scale = 1.0 / determinant;
    const f32 i_xx = static_cast<f32>(c_xx * scale);
    const f32 i_xy = static_cast<f32>(c_xy * scale);
    const f32 i_xz = static_cast<f32>(c_xz * scale);
    const f32 i_yy = static_cast<f32>((xx * zz - xz * xz) * scale);
    const f32 i_yz = static_cast<f32>((xy * xz - xx * yz) * scale);
    const f32 i_zz = static_cast<f32>((xx * yy - xy * xy) * scale);
    return {{i_xx, i_xy, i_xz}, {i_xy, i_yy, i_yz}, {i_xz, i_yz, i_zz}};
}

} // namespace wimble
