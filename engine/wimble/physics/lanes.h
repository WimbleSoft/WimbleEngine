#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/math/vec.h"

// The shared pieces of the kernels that process eight bodies side by side. W is f32x8 or f32x8_ref.
namespace wimble::physics {

template <class W>
struct QuatW {
    W x;
    W y;
    W z;
    W w;
};

template <class W>
struct Mat3W {
    Vec3W<W> cx;
    Vec3W<W> cy;
    Vec3W<W> cz;
};

template <class W>
struct SymmetricW {
    W xx;
    W yy;
    W zz;
    W xy;
    W xz;
    W yz;
};

template <class W>
[[nodiscard]] Vec3W<W> operator*(const Mat3W<W>& m, const Vec3W<W>& v) {
    return {fma(m.cz.x, v.z, fma(m.cy.x, v.y, m.cx.x * v.x)), fma(m.cz.y, v.z, fma(m.cy.y, v.y, m.cx.y * v.x)),
            fma(m.cz.z, v.z, fma(m.cy.z, v.y, m.cx.z * v.x))};
}
template <class W>
[[nodiscard]] Vec3W<W> operator*(const SymmetricW<W>& m, const Vec3W<W>& v) {
    return {fma(m.xz, v.z, fma(m.xy, v.y, m.xx * v.x)), fma(m.yz, v.z, fma(m.yy, v.y, m.xy * v.x)),
            fma(m.zz, v.z, fma(m.yz, v.y, m.xz * v.x))};
}

// a + b * scale
template <class W>
[[nodiscard]] Vec3W<W> add_scaled(const Vec3W<W>& a, const Vec3W<W>& b, const W& scale) {
    return {fma(b.x, scale, a.x), fma(b.y, scale, a.y), fma(b.z, scale, a.z)};
}
// a - b * scale
template <class W>
[[nodiscard]] Vec3W<W> subtract_scaled(const Vec3W<W>& a, const Vec3W<W>& b, const W& scale) {
    return {fnma(b.x, scale, a.x), fnma(b.y, scale, a.y), fnma(b.z, scale, a.z)};
}

// q must be unit.
template <class W>
[[nodiscard]] Mat3W<W> matrix_from(const QuatW<W>& q) {
    const W one = splat<W>(1.0f);
    const W x2 = q.x + q.x;
    const W y2 = q.y + q.y;
    const W z2 = q.z + q.z;
    const W xx = q.x * x2;
    const W yy = q.y * y2;
    const W zz = q.z * z2;
    const W xy = q.x * y2;
    const W xz = q.x * z2;
    const W yz = q.y * z2;
    const W wx = q.w * x2;
    const W wy = q.w * y2;
    const W wz = q.w * z2;
    return {{one - (yy + zz), xy + wz, xz - wy}, {xy - wz, one - (xx + zz), yz + wx}, {xz + wy, yz - wx, one - (xx + yy)}};
}

// Rotates by b first, then by a.
template <class W>
[[nodiscard]] QuatW<W> operator*(const QuatW<W>& a, const QuatW<W>& b) {
    return {fnma(a.z, b.y, fma(a.y, b.z, fma(a.x, b.w, a.w * b.x))),
            fma(a.z, b.x, fma(a.y, b.w, fnma(a.x, b.z, a.w * b.y))),
            fma(a.z, b.w, fnma(a.y, b.x, fma(a.x, b.y, a.w * b.z))),
            fnma(a.z, b.z, fnma(a.y, b.y, fnma(a.x, b.x, a.w * b.w)))};
}
// q must be unit.
template <class W>
[[nodiscard]] Vec3W<W> rotate(const QuatW<W>& q, const Vec3W<W>& v) {
    const Vec3W<W> axis{q.x, q.y, q.z};
    const Vec3W<W> half = cross(axis, v);
    const Vec3W<W> twice = half + half;
    return add_scaled(v, twice, q.w) + cross(axis, twice);
}

// 0 if value is zero or negative: an empty lane where neither side can be pushed.
template <class W>
[[nodiscard]] W inverse_or_zero(const W& value) {
    const W zero = splat<W>(0.0f);
    return select(less(zero, value), splat<W>(1.0f) / value, zero);
}

template <class T>
[[nodiscard]] const f32* as_floats(const T& value) {
    return reinterpret_cast<const f32*>(&value);
}
template <class T>
[[nodiscard]] f32* as_floats(T& value) {
    return reinterpret_cast<f32*>(&value);
}

// address(lane) is the address of eight consecutive floats of that lane. rows[k] becomes the k-th float of all lanes.
template <class W, class Address>
void load_rows(W (&rows)[8], const Address& address) {
    rows[0] = load<W>(address(0));
    rows[1] = load<W>(address(1));
    rows[2] = load<W>(address(2));
    rows[3] = load<W>(address(3));
    rows[4] = load<W>(address(4));
    rows[5] = load<W>(address(5));
    rows[6] = load<W>(address(6));
    rows[7] = load<W>(address(7));
    transpose8x8(rows);
}
// The inverse of load_rows. rows is overwritten.
template <class W, class Address>
void store_rows(W (&rows)[8], const Address& address) {
    transpose8x8(rows);
    store(address(0), rows[0]);
    store(address(1), rows[1]);
    store(address(2), rows[2]);
    store(address(3), rows[3]);
    store(address(4), rows[4]);
    store(address(5), rows[5]);
    store(address(6), rows[6]);
    store(address(7), rows[7]);
}

// The velocities of eight bodies.
template <class W>
struct Motion {
    Vec3W<W> linear;
    Vec3W<W> angular;
    W kept[2]; // the other fields of SolverBody in the same 8-wide register
};

template <class W>
[[nodiscard]] Motion<W> load_motion(const SolverBody* bodies, const u32 (&index)[8]) {
    W rows[8];
    load_rows(rows, [&](u32 lane) { return as_floats(bodies[index[lane]]); });
    return {{rows[0], rows[1], rows[2]}, {rows[3], rows[4], rows[5]}, {rows[6], rows[7]}};
}

// Only the bodies of the lanes in lanes are written.
template <class W>
void store_motion(SolverBody* bodies, const u32 (&index)[8], u32 lanes, const Motion<W>& motion) {
    if (lanes == 0) {
        return;
    }
    W rows[8] = {motion.linear.x,  motion.linear.y,  motion.linear.z, motion.angular.x,
                 motion.angular.y, motion.angular.z, motion.kept[0],  motion.kept[1]};
    transpose8x8(rows);
    for (u32 lane = 0; lane < 8; ++lane) {
        if (((lanes >> lane) & 1) != 0) {
            store(as_floats(bodies[index[lane]]), rows[lane]);
        }
    }
}

template <class W>
void load_inertia(const BodyInertia* inertias, const u32 (&index)[8], W& inverse_mass, SymmetricW<W>& inverse_inertia) {
    W rows[8];
    load_rows(rows, [&](u32 lane) { return as_floats(inertias[index[lane]]); });
    inverse_mass = rows[0];
    inverse_inertia = {rows[1], rows[2], rows[3], rows[4], rows[5], rows[6]};
}

} // namespace wimble::physics
