#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/math/vec.h"

// Sekiz cismi yan yana işleyen çekirdeklerin ortak parçaları. W, f32x8 ya da f32x8_ref.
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

// q birim olmalı.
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

template <class T>
[[nodiscard]] const f32* as_floats(const T& value) {
    return reinterpret_cast<const f32*>(&value);
}
template <class T>
[[nodiscard]] f32* as_floats(T& value) {
    return reinterpret_cast<f32*>(&value);
}

// address(şerit), o şeridin sekiz ardışık float'ının adresi. rows[k], bütün şeritlerin k. float'ı olur.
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
// load_rows'un tersi. rows bozulur.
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

} // namespace wimble::physics
