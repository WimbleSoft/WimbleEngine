#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/types.h"

#include <bit>
#include <cmath>

#if defined(WIMBLE_X64)
#if !defined(__AVX2__)
#error "x64 builds need /arch:AVX2 (Clang: -mavx2 -mfma)"
#endif
#include <immintrin.h>
#else
#include <arm_neon.h>
#endif

// Eight floats. f32x8 uses the processor's registers, f32x8_ref a plain array. The free functions of both have the same
// names, kernels are written with template <class W>: load<W>(p), splat<W>(v), typename W::Mask.
// On x64 the two types give the same result bit for bit (except for the bits of a NaN).
namespace wimble {

// Stops with WIMBLE_CHECK if AVX2, FMA or the operating system's YMM support is missing. Always passes on ARM64.
void check_cpu_features();

inline constexpr usize simd_alignment = 32;

template <class W>
[[nodiscard]] W load(const f32* source);
// source must be aligned to simd_alignment.
template <class W>
[[nodiscard]] W load_aligned(const f32* source);
template <class W>
[[nodiscard]] W splat(f32 value);

namespace detail {

[[nodiscard]] inline bool is_simd_aligned(const f32* address) {
    return reinterpret_cast<std::uintptr_t>(address) % simd_alignment == 0;
}

} // namespace detail

// --- Plain array ---

struct alignas(simd_alignment) m32x8_ref {
    u32 lane[8]; // 0 or all bits 1
};

struct alignas(simd_alignment) f32x8_ref {
    using Mask = m32x8_ref;
    f32 lane[8];
};

namespace detail {

template <class F>
[[nodiscard]] f32x8_ref make_lanes(const F& lane_value) {
    f32x8_ref result{};
    for (usize i = 0; i < 8; ++i) {
        result.lane[i] = lane_value(i);
    }
    return result;
}

template <class F>
[[nodiscard]] m32x8_ref make_mask(const F& lane_value) {
    m32x8_ref result{};
    for (usize i = 0; i < 8; ++i) {
        result.lane[i] = lane_value(i) ? ~u32{0} : u32{0};
    }
    return result;
}

} // namespace detail

template <>
[[nodiscard]] inline f32x8_ref load<f32x8_ref>(const f32* source) {
    return detail::make_lanes([&](usize i) { return source[i]; });
}
template <>
[[nodiscard]] inline f32x8_ref load_aligned<f32x8_ref>(const f32* source) {
    WIMBLE_ASSERT(detail::is_simd_aligned(source), "load_aligned needs 32 byte alignment");
    return load<f32x8_ref>(source);
}
template <>
[[nodiscard]] inline f32x8_ref splat<f32x8_ref>(f32 value) {
    return detail::make_lanes([&](usize) { return value; });
}
inline void store(f32* target, f32x8_ref value) {
    for (usize i = 0; i < 8; ++i) {
        target[i] = value.lane[i];
    }
}

[[nodiscard]] inline f32x8_ref operator+(f32x8_ref a, f32x8_ref b) {
    return detail::make_lanes([&](usize i) { return a.lane[i] + b.lane[i]; });
}
[[nodiscard]] inline f32x8_ref operator-(f32x8_ref a, f32x8_ref b) {
    return detail::make_lanes([&](usize i) { return a.lane[i] - b.lane[i]; });
}
[[nodiscard]] inline f32x8_ref operator*(f32x8_ref a, f32x8_ref b) {
    return detail::make_lanes([&](usize i) { return a.lane[i] * b.lane[i]; });
}
[[nodiscard]] inline f32x8_ref operator/(f32x8_ref a, f32x8_ref b) {
    return detail::make_lanes([&](usize i) { return a.lane[i] / b.lane[i]; });
}
[[nodiscard]] inline f32x8_ref neg(f32x8_ref a) {
    return detail::make_lanes([&](usize i) { return std::bit_cast<f32>(std::bit_cast<u32>(a.lane[i]) ^ 0x80000000u); });
}
[[nodiscard]] inline f32x8_ref abs(f32x8_ref a) {
    return detail::make_lanes([&](usize i) { return std::bit_cast<f32>(std::bit_cast<u32>(a.lane[i]) & 0x7FFFFFFFu); });
}
// min and max follow the AVX rule: the second input if the comparison is false (NaN, equal zeros).
[[nodiscard]] inline f32x8_ref min(f32x8_ref a, f32x8_ref b) {
    return detail::make_lanes([&](usize i) { return a.lane[i] < b.lane[i] ? a.lane[i] : b.lane[i]; });
}
[[nodiscard]] inline f32x8_ref max(f32x8_ref a, f32x8_ref b) {
    return detail::make_lanes([&](usize i) { return a.lane[i] > b.lane[i] ? a.lane[i] : b.lane[i]; });
}
[[nodiscard]] inline f32x8_ref sqrt(f32x8_ref a) {
    return detail::make_lanes([&](usize i) { return std::sqrt(a.lane[i]); });
}
// a * b + c, a single rounding.
[[nodiscard]] inline f32x8_ref fma(f32x8_ref a, f32x8_ref b, f32x8_ref c) {
    return detail::make_lanes([&](usize i) { return std::fma(a.lane[i], b.lane[i], c.lane[i]); });
}
// c - a * b, a single rounding.
[[nodiscard]] inline f32x8_ref fnma(f32x8_ref a, f32x8_ref b, f32x8_ref c) {
    return detail::make_lanes([&](usize i) { return std::fma(-a.lane[i], b.lane[i], c.lane[i]); });
}

[[nodiscard]] inline m32x8_ref less(f32x8_ref a, f32x8_ref b) {
    return detail::make_mask([&](usize i) { return a.lane[i] < b.lane[i]; });
}
[[nodiscard]] inline m32x8_ref less_equal(f32x8_ref a, f32x8_ref b) {
    return detail::make_mask([&](usize i) { return a.lane[i] <= b.lane[i]; });
}
[[nodiscard]] inline m32x8_ref equal(f32x8_ref a, f32x8_ref b) {
    return detail::make_mask([&](usize i) { return a.lane[i] == b.lane[i]; });
}
[[nodiscard]] inline m32x8_ref mask_and(m32x8_ref a, m32x8_ref b) {
    return detail::make_mask([&](usize i) { return (a.lane[i] & b.lane[i]) != 0; });
}
[[nodiscard]] inline m32x8_ref mask_or(m32x8_ref a, m32x8_ref b) {
    return detail::make_mask([&](usize i) { return (a.lane[i] | b.lane[i]) != 0; });
}
[[nodiscard]] inline m32x8_ref mask_not(m32x8_ref a) {
    return detail::make_mask([&](usize i) { return a.lane[i] == 0; });
}
// a where the mask is on, b where it is off.
[[nodiscard]] inline f32x8_ref select(m32x8_ref mask, f32x8_ref a, f32x8_ref b) {
    return detail::make_lanes([&](usize i) { return mask.lane[i] != 0 ? a.lane[i] : b.lane[i]; });
}
// Bit i is lane i.
[[nodiscard]] inline u32 bits(m32x8_ref mask) {
    u32 result = 0;
    for (u32 i = 0; i < 8; ++i) {
        result |= (mask.lane[i] & 1u) << i;
    }
    return result;
}
[[nodiscard]] inline bool any(m32x8_ref mask) {
    return bits(mask) != 0;
}

inline void transpose8x8(f32x8_ref (&rows)[8]) {
    for (usize i = 0; i < 8; ++i) {
        for (usize j = i + 1; j < 8; ++j) {
            const f32 kept = rows[i].lane[j];
            rows[i].lane[j] = rows[j].lane[i];
            rows[j].lane[i] = kept;
        }
    }
}

#if defined(WIMBLE_X64)

// --- AVX2 ---

struct m32x8 {
    __m256 v;
};

struct f32x8 {
    using Mask = m32x8;
    __m256 v;
};

template <>
[[nodiscard]] inline f32x8 load<f32x8>(const f32* source) {
    return {_mm256_loadu_ps(source)};
}
template <>
[[nodiscard]] inline f32x8 load_aligned<f32x8>(const f32* source) {
    WIMBLE_ASSERT(detail::is_simd_aligned(source), "load_aligned needs 32 byte alignment");
    return {_mm256_load_ps(source)};
}
template <>
[[nodiscard]] inline f32x8 splat<f32x8>(f32 value) {
    return {_mm256_set1_ps(value)};
}
inline void store(f32* target, f32x8 value) {
    _mm256_storeu_ps(target, value.v);
}

[[nodiscard]] inline f32x8 operator+(f32x8 a, f32x8 b) {
    return {_mm256_add_ps(a.v, b.v)};
}
[[nodiscard]] inline f32x8 operator-(f32x8 a, f32x8 b) {
    return {_mm256_sub_ps(a.v, b.v)};
}
[[nodiscard]] inline f32x8 operator*(f32x8 a, f32x8 b) {
    return {_mm256_mul_ps(a.v, b.v)};
}
[[nodiscard]] inline f32x8 operator/(f32x8 a, f32x8 b) {
    return {_mm256_div_ps(a.v, b.v)};
}
[[nodiscard]] inline f32x8 neg(f32x8 a) {
    return {_mm256_xor_ps(a.v, _mm256_set1_ps(-0.0f))};
}
[[nodiscard]] inline f32x8 abs(f32x8 a) {
    return {_mm256_andnot_ps(_mm256_set1_ps(-0.0f), a.v)};
}
[[nodiscard]] inline f32x8 min(f32x8 a, f32x8 b) {
    return {_mm256_min_ps(a.v, b.v)};
}
[[nodiscard]] inline f32x8 max(f32x8 a, f32x8 b) {
    return {_mm256_max_ps(a.v, b.v)};
}
[[nodiscard]] inline f32x8 sqrt(f32x8 a) {
    return {_mm256_sqrt_ps(a.v)};
}
[[nodiscard]] inline f32x8 fma(f32x8 a, f32x8 b, f32x8 c) {
    return {_mm256_fmadd_ps(a.v, b.v, c.v)};
}
[[nodiscard]] inline f32x8 fnma(f32x8 a, f32x8 b, f32x8 c) {
    return {_mm256_fnmadd_ps(a.v, b.v, c.v)};
}

[[nodiscard]] inline m32x8 less(f32x8 a, f32x8 b) {
    return {_mm256_cmp_ps(a.v, b.v, _CMP_LT_OQ)};
}
[[nodiscard]] inline m32x8 less_equal(f32x8 a, f32x8 b) {
    return {_mm256_cmp_ps(a.v, b.v, _CMP_LE_OQ)};
}
[[nodiscard]] inline m32x8 equal(f32x8 a, f32x8 b) {
    return {_mm256_cmp_ps(a.v, b.v, _CMP_EQ_OQ)};
}
[[nodiscard]] inline m32x8 mask_and(m32x8 a, m32x8 b) {
    return {_mm256_and_ps(a.v, b.v)};
}
[[nodiscard]] inline m32x8 mask_or(m32x8 a, m32x8 b) {
    return {_mm256_or_ps(a.v, b.v)};
}
[[nodiscard]] inline m32x8 mask_not(m32x8 a) {
    return {_mm256_xor_ps(a.v, _mm256_castsi256_ps(_mm256_set1_epi32(-1)))};
}
[[nodiscard]] inline f32x8 select(m32x8 mask, f32x8 a, f32x8 b) {
    return {_mm256_blendv_ps(b.v, a.v, mask.v)};
}
[[nodiscard]] inline u32 bits(m32x8 mask) {
    return static_cast<u32>(_mm256_movemask_ps(mask.v));
}
[[nodiscard]] inline bool any(m32x8 mask) {
    return bits(mask) != 0;
}

inline void transpose8x8(f32x8 (&rows)[8]) {
    const __m256 t0 = _mm256_unpacklo_ps(rows[0].v, rows[1].v);
    const __m256 t1 = _mm256_unpackhi_ps(rows[0].v, rows[1].v);
    const __m256 t2 = _mm256_unpacklo_ps(rows[2].v, rows[3].v);
    const __m256 t3 = _mm256_unpackhi_ps(rows[2].v, rows[3].v);
    const __m256 t4 = _mm256_unpacklo_ps(rows[4].v, rows[5].v);
    const __m256 t5 = _mm256_unpackhi_ps(rows[4].v, rows[5].v);
    const __m256 t6 = _mm256_unpacklo_ps(rows[6].v, rows[7].v);
    const __m256 t7 = _mm256_unpackhi_ps(rows[6].v, rows[7].v);

    const __m256 s0 = _mm256_shuffle_ps(t0, t2, _MM_SHUFFLE(1, 0, 1, 0));
    const __m256 s1 = _mm256_shuffle_ps(t0, t2, _MM_SHUFFLE(3, 2, 3, 2));
    const __m256 s2 = _mm256_shuffle_ps(t1, t3, _MM_SHUFFLE(1, 0, 1, 0));
    const __m256 s3 = _mm256_shuffle_ps(t1, t3, _MM_SHUFFLE(3, 2, 3, 2));
    const __m256 s4 = _mm256_shuffle_ps(t4, t6, _MM_SHUFFLE(1, 0, 1, 0));
    const __m256 s5 = _mm256_shuffle_ps(t4, t6, _MM_SHUFFLE(3, 2, 3, 2));
    const __m256 s6 = _mm256_shuffle_ps(t5, t7, _MM_SHUFFLE(1, 0, 1, 0));
    const __m256 s7 = _mm256_shuffle_ps(t5, t7, _MM_SHUFFLE(3, 2, 3, 2));

    rows[0].v = _mm256_permute2f128_ps(s0, s4, 0x20);
    rows[1].v = _mm256_permute2f128_ps(s1, s5, 0x20);
    rows[2].v = _mm256_permute2f128_ps(s2, s6, 0x20);
    rows[3].v = _mm256_permute2f128_ps(s3, s7, 0x20);
    rows[4].v = _mm256_permute2f128_ps(s0, s4, 0x31);
    rows[5].v = _mm256_permute2f128_ps(s1, s5, 0x31);
    rows[6].v = _mm256_permute2f128_ps(s2, s6, 0x31);
    rows[7].v = _mm256_permute2f128_ps(s3, s7, 0x31);
}

#else

// --- NEON ---

// Alignment is given so it stays the same as with AVX2: the layout of structs containing these types does not change
// with the platform.
struct alignas(simd_alignment) m32x8 {
    uint32x4_t lo;
    uint32x4_t hi;
};

struct alignas(simd_alignment) f32x8 {
    using Mask = m32x8;
    float32x4_t lo;
    float32x4_t hi;
};

template <>
[[nodiscard]] inline f32x8 load<f32x8>(const f32* source) {
    return {vld1q_f32(source), vld1q_f32(source + 4)};
}
template <>
[[nodiscard]] inline f32x8 load_aligned<f32x8>(const f32* source) {
    WIMBLE_ASSERT(detail::is_simd_aligned(source), "load_aligned needs 32 byte alignment");
    return load<f32x8>(source);
}
template <>
[[nodiscard]] inline f32x8 splat<f32x8>(f32 value) {
    return {vdupq_n_f32(value), vdupq_n_f32(value)};
}
inline void store(f32* target, f32x8 value) {
    vst1q_f32(target, value.lo);
    vst1q_f32(target + 4, value.hi);
}

[[nodiscard]] inline f32x8 operator+(f32x8 a, f32x8 b) {
    return {vaddq_f32(a.lo, b.lo), vaddq_f32(a.hi, b.hi)};
}
[[nodiscard]] inline f32x8 operator-(f32x8 a, f32x8 b) {
    return {vsubq_f32(a.lo, b.lo), vsubq_f32(a.hi, b.hi)};
}
[[nodiscard]] inline f32x8 operator*(f32x8 a, f32x8 b) {
    return {vmulq_f32(a.lo, b.lo), vmulq_f32(a.hi, b.hi)};
}
[[nodiscard]] inline f32x8 operator/(f32x8 a, f32x8 b) {
    return {vdivq_f32(a.lo, b.lo), vdivq_f32(a.hi, b.hi)};
}
[[nodiscard]] inline f32x8 neg(f32x8 a) {
    return {vnegq_f32(a.lo), vnegq_f32(a.hi)};
}
[[nodiscard]] inline f32x8 abs(f32x8 a) {
    return {vabsq_f32(a.lo), vabsq_f32(a.hi)};
}
[[nodiscard]] inline f32x8 sqrt(f32x8 a) {
    return {vsqrtq_f32(a.lo), vsqrtq_f32(a.hi)};
}
// In NEON the addend is the first input.
[[nodiscard]] inline f32x8 fma(f32x8 a, f32x8 b, f32x8 c) {
    return {vfmaq_f32(c.lo, a.lo, b.lo), vfmaq_f32(c.hi, a.hi, b.hi)};
}
[[nodiscard]] inline f32x8 fnma(f32x8 a, f32x8 b, f32x8 c) {
    return {vfmsq_f32(c.lo, a.lo, b.lo), vfmsq_f32(c.hi, a.hi, b.hi)};
}

[[nodiscard]] inline m32x8 less(f32x8 a, f32x8 b) {
    return {vcltq_f32(a.lo, b.lo), vcltq_f32(a.hi, b.hi)};
}
[[nodiscard]] inline m32x8 less_equal(f32x8 a, f32x8 b) {
    return {vcleq_f32(a.lo, b.lo), vcleq_f32(a.hi, b.hi)};
}
[[nodiscard]] inline m32x8 equal(f32x8 a, f32x8 b) {
    return {vceqq_f32(a.lo, b.lo), vceqq_f32(a.hi, b.hi)};
}
[[nodiscard]] inline m32x8 mask_and(m32x8 a, m32x8 b) {
    return {vandq_u32(a.lo, b.lo), vandq_u32(a.hi, b.hi)};
}
[[nodiscard]] inline m32x8 mask_or(m32x8 a, m32x8 b) {
    return {vorrq_u32(a.lo, b.lo), vorrq_u32(a.hi, b.hi)};
}
[[nodiscard]] inline m32x8 mask_not(m32x8 a) {
    return {vmvnq_u32(a.lo), vmvnq_u32(a.hi)};
}
[[nodiscard]] inline f32x8 select(m32x8 mask, f32x8 a, f32x8 b) {
    return {vbslq_f32(mask.lo, a.lo, b.lo), vbslq_f32(mask.hi, a.hi, b.hi)};
}
// vminq and vmaxq differ from AVX for NaN and equal zeros.
[[nodiscard]] inline f32x8 min(f32x8 a, f32x8 b) {
    return select(less(a, b), a, b);
}
[[nodiscard]] inline f32x8 max(f32x8 a, f32x8 b) {
    return select(less(b, a), a, b);
}
[[nodiscard]] inline u32 bits(m32x8 mask) {
    static constexpr u32 weights[8] = {1, 2, 4, 8, 16, 32, 64, 128};
    const uint32x4_t lo = vandq_u32(mask.lo, vld1q_u32(weights));
    const uint32x4_t hi = vandq_u32(mask.hi, vld1q_u32(weights + 4));
    return vaddvq_u32(vorrq_u32(lo, hi));
}
[[nodiscard]] inline bool any(m32x8 mask) {
    return vmaxvq_u32(vorrq_u32(mask.lo, mask.hi)) != 0;
}

namespace detail {

inline void transpose4x4(float32x4_t& r0, float32x4_t& r1, float32x4_t& r2, float32x4_t& r3) {
    const float32x4_t t0 = vzip1q_f32(r0, r2);
    const float32x4_t t1 = vzip2q_f32(r0, r2);
    const float32x4_t t2 = vzip1q_f32(r1, r3);
    const float32x4_t t3 = vzip2q_f32(r1, r3);
    r0 = vzip1q_f32(t0, t2);
    r1 = vzip2q_f32(t0, t2);
    r2 = vzip1q_f32(t1, t3);
    r3 = vzip2q_f32(t1, t3);
}

} // namespace detail

inline void transpose8x8(f32x8 (&rows)[8]) {
    detail::transpose4x4(rows[0].lo, rows[1].lo, rows[2].lo, rows[3].lo);
    detail::transpose4x4(rows[0].hi, rows[1].hi, rows[2].hi, rows[3].hi);
    detail::transpose4x4(rows[4].lo, rows[5].lo, rows[6].lo, rows[7].lo);
    detail::transpose4x4(rows[4].hi, rows[5].hi, rows[6].hi, rows[7].hi);
    // The upper right and lower left 4x4 parts are swapped.
    for (usize i = 0; i < 4; ++i) {
        const float32x4_t kept = rows[i].hi;
        rows[i].hi = rows[i + 4].lo;
        rows[i + 4].lo = kept;
    }
}

#endif

static_assert(sizeof(f32x8) == 32 && alignof(f32x8) == simd_alignment);
static_assert(sizeof(f32x8_ref) == sizeof(f32x8) && alignof(f32x8_ref) == alignof(f32x8));

} // namespace wimble
