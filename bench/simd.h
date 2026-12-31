#pragma once

#include "wimble/core/config.h"

#if defined(WIMBLE_X64)
#include <emmintrin.h>
#else
#include <arm_neon.h>
#endif

// Four floats for hand vectorized measurement loops.
namespace wimble::bench {

#if defined(WIMBLE_X64)

using Float4 = __m128;

inline Float4 load4(const float* source) {
    return _mm_loadu_ps(source);
}
inline void store4(float* target, Float4 value) {
    _mm_storeu_ps(target, value);
}
inline Float4 add4(Float4 a, Float4 b) {
    return _mm_add_ps(a, b);
}
inline Float4 mul4(Float4 a, Float4 b) {
    return _mm_mul_ps(a, b);
}
inline Float4 splat4(float value) {
    return _mm_set1_ps(value);
}
inline float first4(Float4 value) {
    return _mm_cvtss_f32(value);
}

#else

using Float4 = float32x4_t;

inline Float4 load4(const float* source) {
    return vld1q_f32(source);
}
inline void store4(float* target, Float4 value) {
    vst1q_f32(target, value);
}
inline Float4 add4(Float4 a, Float4 b) {
    return vaddq_f32(a, b);
}
inline Float4 mul4(Float4 a, Float4 b) {
    return vmulq_f32(a, b);
}
inline Float4 splat4(float value) {
    return vdupq_n_f32(value);
}
inline float first4(Float4 value) {
    return vgetq_lane_f32(value, 0);
}

#endif

} // namespace wimble::bench
