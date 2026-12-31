#include "support/test.h"
#include "wimble/core/simd.h"
#include "wimble/math/mat3.h"
#include "wimble/math/pose.h"
#include "wimble/math/quat.h"
#include "wimble/math/trig.h"
#include "wimble/math/vec.h"

#include <cmath>
#include <random>
#include <type_traits>

using namespace wimble;

static_assert(sizeof(Pose) == 40 && std::is_trivially_copyable_v<Pose>);

namespace {

constexpr f64 pi = 3.14159265358979323846;
constexpr f32 half_sqrt2 = 0.70710678f;

f32 random_signed(std::mt19937& random) {
    return static_cast<f32>(random() >> 8) * 0x1p-23f - 1.0f;
}

Vec3 random_vec3(std::mt19937& random) {
    const f32 x = random_signed(random);
    const f32 y = random_signed(random);
    const f32 z = random_signed(random);
    return {x, y, z};
}

Quat random_rotation(std::mt19937& random) {
    for (;;) {
        const Vec3 v = random_vec3(random);
        const Quat q{v.x, v.y, v.z, random_signed(random)};
        if (length(q) > 0.1f) {
            return normalize(q);
        }
    }
}

void require_near(const Vec3& a, const Vec3& b, f32 tolerance) {
    REQUIRE_LE(std::abs(a.x - b.x), tolerance);
    REQUIRE_LE(std::abs(a.y - b.y), tolerance);
    REQUIRE_LE(std::abs(a.z - b.z), tolerance);
}

void require_near(const Mat3& a, const Mat3& b, f32 tolerance) {
    require_near(a.cx, b.cx, tolerance);
    require_near(a.cy, b.cy, tolerance);
    require_near(a.cz, b.cz, tolerance);
}

// In 64 bits so that the measurement itself adds no rounding.
f64 exact_dot(const Vec3& a, const Vec3& b) {
    return static_cast<f64>(a.x) * b.x + static_cast<f64>(a.y) * b.y + static_cast<f64>(a.z) * b.z;
}

constexpr Mat3 identity{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};

} // namespace

// --- Vector ---

TEST_CASE(vec3_basic_operations) {
    const Vec3 a{1.0f, 2.0f, 3.0f};
    const Vec3 b{-4.0f, 5.0f, 7.0f};
    require_near(a + b, {-3.0f, 7.0f, 10.0f}, 0.0f);
    require_near(a - b, {5.0f, -3.0f, -4.0f}, 0.0f);
    require_near(-a, {-1.0f, -2.0f, -3.0f}, 0.0f);
    require_near(a * 2.0f, {2.0f, 4.0f, 6.0f}, 0.0f);
    REQUIRE_EQ(dot(a, b), 27.0f);
    require_near(cross(a, b), {-1.0f, -19.0f, 13.0f}, 0.0f);
    REQUIRE_EQ(length(Vec3{2.0f, -3.0f, 6.0f}), 7.0f);
    require_near(normalize(Vec3{0.0f, -3.0f, 4.0f}), {0.0f, -0.6f, 0.8f}, 1e-7f);
    require_near(normalize(Vec3{0.0f, 0.0f, 0.0f}), {0.0f, 0.0f, 0.0f}, 0.0f);
}

TEST_CASE(dvec3_keeps_small_offsets_far_away) {
    const DVec3 origin{100'000.0, -20.0, -100'000.0};
    const Vec3 offset{0.001f, 0.25f, -0.003f};
    require_near(to_vec3((origin + offset) - origin), offset, 1e-9f);
}

namespace {

// With small integers the results with and without FMA are the same.
template <class W>
void require_wide_matches_scalar() {
    std::mt19937 random(2);
    Vec3 a[8];
    Vec3 b[8];
    f32 lanes[6][8];
    for (u32 i = 0; i < 8; ++i) {
        a[i] = {static_cast<f32>(random() % 100), static_cast<f32>(random() % 100), static_cast<f32>(random() % 100)};
        b[i] = {static_cast<f32>(random() % 100), static_cast<f32>(random() % 100), static_cast<f32>(random() % 100)};
        lanes[0][i] = a[i].x;
        lanes[1][i] = a[i].y;
        lanes[2][i] = a[i].z;
        lanes[3][i] = b[i].x;
        lanes[4][i] = b[i].y;
        lanes[5][i] = b[i].z;
    }
    const Vec3W<W> wide_a{load<W>(lanes[0]), load<W>(lanes[1]), load<W>(lanes[2])};
    const Vec3W<W> wide_b{load<W>(lanes[3]), load<W>(lanes[4]), load<W>(lanes[5])};

    const auto require_lanes = [&](const Vec3W<W>& wide, const auto& scalar) {
        f32 x[8];
        f32 y[8];
        f32 z[8];
        store(x, wide.x);
        store(y, wide.y);
        store(z, wide.z);
        for (u32 i = 0; i < 8; ++i) {
            require_near(Vec3{x[i], y[i], z[i]}, scalar(a[i], b[i]), 0.0f);
        }
    };
    require_lanes(wide_a + wide_b, [](const Vec3& p, const Vec3& q) { return p + q; });
    require_lanes(wide_a - wide_b, [](const Vec3& p, const Vec3& q) { return p - q; });
    require_lanes(wide_a * splat<W>(3.0f), [](const Vec3& p, const Vec3&) { return p * 3.0f; });
    require_lanes(cross(wide_a, wide_b), [](const Vec3& p, const Vec3& q) { return cross(p, q); });

    f32 dots[8];
    store(dots, dot(wide_a, wide_b));
    for (u32 i = 0; i < 8; ++i) {
        REQUIRE_EQ(dots[i], dot(a[i], b[i]));
    }
}

} // namespace

TEST_CASE(vec3_wide_matches_scalar) {
    require_wide_matches_scalar<f32x8>();
    require_wide_matches_scalar<f32x8_ref>();
}

// --- Trigonometry ---

TEST_CASE(sin_cos_accuracy) {
    constexpr i32 steps = 100'000;
    f64 worst = 0.0;
    for (i32 i = -steps; i <= steps; ++i) {
        const f32 angle = static_cast<f32>(2.0 * pi * i / steps);
        const SinCos result = sin_cos(angle);
        worst = std::fmax(worst, std::abs(result.sin - std::sin(static_cast<f64>(angle))));
        worst = std::fmax(worst, std::abs(result.cos - std::cos(static_cast<f64>(angle))));
    }
    REQUIRE_LE(worst, 1e-6);
    REQUIRE_EQ(sin_cos(0.0f).sin, 0.0f);
    REQUIRE_EQ(sin_cos(0.0f).cos, 1.0f);
}

TEST_CASE(atan2_approx_accuracy) {
    constexpr i32 steps = 50'000;
    f64 worst = 0.0;
    for (const f64 radius : {1e-3, 1.0, 1e3}) {
        for (i32 i = -steps; i <= steps; ++i) {
            const f64 angle = pi * i / steps;
            const f32 x = static_cast<f32>(radius * std::cos(angle));
            const f32 y = static_cast<f32>(radius * std::sin(angle));
            const f64 expected = std::atan2(static_cast<f64>(y), static_cast<f64>(x));
            worst = std::fmax(worst, std::abs(atan2_approx(y, x) - expected));
        }
    }
    REQUIRE_LE(worst, 1e-5);

    REQUIRE_EQ(atan2_approx(0.0f, 0.0f), 0.0f);
    REQUIRE_EQ(atan2_approx(0.0f, 1.0f), 0.0f);
    REQUIRE_LE(std::abs(atan2_approx(0.0f, -1.0f) - pi), 1e-6);
    REQUIRE_LE(std::abs(atan2_approx(-0.0f, -1.0f) + pi), 1e-6);
    REQUIRE_LE(std::abs(atan2_approx(1.0f, 0.0f) - pi / 2.0), 1e-6);
    REQUIRE_LE(std::abs(atan2_approx(-1.0f, 0.0f) + pi / 2.0), 1e-6);
}

// --- Quaternion ---

TEST_CASE(quat_rotates_and_composes) {
    // 90 degrees around z: x becomes y.
    const Quat quarter_z{0.0f, 0.0f, half_sqrt2, half_sqrt2};
    require_near(rotate(quarter_z, {1.0f, 0.0f, 0.0f}), {0.0f, 1.0f, 0.0f}, 1e-6f);

    std::mt19937 random(3);
    for (int i = 0; i < 1000; ++i) {
        const Quat a = random_rotation(random);
        const Quat b = random_rotation(random);
        const Vec3 v = random_vec3(random);
        require_near(rotate(a * b, v), rotate(a, rotate(b, v)), 5e-6f);
        require_near(rotate(conjugate(a), rotate(a, v)), v, 5e-6f);
    }
    REQUIRE_EQ(length(normalize(Quat{0.0f, 0.0f, 0.0f, 0.0f})), 0.0f);
}

TEST_CASE(quat_integrate_stays_unit) {
    std::mt19937 random(4);
    Quat q{0.0f, 0.0f, 0.0f, 1.0f};
    for (int i = 0; i < 10'000; ++i) {
        // Up to 45 degrees per step.
        q = integrate(q, random_vec3(random) * 100.0f, 1.0f / 240.0f);
        REQUIRE_LE(std::abs(length(q) - 1.0f), 1e-5f);
    }
}

TEST_CASE(quat_integrate_turns_about_world_axes) {
    // A body first turned 90 degrees around x turns 90 degrees around the world's y axis in one second.
    const Quat start{half_sqrt2, 0.0f, 0.0f, half_sqrt2};
    const Quat quarter_y{0.0f, half_sqrt2, 0.0f, half_sqrt2};
    Quat q = start;
    for (int i = 0; i < 240; ++i) {
        q = integrate(q, {0.0f, static_cast<f32>(pi / 2.0), 0.0f}, 1.0f / 240.0f);
    }
    const Vec3 v{1.0f, 2.0f, 3.0f};
    require_near(rotate(q, v), rotate(quarter_y, rotate(start, v)), 1e-4f);
}

// --- Matrix ---

TEST_CASE(mat3_multiplies_and_transposes) {
    const Mat3 a{{1.0f, 2.0f, 3.0f}, {4.0f, 5.0f, 6.0f}, {7.0f, 8.0f, 10.0f}};
    const Mat3 b{{2.0f, 0.0f, 1.0f}, {-1.0f, 3.0f, 0.0f}, {0.0f, 1.0f, -2.0f}};
    const Vec3 v{1.0f, -1.0f, 2.0f};
    require_near(a * v, {11.0f, 13.0f, 17.0f}, 0.0f);
    require_near((a * b) * v, a * (b * v), 0.0f);
    require_near(transpose(a), {{1.0f, 4.0f, 7.0f}, {2.0f, 5.0f, 8.0f}, {3.0f, 6.0f, 10.0f}}, 0.0f);
}

TEST_CASE(mat3_from_quat_is_orthonormal) {
    std::mt19937 random(5);
    for (int i = 0; i < 2000; ++i) {
        const Quat q = random_rotation(random);
        const Mat3 m = mat3_from_quat(q);
        REQUIRE_LE(std::abs(std::sqrt(exact_dot(m.cx, m.cx)) - 1.0), 1e-6);
        REQUIRE_LE(std::abs(std::sqrt(exact_dot(m.cy, m.cy)) - 1.0), 1e-6);
        REQUIRE_LE(std::abs(std::sqrt(exact_dot(m.cz, m.cz)) - 1.0), 1e-6);
        REQUIRE_LE(std::abs(exact_dot(m.cx, m.cy)), 1e-6);
        REQUIRE_LE(std::abs(exact_dot(m.cy, m.cz)), 1e-6);
        REQUIRE_LE(std::abs(exact_dot(m.cz, m.cx)), 1e-6);
        // Right-handed, and turns in the same direction as the quaternion.
        require_near(cross(m.cx, m.cy), m.cz, 2e-6f);
        const Vec3 v = random_vec3(random);
        require_near(m * v, rotate(q, v), 2e-6f);
    }
}

TEST_CASE(mat3_inverse_symmetric_inverts) {
    const Mat3 m{{4.0f, 1.0f, -2.0f}, {1.0f, 5.0f, 0.5f}, {-2.0f, 0.5f, 6.0f}};
    require_near(inverse_symmetric(m) * m, identity, 1e-6f);

    // A rotated thin rod: the principal inertias are 1 and 0.001.
    std::mt19937 random(6);
    for (int i = 0; i < 1000; ++i) {
        const Mat3 turn = mat3_from_quat(random_rotation(random));
        const Mat3 diagonal{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.001f}};
        const Mat3 rod = turn * diagonal * transpose(turn);
        // The rounding of the 32-bit input and result grows 1000 times.
        require_near(inverse_symmetric(rod) * rod, identity, 2e-3f);
    }
}
