#include "support/test.h"
#include "wimble/core/simd.h"

#include <bit>
#include <cmath>
#include <cstring>
#include <iterator>
#include <limits>
#include <random>
#include <string>

using namespace wimble;

namespace {

constexpr const char* value_names[] = {"load", "load_aligned", "splat", "add", "sub",  "mul",   "div",
                                       "neg",  "abs",          "min",   "max", "sqrt", "fma",   "fnma",
                                       "select"};
constexpr const char* mask_names[] = {"less", "less_equal", "equal", "and", "or", "not", "any"};

struct Results {
    f32 values[std::size(value_names)][8];
    u32 masks[std::size(mask_names)];
};

// The arrays are aligned to 32 bytes.
template <class W>
void run_all(const f32* a, const f32* b, const f32* c, Results& results) {
    const W x = load<W>(a);
    const W y = load<W>(b);
    const W z = load<W>(c);
    const typename W::Mask x_less_y = less(x, y);
    const typename W::Mask y_less_z = less(y, z);

    const W values[] = {
        x,      load_aligned<W>(a), splat<W>(a[0]), x + y,   x - y,        x * y,         x / y,
        neg(x), abs(x),             min(x, y),      max(x, y), sqrt(x),    fma(x, y, z),  fnma(x, y, z),
        select(x_less_y, y, z),
    };
    static_assert(std::size(values) == std::size(value_names));
    for (usize i = 0; i < std::size(values); ++i) {
        store(results.values[i], values[i]);
    }

    const u32 masks[] = {
        bits(x_less_y),
        bits(less_equal(x, y)),
        bits(equal(x, y)),
        bits(mask_and(x_less_y, y_less_z)),
        bits(mask_or(x_less_y, y_less_z)),
        bits(mask_not(x_less_y)),
        any(x_less_y) ? 1u : 0u,
    };
    static_assert(std::size(masks) == std::size(mask_names));
    for (usize i = 0; i < std::size(masks); ++i) {
        results.masks[i] = masks[i];
    }
}

f32 random_input(std::mt19937& random) {
    using Limits = std::numeric_limits<f32>;
    constexpr f32 specials[] = {
        0.0f,           -0.0f,         Limits::infinity(), -Limits::infinity(), Limits::quiet_NaN(), Limits::denorm_min(),
        -Limits::denorm_min(), Limits::min(), Limits::max(),      -Limits::max(),      1.0f,                -1.0f,
    };
    const u32 kind = random() % 8;
    const u32 raw = random();
    if (kind == 0) {
        return specials[raw % std::size(specials)];
    }
    if (kind == 1) {
        // Its exponent is zero: denormal.
        return std::bit_cast<f32>(raw & 0x807FFFFFu);
    }
    if (kind == 2) {
        return std::bit_cast<f32>(raw);
    }
    if (kind == 3) {
        // Small integers: so that equality comes up often.
        return static_cast<f32>(raw % 5) - 2.0f;
    }
    return (static_cast<f32>(raw >> 8) * 0x1p-24f - 0.5f) * 200.0f;
}

template <class W>
void require_known_values() {
    // An address off by one: load and store need no alignment.
    alignas(32) f32 input[9] = {99.0f, 1.0f, -2.0f, 3.0f, -4.0f, 5.0f, -6.0f, 7.0f, -8.0f};
    alignas(32) f32 output[9] = {};
    const W x = load<W>(input + 1);
    const typename W::Mask negative = less(x, splat<W>(0.0f));
    REQUIRE_EQ(bits(negative), 0b10101010);
    REQUIRE(any(negative));
    REQUIRE(!any(less(x, splat<W>(-8.0f))));
    REQUIRE_EQ(bits(mask_not(negative)), 0b01010101);

    store(output + 1, select(negative, splat<W>(100.0f), x));
    REQUIRE_EQ(output[1], 1.0f);
    REQUIRE_EQ(output[2], 100.0f);
    REQUIRE_EQ(output[8], 100.0f);

    store(output, fma(x, splat<W>(2.0f), splat<W>(10.0f)));
    REQUIRE_EQ(output[2], 16.0f);
    store(output, fnma(x, splat<W>(2.0f), splat<W>(10.0f)));
    REQUIRE_EQ(output[2], 4.0f);

    // The second input if the comparison is false.
    const W nan = splat<W>(std::numeric_limits<f32>::quiet_NaN());
    const W one = splat<W>(1.0f);
    store(output, min(nan, one));
    REQUIRE_EQ(output[0], 1.0f);
    store(output, max(nan, one));
    REQUIRE_EQ(output[0], 1.0f);
    store(output, min(one, nan));
    REQUIRE(std::isnan(output[0]));
    store(output, max(one, nan));
    REQUIRE(std::isnan(output[0]));
    store(output, min(splat<W>(0.0f), splat<W>(-0.0f)));
    REQUIRE(std::signbit(output[0]));
}

template <class W>
void require_transpose() {
    alignas(32) f32 lanes[8];
    W rows[8] = {};
    for (u32 row = 0; row < 8; ++row) {
        for (u32 column = 0; column < 8; ++column) {
            lanes[column] = static_cast<f32>(row * 8 + column);
        }
        rows[row] = load<W>(lanes);
    }
    transpose8x8(rows);
    for (u32 row = 0; row < 8; ++row) {
        store(lanes, rows[row]);
        for (u32 column = 0; column < 8; ++column) {
            REQUIRE_EQ(lanes[column], static_cast<f32>(column * 8 + row));
        }
    }
    transpose8x8(rows);
    for (u32 row = 0; row < 8; ++row) {
        store(lanes, rows[row]);
        for (u32 column = 0; column < 8; ++column) {
            REQUIRE_EQ(lanes[column], static_cast<f32>(row * 8 + column));
        }
    }
}

template <class W>
void require_single_rounding() {
    // a * a = 1 + 2^-11 + 2^-24. The last term survives only with a single rounding.
    const f32 a = test::opaque(1.0f + 0x1p-12f);
    const f32 c = test::opaque(1.0f + 0x1p-11f);
    alignas(32) f32 output[8];
    store(output, fma(splat<W>(a), splat<W>(a), splat<W>(-c)));
    REQUIRE_EQ(output[0], 0x1p-24f);
    store(output, fnma(splat<W>(a), splat<W>(a), splat<W>(c)));
    REQUIRE_EQ(output[0], -0x1p-24f);
    // The compiler must not fuse a multiplication and an addition written separately.
    store(output, splat<W>(a) * splat<W>(a) - splat<W>(c));
    REQUIRE_EQ(output[0], 0.0f);
}

} // namespace

TEST_CASE(simd_cpu_features_are_present) {
    check_cpu_features();
}

TEST_CASE(simd_known_values) {
    require_known_values<f32x8>();
    require_known_values<f32x8_ref>();
}

#if defined(WIMBLE_X64)

// The same bits are not required for NEON.
TEST_CASE(simd_ref_matches_native) {
    std::mt19937 random(1);
    Results native;
    Results reference;
    for (u32 turn = 0; turn < 100'000 / 8; ++turn) {
        alignas(32) f32 inputs[3][8];
        for (f32(&input)[8] : inputs) {
            for (f32& value : input) {
                value = random_input(random);
            }
        }
        run_all<f32x8>(inputs[0], inputs[1], inputs[2], native);
        run_all<f32x8_ref>(inputs[0], inputs[1], inputs[2], reference);

        for (usize op = 0; op < std::size(value_names); ++op) {
            if (std::memcmp(native.values[op], reference.values[op], sizeof(native.values[op])) == 0) {
                continue;
            }
            for (usize i = 0; i < 8; ++i) {
                const f32 left = native.values[op][i];
                const f32 right = reference.values[op][i];
                const bool same = std::bit_cast<u32>(left) == std::bit_cast<u32>(right);
                if (!same && !(std::isnan(left) && std::isnan(right))) {
                    test::fail(__FILE__, __LINE__,
                               std::string(value_names[op]) + " turn " + std::to_string(turn) + "\n  native: " +
                                   test::to_text(left) + "\n  ref:    " + test::to_text(right));
                }
            }
        }
        for (usize op = 0; op < std::size(mask_names); ++op) {
            if (native.masks[op] != reference.masks[op]) {
                test::fail(__FILE__, __LINE__, std::string(mask_names[op]) + " turn " + std::to_string(turn));
            }
        }
    }
}

#endif

TEST_CASE(simd_transpose_round_trip) {
    require_transpose<f32x8>();
    require_transpose<f32x8_ref>();
}

TEST_CASE(simd_fma_rounds_once) {
    require_single_rounding<f32x8>();
    require_single_rounding<f32x8_ref>();

    const f32 a = test::opaque(1.0f + 0x1p-12f);
    const f32 c = test::opaque(1.0f + 0x1p-11f);
    REQUIRE_EQ(std::fma(a, a, -c), 0x1p-24f);
    REQUIRE_EQ(a * a - c, 0.0f);
}

#if defined(WIMBLE_ASSERTS)

CHILD_CASE(child_simd_load_misaligned) {
    alignas(32) const f32 values[9] = {};
    (void)load_aligned<f32x8_ref>(values + test::opaque(usize{1}));
}

TEST_CASE(simd_load_aligned_stops_on_misaligned_address) {
    test::require_child_stops("child_simd_load_misaligned", "32 byte alignment");
}

#endif
