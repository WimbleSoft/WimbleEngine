#include "crowd/state.h"

#include "wimble/core/assert.h"

#include <cmath>
#include <limits>

namespace wimble::crowd {

namespace {

constexpr f64 tolerance = 0.001;
constexpr usize allowed_percent = 1;

// The larger of the differences on the axes.
f64 distance(f32 ax, f32 az, f32 bx, f32 bz) {
    const f64 dx = std::fabs(static_cast<f64>(ax) - static_cast<f64>(bx));
    const f64 dz = std::fabs(static_cast<f64>(az) - static_cast<f64>(bz));
    // NaN escapes all comparisons and a broken agent would count as valid.
    if (std::isnan(dx) || std::isnan(dz)) {
        return std::numeric_limits<f64>::infinity();
    }
    return dx > dz ? dx : dz;
}

} // namespace

StateComparison compare_states(const StateRecord* a, const StateRecord* b, usize count) {
    WIMBLE_CHECK(count != 0, "nothing to compare");
    StateComparison result{};
    for (usize i = 0; i < count; ++i) {
        const f64 deviation = distance(a[i].x, a[i].z, b[i].x, b[i].z);
        if (deviation > tolerance) {
            ++result.deviating;
        }
        if (deviation > result.max_deviation) {
            result.max_deviation = deviation;
        }
        if (a[i].goal_count != b[i].goal_count ||
            distance(a[i].goal_x, a[i].goal_z, b[i].goal_x, b[i].goal_z) > tolerance) {
            ++result.goal_mismatches;
        }
    }
    result.valid = result.deviating * 100 <= count * allowed_percent && result.goal_mismatches == 0;
    return result;
}

} // namespace wimble::crowd
