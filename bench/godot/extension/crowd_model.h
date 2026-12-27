#pragma once

#include "crowd/random.h"
#include "wimble/core/types.h"

#include <cmath>
#include <vector>

// docs/asama-1.md içindeki kalabalık sahnesi, C++ sürümlerinin ortak kısmı. İşlem sırası sözleşmedekiyle aynıdır:
// başka sıra başka yuvarlanır ve wimble'dan bit bit ayrılır.
namespace crowd_bench {

using wimble::f32;
using wimble::i64;
using wimble::u32;
using wimble::u64;
using wimble::usize;

inline constexpr f32 time_step = 1.0f / 60.0f;
inline constexpr f32 interaction_radius = 2.0f;
inline constexpr f32 push_strength = 4.0f;
inline constexpr f32 max_speed = 2.5f;
inline constexpr f32 goal_radius = 1.0f;
inline constexpr f32 min_turning_speed = 1e-6f;
inline constexpr f32 response = 8.0f * time_step; // 1'den küçük

struct Vec2 {
    f32 x;
    f32 z;
};

[[nodiscard]] inline f32 length(Vec2 v) {
    return std::sqrt(v.x * v.x + v.z * v.z);
}

[[nodiscard]] inline f32 side_of(u32 agent_count) {
    return std::sqrt(static_cast<f32>(2 * agent_count));
}

[[nodiscard]] inline Vec2 start_of(u32 agent, f32 side) {
    return {wimble::crowd::random_unit(agent, 0) * side, wimble::crowd::random_unit(agent, 1) * side};
}

[[nodiscard]] inline f32 preferred_speed_of(u32 agent) {
    return 1.0f + 0.8f * wimble::crowd::random_unit(agent, 2);
}

[[nodiscard]] inline Vec2 goal_of(u32 agent, u32 goal_count, f32 side) {
    return {wimble::crowd::random_unit(agent, 3 + 2 * goal_count) * side,
            wimble::crowd::random_unit(agent, 4 + 2 * goal_count) * side};
}

// Konumların hücre sırasına dizilmiş kopyası, hücre içinde ajan numarası sırasıyla.
//
// Tek thread'de build yeter. Paralel kurulumda ajanlar önce komşu z satırlarından oluşan şeritlere ayrılır, sonra her
// şerit kendi içinde dizilir. Sıra: her parça için count, place, her parça için scatter, her şerit için sort_band.
class Grid {
public:
    static constexpr u32 max_parts = 64;

    void init(u32 agent_count, f32 side, u32 part_count);

    void build(const Vec2* positions);

    // position_count kadar ajan, parçalar ajan numarası sırasıyla numaralanır.
    void count(u32 part, const Vec2* positions, u32 position_count);
    void place();
    void scatter(u32 part, const Vec2* positions, u32 position_count);
    void sort_band(u32 band);
    [[nodiscard]] u32 band_count() const { return band_count_; }

    // 3. adım.
    [[nodiscard]] Vec2 push_on(Vec2 self) const {
        f32 push_x = 0.0f;
        f32 push_z = 0.0f;
        const u32 last = cells_ - 1;
        const u32 cell_x = coordinate(self.x, cells_);
        const u32 cell_z = coordinate(self.z, cells_);
        const u32 first_x = cell_x != 0 ? cell_x - 1 : 0;
        const u32 last_x = cell_x != last ? cell_x + 1 : last;
        const u32 first_z = cell_z != 0 ? cell_z - 1 : 0;
        const u32 last_z = cell_z != last ? cell_z + 1 : last;
        const Vec2* const sorted = sorted_.data();
        for (u32 z = first_z; z <= last_z; ++z) {
            // Yan yana hücrelerin konumları bellekte de bitişiktir.
            const u32* const starts = cell_starts_.data() + usize{z} * cells_;
            const Vec2* const end = sorted + starts[last_x + 1];
            for (const Vec2* other = sorted + starts[first_x]; other != end; ++other) {
                const f32 dx = self.x - other->x;
                const f32 dz = self.z - other->z;
                const f32 r = std::sqrt(dx * dx + dz * dz);
                // samples/crowd/simulation.cpp ile aynı döngü. Ajanın kendisi de listededir, uzaklığı 0 olduğu için
                // elenir. Dal tahmin edilemez, bu yüzden seçim kullanılır. && yazılırsa derleyici yine dal üretir ve
                // kazanç gider.
                const bool inside = (0.0f < r) & (r < interaction_radius);
                const f32 divisor = r > 1e-30f ? r : 1e-30f; // sıfır olmayan r en az 3,7e-23
                const f32 away_x = dx / divisor * (1.0f - r / interaction_radius);
                const f32 away_z = dz / divisor * (1.0f - r / interaction_radius);
                push_x += inside ? away_x : 0.0f;
                push_z += inside ? away_z : 0.0f;
            }
        }
        return {push_x, push_z};
    }

private:
    static constexpr u32 max_bands = 64;

    struct Part {
        u32 bands[max_bands];
    };

    // Alanın üst kenarındaki konum son hücreye aittir.
    [[nodiscard]] static u32 coordinate(f32 position, u32 cells) {
        const u32 cell = static_cast<u32>(position / interaction_radius);
        return cell < cells ? cell : cells - 1;
    }

    // source'un [begin, end) aralığı, [first_row, past_row) satırlarındaki bütün ajanlardır.
    void sort_rows(const Vec2* source, u32 begin, u32 end, u32 first_row, u32 past_row);

    std::vector<Part> parts_;
    std::vector<Vec2> banded_;
    std::vector<Vec2> sorted_;
    std::vector<u32> cell_starts_; // sonda bir fazlası
    u32 band_starts_[max_bands + 1] = {};
    u32 cells_ = 0; // eksen başına
    u32 band_shift_ = 0;
    u32 band_count_ = 0;
};

// 2, 3 ve 4. adımlar: yeni hız.
[[nodiscard]] inline Vec2 steered(const Grid& grid, Vec2 position, Vec2 goal, f32 preferred_speed, Vec2 velocity) {
    const Vec2 to_goal{goal.x - position.x, goal.z - position.z};
    const f32 distance = length(to_goal);
    Vec2 wanted{0.0f, 0.0f};
    if (distance > 0.0f) {
        wanted = {to_goal.x / distance * preferred_speed, to_goal.z / distance * preferred_speed};
    }
    const Vec2 push = grid.push_on(position);
    Vec2 v = velocity;
    v.x += (wanted.x + push.x * push_strength - v.x) * response;
    v.z += (wanted.z + push.z * push_strength - v.z) * response;
    const f32 speed = length(v);
    if (speed > max_speed) {
        v = {v.x / speed * max_speed, v.z / speed * max_speed};
    }
    return v;
}

[[nodiscard]] inline f32 clamp_to_field(f32 value, f32 side) {
    return value < 0.0f ? 0.0f : value > side ? side : value;
}

// 5. adım.
[[nodiscard]] inline Vec2 moved(Vec2 position, Vec2 velocity, f32 side) {
    return {clamp_to_field(position.x + velocity.x * time_step, side),
            clamp_to_field(position.z + velocity.z * time_step, side)};
}

[[nodiscard]] inline bool reached(Vec2 position, Vec2 goal) {
    return length({goal.x - position.x, goal.z - position.z}) < goal_radius;
}

} // namespace crowd_bench
