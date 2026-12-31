#pragma once

#include "crowd/components.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

namespace wimble::crowd {

// A copy of the positions laid out in cell order, within a cell in agent number order.
//
// The build is a two-pass, stable counting sort. Agents are first split into bands of neighboring z rows, then each
// band is laid out into cells by itself. No job writes where another job writes, so no atomics are needed and the
// result does not depend on the worker count. Order: clear, count for each part, place, scatter for each part,
// sort_band for each band. The calls within a part are made in agent number order, and the parts are numbered in that
// order too.
class Grid {
public:
    static constexpr f32 cell_size = 2.0f;
    static constexpr u32 max_parts = 64;

    // Closed ranges.
    struct CellRect {
        u32 first_x;
        u32 last_x;
        u32 first_z;
        u32 last_z;
    };
    struct PositionRange {
        const Position* first;
        const Position* last;

        [[nodiscard]] const Position* begin() const { return first; }
        [[nodiscard]] const Position* end() const { return last; }
    };

    // All memory is allocated here once, WIMBLE_CHECK if it is not enough.
    void init(Arena& storage, u32 agent_count, f32 side, u32 part_count);

    void clear();
    void count(usize part, const Position* positions, usize position_count);
    void place();
    void scatter(usize part, const Position* positions, usize position_count);
    void sort_band(usize band);
    [[nodiscard]] u32 band_count() const { return band_count_; }

    // The cell of the position and its neighbors that are inside the area.
    [[nodiscard]] CellRect around(const Position& position) const {
        const u32 x = coordinate(position.x, cells_);
        const u32 z = coordinate(position.z, cells_);
        const u32 last = cells_ - 1;
        return {x != 0 ? x - 1 : 0, x != last ? x + 1 : last, z != 0 ? z - 1 : 0, z != last ? z + 1 : last};
    }
    // The positions of cells side by side in a z row are contiguous in memory too.
    [[nodiscard]] PositionRange row(u32 z, u32 first_x, u32 last_x) const {
        const u32* const starts = cell_starts_ + usize{z} * cells_;
        return {sorted_ + starts[first_x], sorted_ + starts[last_x + 1]};
    }

private:
    static constexpr u32 max_bands = 64;

    // The part's agent counts in the bands, after place the positions it will write to.
    struct alignas(64) Part {
        u32 bands[max_bands];
    };

    // A position on the upper edge of the area belongs to the last cell.
    [[nodiscard]] static u32 coordinate(f32 position, u32 cells) {
        const u32 cell = static_cast<u32>(position / cell_size);
        return cell < cells ? cell : cells - 1;
    }

    Part* parts_ = nullptr;
    Position* banded_ = nullptr; // only split into bands
    Position* sorted_ = nullptr;
    u32* cell_starts_ = nullptr; // the place in sorted_ per cell, one extra at the end
    u32 band_starts_[max_bands + 1] = {};
    u32 cells_ = 0; // per axis
    u32 band_shift_ = 0; // the base two logarithm of the number of rows per band
    u32 band_count_ = 0;
    u32 part_count_ = 0;
};

} // namespace wimble::crowd
