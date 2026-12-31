#include "crowd_model.h"

#include <algorithm>

namespace crowd_bench {

namespace {

// The work of smaller bands is not worth the cost of distributing it.
constexpr u32 min_agents_per_band = 512;

} // namespace

void Grid::init(u32 agent_count, f32 side, u32 part_count) {
    cells_ = std::max(1u, static_cast<u32>(std::ceil(side / interaction_radius)));

    const u32 wanted_bands = std::clamp(agent_count / min_agents_per_band, 1u, max_bands);
    band_shift_ = 0;
    while (((cells_ - 1) >> band_shift_) + 1 > wanted_bands) {
        ++band_shift_;
    }
    band_count_ = ((cells_ - 1) >> band_shift_) + 1;

    if (part_count > 1) {
        parts_.resize(part_count);
        banded_.resize(agent_count);
    }
    sorted_.resize(agent_count);
    const usize cell_count = usize{cells_} * cells_;
    cell_starts_.resize(cell_count + 1);
    cell_starts_[cell_count] = agent_count;
}

void Grid::build(const Vec2* positions) {
    sort_rows(positions, 0, static_cast<u32>(sorted_.size()), 0, cells_);
}

void Grid::count(u32 part, const Vec2* positions, u32 position_count) {
    u32* const bands = parts_[part].bands;
    const u32 cells = cells_;
    const u32 shift = band_shift_;
    std::fill_n(bands, max_bands, 0u);
    for (u32 i = 0; i < position_count; ++i) {
        ++bands[coordinate(positions[i].z, cells) >> shift];
    }
}

void Grid::place() {
    u32 next = 0;
    for (u32 band = 0; band < band_count_; ++band) {
        band_starts_[band] = next;
        // Parts in number order: agent number order is kept within the band.
        for (Part& part : parts_) {
            const u32 agents = part.bands[band];
            part.bands[band] = next;
            next += agents;
        }
    }
    band_starts_[band_count_] = next;
}

void Grid::scatter(u32 part, const Vec2* positions, u32 position_count) {
    u32* const bands = parts_[part].bands;
    Vec2* const target = banded_.data();
    const u32 cells = cells_;
    const u32 shift = band_shift_;
    for (u32 i = 0; i < position_count; ++i) {
        target[bands[coordinate(positions[i].z, cells) >> shift]++] = positions[i];
    }
}

void Grid::sort_band(u32 band) {
    const u32 first_row = band << band_shift_;
    const u32 past_row = std::min((band + 1) << band_shift_, cells_);
    sort_rows(banded_.data(), band_starts_[band], band_starts_[band + 1], first_row, past_row);
}

void Grid::sort_rows(const Vec2* source, u32 begin, u32 end, u32 first_row, u32 past_row) {
    const u32 cells = cells_;
    const usize first_cell = usize{first_row} * cells;
    const usize past_cell = usize{past_row} * cells;
    Vec2* const target = sorted_.data();
    u32* const starts = cell_starts_.data();
    const auto cell_of = [cells](Vec2 position) {
        return usize{coordinate(position.z, cells)} * cells + coordinate(position.x, cells);
    };

    std::fill(starts + first_cell, starts + past_cell, 0u);
    for (u32 i = begin; i < end; ++i) {
        ++starts[cell_of(source[i])];
    }
    u32 next = begin;
    for (usize cell = first_cell; cell < past_cell; ++cell) {
        next += starts[cell];
        starts[cell] = next;
    }
    // Backwards from the cell ends: when done, each counter is at the start of its cell and the incoming order is kept.
    for (u32 i = end; i > begin; --i) {
        const Vec2 position = source[i - 1];
        target[--starts[cell_of(position)]] = position;
    }
}

} // namespace crowd_bench
