#include "crowd/grid.h"

#include "wimble/core/assert.h"
#include "wimble/memory/budget.h"

#include <cmath>
#include <cstring>

namespace wimble::crowd {

namespace {

// The work of smaller bands is not worth the cost of distributing it.
constexpr u32 min_agents_per_band = 512;

void* allocate(Arena& storage, usize bytes) {
    void* const memory = storage.alloc(bytes, 64);
    check_memory(memory != nullptr, MemoryTag::samples, bytes);
    return memory;
}

} // namespace

void Grid::init(Arena& storage, u32 agent_count, f32 side, u32 part_count) {
    WIMBLE_CHECK(agent_count != 0 && part_count != 0 && part_count <= max_parts);
    cells_ = static_cast<u32>(std::ceil(side / cell_size));
    WIMBLE_CHECK(cells_ != 0);
    part_count_ = part_count;

    u32 wanted_bands = agent_count / min_agents_per_band;
    wanted_bands = wanted_bands < 1 ? 1 : wanted_bands > max_bands ? max_bands : wanted_bands;
    band_shift_ = 0;
    while (((cells_ - 1) >> band_shift_) + 1 > wanted_bands) {
        ++band_shift_;
    }
    band_count_ = ((cells_ - 1) >> band_shift_) + 1;

    const usize cell_count = usize{cells_} * cells_;
    parts_ = static_cast<Part*>(allocate(storage, part_count * sizeof(Part)));
    banded_ = static_cast<Position*>(allocate(storage, agent_count * sizeof(Position)));
    sorted_ = static_cast<Position*>(allocate(storage, agent_count * sizeof(Position)));
    cell_starts_ = static_cast<u32*>(allocate(storage, (cell_count + 1) * sizeof(u32)));
    cell_starts_[cell_count] = agent_count;
}

void Grid::clear() {
    std::memset(parts_, 0, part_count_ * sizeof(Part));
}

void Grid::count(usize part, const Position* positions, usize position_count) {
    WIMBLE_ASSERT(part < part_count_);
    u32* const bands = parts_[part].bands;
    const u32 cells = cells_;
    const u32 shift = band_shift_;
    for (usize i = 0; i < position_count; ++i) {
        ++bands[coordinate(positions[i].z, cells) >> shift];
    }
}

void Grid::place() {
    u32 next = 0;
    for (u32 band = 0; band < band_count_; ++band) {
        band_starts_[band] = next;
        // Parts in number order: agent number order is kept within the band.
        for (u32 part = 0; part < part_count_; ++part) {
            u32& slot = parts_[part].bands[band];
            const u32 agents = slot;
            slot = next;
            next += agents;
        }
    }
    band_starts_[band_count_] = next;
}

void Grid::scatter(usize part, const Position* positions, usize position_count) {
    WIMBLE_ASSERT(part < part_count_);
    u32* const bands = parts_[part].bands;
    Position* const target = banded_;
    const u32 cells = cells_;
    const u32 shift = band_shift_;
    for (usize i = 0; i < position_count; ++i) {
        target[bands[coordinate(positions[i].z, cells) >> shift]++] = positions[i];
    }
}

void Grid::sort_band(usize band) {
    WIMBLE_ASSERT(band < band_count_);
    const u32 cells = cells_;
    const usize first_row = band << band_shift_;
    const usize past_row = (band + 1) << band_shift_;
    const usize first_cell = first_row * cells;
    const usize past_cell = (past_row < cells ? past_row : cells) * cells;
    const u32 begin = band_starts_[band];
    const u32 end = band_starts_[band + 1];
    const Position* const source = banded_;
    Position* const target = sorted_;
    u32* const starts = cell_starts_;
    const auto cell_of = [cells](const Position& position) {
        return usize{coordinate(position.z, cells)} * cells + coordinate(position.x, cells);
    };

    std::memset(starts + first_cell, 0, (past_cell - first_cell) * sizeof(u32));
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
        const Position position = source[i - 1];
        target[--starts[cell_of(position)]] = position;
    }
}

} // namespace wimble::crowd
