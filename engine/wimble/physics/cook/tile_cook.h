#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/tiles.h"
#include "wimble/physics/types.h"

namespace wimble::physics {

struct TileDesc {
    // tile_samples x tile_samples heights, m, [z][x]. The first sample is at (-1, -1) relative to the tile's corner:
    // the borders must equal the samples of the neighboring tile. If null the tile has no terrain.
    const f32* heights = nullptr;
    // Material numbers, tile_cells x tile_cells cells, the first at (-1, -1). A hole if terrain_hole.
    const u8* materials = nullptr;
    u8 terrain = 0; // the material of the whole terrain if materials is null
    // Static parts: a hull or a triangle mesh. offset is relative to the tile's corner. The hull and the mesh are not
    // copied, they must live as long as the tile. They can stick out of the tile by at most one tile size.
    const ShapeDesc* parts = nullptr;
    u32 part_count = 0;
};

// Heights are rounded to 1/128 m, there can be at most 511 m between the lowest and highest place of a tile. Takes
// about 92 bytes per part.
//
// A height that is not finite or does not fit the range, a broken part, more than max_tile_parts parts and a full arena
// return null and the arena is rewound. A material number outside the table hits WIMBLE_CHECK. The same input always
// gives the same tile bit for bit.
[[nodiscard]] const Tile* cook_tile(Arena& arena, const TileDesc& desc);

} // namespace wimble::physics
