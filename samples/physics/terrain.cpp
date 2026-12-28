#include "physics/terrain.h"

#include "wimble/core/assert.h"
#include "wimble/math/trig.h"
#include "wimble/physics/cook/tile_cook.h"

#include <cmath>

namespace samples::physics {

using namespace wimble;
using namespace wimble::physics;

f32 valley_height(f32 x, f32 z) {
    constexpr f32 turn = 6.28318531f;
    const auto wave = [](f32 at) {
        const f32 periods = at / 64.0f;
        return 2.0f * (1.0f - sin_cos((periods - std::floor(periods)) * turn).cos);
    };
    return wave(x) + wave(z);
}

const Tile* cook_valley(Arena& arena) {
    // Çalışma alanı karonun arkasında kalır, yalnızca 263 KB.
    f32* heights = arena.alloc_array<f32>(static_cast<usize>(tile_samples) * tile_samples);
    WIMBLE_CHECK(heights != nullptr, "no room for the valley");
    for (i32 z = 0; z < tile_samples; ++z) {
        for (i32 x = 0; x < tile_samples; ++x) {
            heights[z * tile_samples + x] = valley_height(static_cast<f32>(x - 1), static_cast<f32>(z - 1));
        }
    }
    TileDesc desc;
    desc.heights = heights;
    const Tile* tile = cook_tile(arena, desc);
    WIMBLE_CHECK(tile != nullptr, "no room for the valley");
    return tile;
}

void place_around_origin(World& world, const Tile* tile) {
    for (i32 z = -1; z <= 0; ++z) {
        for (i32 x = -1; x <= 0; ++x) {
            WIMBLE_CHECK(world.set_tile(x, z, tile), "tile %d, %d has no place", x, z);
        }
    }
}

} // namespace samples::physics
