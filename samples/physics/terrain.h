#pragma once

#include "wimble/memory/arena.h"
#include "wimble/physics/tiles.h"
#include "wimble/physics/world.h"

namespace samples::physics {

// Bowls that repeat every 64 m, one of them at the origin. Since 256 is a multiple of 64 the same tile can be placed
// anywhere. The steepest place is 16 m from the middle of the bowl, about 11 degrees per axis.
[[nodiscard]] wimble::f32 valley_height(wimble::f32 x, wimble::f32 z);
// WIMBLE_CHECK if it does not fit. The arena must outlive the world that uses the tile.
[[nodiscard]] const wimble::physics::Tile* cook_valley(wimble::Arena& arena);

// Places the tile in the four places around the origin: the origin is their shared corner. They arrive in two steps.
void place_around_origin(wimble::physics::World& world, const wimble::physics::Tile* tile);

} // namespace samples::physics
