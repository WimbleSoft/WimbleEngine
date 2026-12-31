#pragma once

#include "physics/scenes.h"

#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/mesh.h"
#include "wimble/physics/world.h"

namespace samples::physics {

inline constexpr wimble::u32 stone_kinds = 64;

struct RubbleGeometry {
    const wimble::physics::Hull* stones[stone_kinds]; // 8-20 corners, radii 0.15-0.35 m
    // The points the stones were built from: whoever wants to build the same stone again must use these and not the
    // hull's corners.
    const wimble::Vec3* stone_points[stone_kinds];
    wimble::u32 stone_point_counts[stone_kinds];
    const wimble::physics::TriangleMesh* floor; // a flat 40 m floor at y = 0, 3,200 triangles from 1 m squares
};

// The arena must outlive the world that uses the geometry. WIMBLE_CHECK if it does not fit.
[[nodiscard]] RubbleGeometry cook_rubble(wimble::Arena& arena);

// S4: count stones fall into the middle in layers of 100 and form a single pile. S4 itself has 2,000 stones. If the
// world is empty the floor is body 0. If valley is cook_valley's tile it is placed instead of the floor body; the
// world's has_tiles must be on.
void build_rubble(wimble::physics::World& world, const RubbleGeometry& geometry, wimble::u32 count,
                  const wimble::physics::Tile* valley = nullptr);

// build_rubble without the ground: only the stones.
void drop_stones(const BodySink& world, const RubbleGeometry& geometry, wimble::u32 count, bool on_valley);

// Only as much memory as S4 needs, sleeping is off.
[[nodiscard]] wimble::physics::WorldDesc rubble_world();

} // namespace samples::physics
