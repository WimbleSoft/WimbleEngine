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
    const wimble::physics::Hull* stones[stone_kinds]; // 8-20 köşe, yarıçapları 0,15-0,35 m
    // Taşların kurulduğu noktalar: aynı taşı yeniden kurmak isteyen hull'ın köşelerini değil bunları kullanmalı.
    const wimble::Vec3* stone_points[stone_kinds];
    wimble::u32 stone_point_counts[stone_kinds];
    const wimble::physics::TriangleMesh* floor; // y = 0'da 40 m'lik düz zemin, 1 m'lik karelerden 3.200 üçgen
};

// Arena, geometriyi kullanan dünyadan uzun yaşamalı. Sığmazsa WIMBLE_CHECK.
[[nodiscard]] RubbleGeometry cook_rubble(wimble::Arena& arena);

// S4: count taş, 100'er taşlık katlar halinde ortaya düşer ve tek yığın olur. S4'ün kendisi 2.000 taş. Dünya boşsa
// zemin 0. gövdedir. valley, cook_valley'in karosuysa zemin gövdesi yerine o konur; dünyanın has_tiles'ı açık olmalı.
void build_rubble(wimble::physics::World& world, const RubbleGeometry& geometry, wimble::u32 count,
                  const wimble::physics::Tile* valley = nullptr);

// build_rubble'ın zeminsiz hali: yalnızca taşlar.
void drop_stones(const BodySink& world, const RubbleGeometry& geometry, wimble::u32 count, bool on_valley);

// Yalnızca S4'ün sığacağı kadar bellek, uyku kapalı.
[[nodiscard]] wimble::physics::WorldDesc rubble_world();

} // namespace samples::physics
