#pragma once

#include "wimble/memory/arena.h"
#include "wimble/physics/tiles.h"
#include "wimble/physics/world.h"

namespace samples::physics {

// 64 m'de bir tekrarlayan çanaklar, biri kökte. 256, 64'ün katı olduğu için aynı karo her yere konabilir. En dik yeri
// çanağın ortasından 16 m uzakta, eksen başına yaklaşık 11 derece.
[[nodiscard]] wimble::f32 valley_height(wimble::f32 x, wimble::f32 z);
// Sığmazsa WIMBLE_CHECK. Arena, karoyu kullanan dünyadan uzun yaşamalı.
[[nodiscard]] const wimble::physics::Tile* cook_valley(wimble::Arena& arena);

// Karoyu kökün çevresindeki dört yere koyar: kök dördünün ortak köşesidir. İki adımda gelirler.
void place_around_origin(wimble::physics::World& world, const wimble::physics::Tile* tile);

} // namespace samples::physics
