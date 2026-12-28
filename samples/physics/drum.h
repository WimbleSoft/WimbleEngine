#pragma once

#include "physics/rubble.h"
#include "physics/scenes.h"

#include "wimble/physics/world.h"

namespace samples::physics {

// Tambur bu gövdenin z ekseni çevresinde döner: merkezi kökte, iç yarıçapı 5 m, iç boyu 9 m.
inline constexpr wimble::f32 drum_speed = 0.5f; // rad/s

// S2: önce 24 yan levha ve iki kapaktan kurulu tek kinematik tambur, sonra içinde, alttan yukarı dizilmiş count taş
// (en çok 2.000). Taşlar ilk saniyede dibe düşer. S2'nin kendisi 2.000 taş.
void build_drum(const BodySink& world, const RubbleGeometry& geometry, wimble::u32 count);

// Yalnızca S2'nin sığacağı kadar bellek, uyku kapalı.
[[nodiscard]] wimble::physics::WorldDesc drum_world();

} // namespace samples::physics
