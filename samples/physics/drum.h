#pragma once

#include "physics/rubble.h"
#include "physics/scenes.h"

#include "wimble/physics/world.h"

namespace samples::physics {

// The drum turns around the z axis of this body: its center is at the origin, inner radius 5 m, inner length 9 m.
inline constexpr wimble::f32 drum_speed = 0.5f; // rad/s

// S2: first a single kinematic drum built from 24 side slabs and two caps, then count stones inside it (at most 2,000),
// laid out from the bottom up. The stones fall to the bottom in the first second. S2 itself has 2,000 stones.
void build_drum(const BodySink& world, const RubbleGeometry& geometry, wimble::u32 count);

// Only as much memory as S2 needs, sleeping is off.
[[nodiscard]] wimble::physics::WorldDesc drum_world();

} // namespace samples::physics
