#pragma once

#include "wimble/core/types.h"
#include "wimble/physics/body.h"

namespace wimble::physics {

// xx, yy, zz, xy, xz, yz, dünya eksenlerinde, adımın başında.
struct WorldInertia {
    f32 value[6];
};

// Öbek k, çözücünün 1 + 8k ile 8 + 8k arasındaki gövdeleridir. Diziler son öbeği tamamlayacak kadar uzundur, boş
// yuvalar da hesaplanır.
struct SolverBodies {
    const BodyRecord* records; // adımın başındaki kopya
    const Body* bodies;
    const u32* awake;
    u32 awake_count;
    f32 gravity;
    f32 dt; // alt adım
    SolverBody* solver_bodies;
    BodyInertia* inertias;
    WorldInertia* gyroscopic_inertias; // awake sırasıyla, yalnızca jiroskop terimi alanlarda yazılır
    u8* gyroscopic_lanes; // öbek başına bir bit kümesi
};

template <class W>
void begin_bodies(const SolverBodies& bodies, u32 begin, u32 end);
template <class W>
void integrate_velocities(const SolverBodies& bodies, u32 begin, u32 end);
template <class W>
void integrate_positions(const SolverBodies& bodies, u32 begin, u32 end);

} // namespace wimble::physics
