#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/physics/body.h"

namespace wimble::physics {

// The inertias of a block: xx, yy, zz, xy, xz, yz, eight bodies each, in world axes, at the start of the step. Zero for
// a body without a gyroscopic term.
struct alignas(simd_alignment) WorldInertia {
    f32 value[6][8];
};

// Block k is the solver's bodies between 1 + 8k and 8 + 8k. The arrays are long enough to complete the last block,
// empty slots are computed too.
struct SolverBodies {
    const BodyRecord* records; // the copy at the start of the step
    const Body* bodies;
    const u32* awake;
    u32 awake_count;
    f32 gravity;
    f32 dt; // substep
    SolverBody* solver_bodies;
    BodyInertia* inertias;
    UnpushedMotion* unpushed; // the velocities of the substep before the constraints
    WorldInertia* gyroscopic_inertias; // per block, written only if gyroscopic_lanes is not 0
    u8* gyroscopic_lanes; // a bit set per block
};

template <class W>
void begin_bodies(const SolverBodies& bodies, u32 begin, u32 end);
template <class W>
void integrate_velocities(const SolverBodies& bodies, u32 begin, u32 end, bool first_substep);
template <class W>
void integrate_positions(const SolverBodies& bodies, u32 begin, u32 end);

} // namespace wimble::physics
