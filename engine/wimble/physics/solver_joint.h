#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/joints.h"
#include "wimble/physics/lanes.h"
#include "wimble/physics/solver_contact.h"

namespace wimble::physics {

// Eight joints of the same type. The place and pose at the start of the step are read once in prepare_joints, the
// solver finds the current ones from the change of the bodies in every round. The bodies of an empty lane are body 0,
// their masses and impulses are 0.
template <class W>
struct alignas(64) JointBatch {
    u32 body_a[8];
    u32 body_b[8];
    u8 writes_a; // lanes whose body moves, other bodies are not written
    u8 writes_b;
    JointType type;

    W inverse_mass_a;
    W inverse_mass_b;
    SymmetricW<W> inverse_inertia_a;
    SymmetricW<W> inverse_inertia_b;
    // At the start of the step, in world axes.
    Vec3W<W> offset; // between the centers of the bodies, B - A
    Vec3W<W> anchor_a; // from the center of the body
    Vec3W<W> anchor_b;
    QuatW<W> frame_a;
    QuatW<W> frame_b;

    W lower;
    W upper;
    W cone;
    W friction_limit; // the largest angular impulse in one substep
    SymmetricW<W> friction_mass; // only in a spherical joint

    Vec3W<W> impulse;
    Vec3W<W> angular_impulse; // 3-5 in Joint::impulses
    W cone_impulse;
    W limit_impulses[2]; // lower, upper

    // In the pose solved last. Between the round at the end of the substep and the next warm start the bodies do not
    // move, so the warm start does not compute any direction again.
    Vec3W<W> arm_a;
    Vec3W<W> arm_b;
    Vec3W<W> torque; // the total of the angular impulses, to B
};
static_assert(sizeof(JointBatch<f32x8>) == sizeof(JointBatch<f32x8_ref>));

struct JointSources {
    const BodyRecord* records; // the copy at the start of the step
    const BodyInertia* inertias;
    const u32* solver_index; // from the body number to the solver body
    Softness softness;
    f32 dt; // substep
};

// begin and end are group numbers of JointSet; batches is that of group 0. Ranges running at the same time must be of
// the same color.
template <class W>
void prepare_joints(const JointSources& sources, const JointSet& joints, JointBatch<W>* batches, u32 begin, u32 end);
template <class W>
void warm_start_joints(const JointBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end);
// use_bias: limits and the connection point, removing the error. Otherwise only the velocity, together with friction.
template <class W>
void solve_joints(const JointSources& sources, JointBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end,
                  bool use_bias);
template <class W>
void store_joint_impulses(JointSet& joints, const JointBatch<W>* batches, u32 begin, u32 end);

} // namespace wimble::physics
