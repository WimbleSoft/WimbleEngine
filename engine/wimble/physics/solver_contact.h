#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/contacts.h"
#include "wimble/physics/lanes.h"

namespace wimble::physics {

template <class W>
struct ContactBatchPoint {
    Vec3W<W> arm_a; // cross(r_a, normal)
    Vec3W<W> arm_b;
    W separation; // at the start of the step
    // In the pose solved last. Between the round at the end of a substep and the first round of the next one the bodies
    // do not move, so the first round does not compute it again.
    W current_separation;
    W mass; // 0 on an empty point
    W impulse;
};

// Eight surfaces. Everything that does not change in the substeps is computed once in prepare_contacts, the impulses
// build up here. The bodies of an empty lane are body 0, their masses and impulses are 0.
//
// The points share a normal, so the effect between them is six numbers (coupling): while solving, body velocities
// change once per surface, not per point.
//
// In a group of the overflow set a body can appear in n lanes. Then the body counts as split into n equal parts: each
// lane solves a part with one n-th of the mass, and at the end the velocities of the parts are averaged. The total
// impulse passes to the body unchanged, and the lanes do not carry the same load n times without seeing each other.
template <class W>
struct alignas(64) ContactBatch {
    // Slot: 0-7 are the lanes of side A, 8-15 those of side B.
    [[nodiscard]] u32 body_at(u32 place) const { return place < 8 ? body_a[place] : body_b[place - 8]; }

    u32 body_a[8];
    u32 body_b[8];
    u8 writes_a; // lanes whose body moves, other bodies are not written
    u8 writes_b;
    u8 bouncy_lanes;
    bool repeats_bodies;
    f32 inverse_dt; // 1 / substep
    u8 sharers[16]; // if repeats_bodies: the number of slots the body appears in, at its first slot; 0 at the others

    Vec3W<W> normal; // from A to B
    W inverse_mass_a;
    W inverse_mass_b;
    SymmetricW<W> inverse_inertia_a;
    SymmetricW<W> inverse_inertia_b;
    W bias_rate;
    W deep_rate; // 0 with a static body
    W mass_scale;
    W impulse_scale;
    // The friction point, from the centers of the bodies; on a touching surface the two are the same world point.
    Vec3W<W> center_a;
    Vec3W<W> center_b;
    ContactBatchPoint<W> points[4];
    W coupling[6]; // 01, 02, 03, 12, 13, 23

    Vec3W<W> tangent; // the other is cross(normal, tangent)
    W friction;
    W friction_mass[3]; // 2x2 symmetric matrix: 11, 12, 22
    W friction_impulse[2];
    W twist_limit; // the largest twist impulse per normal impulse
    W twist_mass;
    W twist_impulse;
    W total_impulse; // normal, the total of all points and substeps; reset to 0 after the preparation

    // Read only if bouncy_lanes is not 0.
    W restitution;
    W approach_speed[4]; // at the start of the step, negative when approaching
    W largest_impulse[4];
};
static_assert(sizeof(ContactBatch<f32x8>) == sizeof(ContactBatch<f32x8_ref>));

struct Softness {
    f32 bias_rate;
    f32 mass_scale;
    f32 impulse_scale;
};
[[nodiscard]] Softness make_softness(f32 hertz, f32 damping, f32 dt);

struct ContactSources {
    const BodyRecord* records; // the copy at the start of the step
    const BodyInertia* inertias;
    const u32* solver_index; // from the body number to the solver body
    Softness between_dynamic;
    Softness with_fixed;
    f32 inverse_dt;
    const Material* materials; // the world's table
    f32 deep_rate; // between two moving bodies, the bias_rate added to the part deeper than deep_contact
    const Body* bodies; // read only in a bouncing contact
};

// batches is the first group of the color; begin and end are groups in that color.
template <class W>
void prepare_contacts(const ContactSources& sources, const ContactSet& contacts, const ContactColor& color,
                      ContactBatch<W>* batches, u32 begin, u32 end);
template <class W>
void store_impulses(ContactSet& contacts, const ContactColor& color, const ContactBatch<W>* batches, u32 begin, u32 end);

// Ranges running at the same time must be of the same color.
template <class W>
void warm_start_contacts(const ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end);
// use_bias: only the normal, removing the overlap. Otherwise normal, twist, friction.
template <class W>
void solve_contacts(ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end, bool use_bias);
template <class W>
void apply_restitution(ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end);

} // namespace wimble::physics
