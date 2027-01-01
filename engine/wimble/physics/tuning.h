#pragma once

#include "wimble/core/types.h"

// Constants chosen by measuring, in one place so they can be tried together.
namespace wimble::physics::tuning {

// --- Stiffness ---

// With a single iteration per substep, damping a slowly swaying pile needs roughly (2 pi hertz h)^2 < 2: 54 Hz at 240
// Hz substeps. At 40 Hz the margin is twofold. A high pile starts to slide at 50 Hz.
inline constexpr f32 contact_hertz_ratio = 1.0f / 6.0f; // times the substep rate
inline constexpr f32 contact_damping = 10.0f;
// A light body under a heavy load sinks by F / (m w^2). Deeper than deep_contact the contact gets as steep as the
// frequency given by deep_hertz_ratio. A resting pile does not go that deep, so its stability does not change.
inline constexpr f32 deep_contact = 0.005f; // m
inline constexpr f32 deep_hertz_ratio = 0.25f; // times the substep rate
inline constexpr f32 max_deep_stiffening = 2.0f; // times that of the contact
// Chosen together on 20 starts of the ragdolls: the joints open to 19 mm at most, and to 1.6 in 99 of 100. With 1/2.4
// and a damping of 2 it is 29 and 2.1 mm.
inline constexpr f32 joint_hertz_ratio = 0.5f;
inline constexpr f32 joint_damping = 1.0f;
// The frequencies that come out of the ratios are kept in this range.
// With two substeps stacks stand at 15 to 20 Hz, creep 24 mm in S1 at 22 Hz and 20 cm at 30 Hz.
inline constexpr f32 min_contact_hertz = 15.0f;
inline constexpr f32 max_contact_hertz = 60.0f;
inline constexpr f32 min_joint_hertz = 30.0f;
inline constexpr f32 max_joint_hertz = 120.0f;

// --- Predicting the moment of touching ---

// A pair that will overlap by less than this at the end of the step is not set up ahead: this is cheaper, and a fast
// body does not count as having hit head-on a body whose edge it grazed by a few millimeters. The next step pushes it
// in the nearest direction.
inline constexpr f32 unpredicted_depth = 0.01f; // m
// For the points of a fast body that can reach a touching surface in this step, at most this distance is looked at.
inline constexpr f32 max_point_reach = 0.08f; // m
// The points of a surface are searched again when its pair has moved by this part of the smaller inner radius, at most
// by max_reuse_motion. Twice as often costs 6% more in the drum: what this misses is found at the end of the step.
inline constexpr f32 reuse_radius_part = 0.5f;
inline constexpr f32 max_reuse_motion = 0.04f; // m
// A surface of two edges crossing at a single point is renewed before another corner comes down. Times the motion
// allowed for other surfaces.
inline constexpr f32 edge_reuse = 0.25f;

// --- Separating what is too deep at the end of the step ---

// A stone that turns fast lands on a corner that was not among the contact's points, or a neighbor turns it after they
// were chosen: up to 12 cm in one step. Pairs of free bodies deeper than this are pushed apart.
inline constexpr f32 separated_depth = 0.02f; // m
// A pair already deeper than this at the start of the step was created that way. It comes apart at the speed of the
// contact solver instead of jumping.
inline constexpr f32 created_depth = 0.03f; // m
// This much overlap is left, the contact solver takes care of it.
inline constexpr f32 remaining_depth = 0.008f; // m
// Those that are pushed into a neighbor push it in the next round.
inline constexpr u32 separation_rounds = 8;

} // namespace wimble::physics::tuning
