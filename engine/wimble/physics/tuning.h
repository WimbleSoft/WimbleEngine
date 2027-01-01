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
// At a quarter of the substep rate the ragdolls' joints open to 29 mm in one of five starts, here to 18. Between 80 and
// 120 Hz at 240 Hz substeps none opens more than 23 mm.
inline constexpr f32 joint_hertz_ratio = 1.0f / 2.4f;
inline constexpr f32 joint_damping = 2.0f;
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
// A fast body that turns about its contact lands on a corner of another side. Corners up to this far from the other
// body's surface are candidates for the contact's free points,
inline constexpr f32 max_side_gap = 0.1f; // m
// if they are at least this far from the points the contact has.
inline constexpr f32 min_side_arm = 0.06f; // m
// A surface of two edges crossing at a single point is renewed before another corner comes down. Times reuse_motion.
inline constexpr f32 edge_reuse = 0.25f;

} // namespace wimble::physics::tuning
