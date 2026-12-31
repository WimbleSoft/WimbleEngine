#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"

namespace wimble::physics {

inline constexpr u32 max_impact_events = 1024;
inline constexpr u32 max_friction_events = 512;

// A unit vector in 4 bytes, its error is below 0.0001.
[[nodiscard]] u32 pack_direction(const Vec3& direction);
[[nodiscard]] Vec3 unpack_direction(u32 packed);

// flags
inline constexpr u16 event_on_tile = 1; // one of the two sides is a tile, its user is 0

// Two parts that approached at 0.5 m/s or more in this step and hit with at least 0.05 J. All contact surfaces make a
// single record, the place and normal are those of the one pushing hardest. The place is relative to
// StepEvents::origin.
struct ImpactEvent {
    u64 user_a; // BodyDesc::user
    u64 user_b;
    Vec3 position;
    u32 normal; // from A to B
    f32 impulse; // total of the step, N s
    f32 approach_speed; // at the start of the step, m/s
    f32 energy; // impulse * approach_speed / 2, J
    f32 slide_speed;
    u32 slide_direction; // of B relative to A
    u32 part_a; // shape number
    u32 part_b;
    u8 material_a; // the material of the triangle, cell or shape of the point carrying the most load
    u8 material_b;
    u16 flags;
};
static_assert(sizeof(ImpactEvent) == 64);

// Two parts pressing with at least 1 N and sliding at 0.1 m/s or advancing at 0.3 m/s.
struct FrictionEvent {
    u64 contact; // the key of the part pair, the same as long as the contact lasts
    u64 user_a;
    u64 user_b;
    Vec3 position;
    f32 normal_force; // average of the step, N
    f32 friction_force;
    f32 slide_speed;
    f32 rolling_speed; // how fast the contact place advances on the surface, the same as the slide speed while sliding
    u32 direction; // of B relative to A
    u8 material_a;
    u8 material_b;
    u16 flags;
    f32 duration; // how long the record has lasted without a break, s
};
static_assert(sizeof(FrictionEvent) == 64);

// In pair number order. Valid until the next step.
struct StepEvents {
    DVec3 origin;
    const ImpactEvent* impacts;
    u32 impact_count;
    const FrictionEvent* frictions;
    u32 friction_count;
    u32 dropped_impacts; // those that did not fit, the ones with the lowest energy
    u32 dropped_frictions;
};

} // namespace wimble::physics
