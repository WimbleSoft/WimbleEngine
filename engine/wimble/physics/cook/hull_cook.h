#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/hull.h"

namespace wimble::physics {

// The convex hull around the points. No point stays outside a face, the corners are chosen from the points. A point
// that sticks out by less than one ten thousandth of the size (at most 0.5 mm) does not become a corner, a face bent by
// that much counts as flat.
//
// Non-finite numbers, a flat or very thin cloud, more than 32 corners and a full arena return null and the arena is
// rewound. The same input always gives the same hull bit for bit.
[[nodiscard]] const Hull* cook_hull(Arena& arena, const Vec3* points, u32 count);

} // namespace wimble::physics
