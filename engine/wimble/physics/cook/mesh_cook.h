#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/mesh.h"

namespace wimble::physics {

// Triangle mesh. indices has three numbers per triangle, counterclockwise when seen from the front. Corners at the same
// place are merged, triangles without area are dropped. An edge shared by more than two triangles or by two oppositely
// wound triangles counts as open.
//
// A non-finite corner, a number out of range, more than 2^24 triangles, no triangle left and a full arena return null
// and the arena is rewound. The same input always gives the same mesh bit for bit.
//
// materials is a material number per triangle, in the order of indices; if null the shape's material applies. A number
// outside the table hits WIMBLE_CHECK.
[[nodiscard]] const TriangleMesh* cook_mesh(Arena& arena, const Vec3* vertices, u32 vertex_count, const u32* indices,
                                            u32 triangle_count, const u8* materials = nullptr);

} // namespace wimble::physics
