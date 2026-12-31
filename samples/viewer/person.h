#pragma once

#include "wimble/core/types.h"

namespace wimble::viewer {

// The same order as in crowd.vs.hlsl.
enum class PersonPart : u32 { skin, shirt, trousers };

// crowd.vs.hlsl reads this layout.
struct PersonVertex {
    f32 position[3];
    f32 normal[3];
    PersonPart part;
};
static_assert(sizeof(PersonVertex) == 28, "crowd.vs.hlsl reads 28 bytes per vertex");

inline constexpr u32 person_box_count = 7;
// The normals are flat, so faces do not share vertices.
inline constexpr u32 person_vertex_count = person_box_count * 6 * 4;
inline constexpr u32 person_index_count = person_box_count * 6 * 6;

// A human made of boxes: feet at y = 0, facing +Z. The triangles are counterclockwise when seen from outside.
struct PersonMesh {
    PersonVertex vertices[person_vertex_count];
    u32 indices[person_index_count]; // 36 in a row per box
};

[[nodiscard]] PersonMesh make_person_mesh();

} // namespace wimble::viewer
