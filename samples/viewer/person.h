#pragma once

#include "wimble/core/types.h"

namespace wimble::viewer {

// crowd.vs.hlsl ile aynı sıra.
enum class PersonPart : u32 { skin, shirt, trousers };

// crowd.vs.hlsl bu düzeni okur.
struct PersonVertex {
    f32 position[3];
    f32 normal[3];
    PersonPart part;
};
static_assert(sizeof(PersonVertex) == 28, "crowd.vs.hlsl reads 28 bytes per vertex");

inline constexpr u32 person_box_count = 7;
// Normaller düz olduğu için yüzler köşe paylaşmaz.
inline constexpr u32 person_vertex_count = person_box_count * 6 * 4;
inline constexpr u32 person_index_count = person_box_count * 6 * 6;

// Kutulardan bir insan: ayaklar y = 0'da, +Z'ye bakar. Dışarıdan bakınca üçgenler saat yönünün tersinedir.
struct PersonMesh {
    PersonVertex vertices[person_vertex_count];
    u32 indices[person_index_count]; // kutu başına art arda 36
};

[[nodiscard]] PersonMesh make_person_mesh();

} // namespace wimble::viewer
