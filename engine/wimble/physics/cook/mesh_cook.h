#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/mesh.h"

namespace wimble::physics {

// Üçgen model. indices üçgen başına üç numara, ön yüzden bakınca saatin tersine. Üst üste duran köşeler birleşir,
// alansız üçgenler elenir. İkiden çok üçgenin ya da ters dizilmiş iki üçgenin paylaştığı kenar açık sayılır.
//
// Sonlu olmayan köşe, aralık dışı numara, 2^24'ten çok üçgen, geriye üçgen kalmaması ve dolu arena null döner, arena
// eski yerine sarılır. Aynı girdi hep bit bit aynı modeli verir.
//
// materials, indices'in sırasıyla üçgen başına malzeme numarası; null ise şeklin malzemesi geçerlidir. Tablo dışı numara
// WIMBLE_CHECK'e takılır.
[[nodiscard]] const TriangleMesh* cook_mesh(Arena& arena, const Vec3* vertices, u32 vertex_count, const u32* indices,
                                            u32 triangle_count, const u8* materials = nullptr);

} // namespace wimble::physics
