#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/tiles.h"
#include "wimble/physics/types.h"

namespace wimble::physics {

struct TileDesc {
    // tile_samples x tile_samples yükseklik, m, [z][x]. İlk örnek karonun köşesine göre (-1, -1)'dedir: kenarlar komşu
    // karonun örnekleriyle aynı olmalı. null ise karonun arazisi yoktur.
    const f32* heights = nullptr;
    // Malzeme numaraları, tile_cells x tile_cells hücre, ilki (-1, -1). terrain_hole ise delik.
    const u8* materials = nullptr;
    u8 terrain = 0; // materials null ise bütün arazinin malzemesi
    // Sabit parçalar: hull ya da üçgen model. offset karonun köşesine göredir. Hull ve model kopyalanmaz, karo kadar
    // yaşamalı. Karonun dışına en çok bir karo boyu taşabilir.
    const ShapeDesc* parts = nullptr;
    u32 part_count = 0;
};

// Yükseklik 1/128 m'ye yuvarlanır, bir karonun en alçak ve en yüksek yeri arasında en çok 511 m olabilir. Parça başına
// yaklaşık 92 bayt tutar.
//
// Sonlu olmayan ya da aralığa sığmayan yükseklik, bozuk parça, max_tile_parts'tan çok parça ve dolu arena null döner,
// arena eski yerine sarılır. Tablo dışı malzeme numarası WIMBLE_CHECK'e takılır. Aynı girdi hep bit bit aynı karoyu verir.
[[nodiscard]] const Tile* cook_tile(Arena& arena, const TileDesc& desc);

} // namespace wimble::physics
