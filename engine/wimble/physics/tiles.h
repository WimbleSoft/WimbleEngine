#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/mesh.h"
#include "wimble/physics/tree.h"
#include "wimble/physics/types.h"

#include <cmath>

namespace wimble::physics {

inline constexpr i32 tile_size = 256; // m, yükseklik aralığı 1 m
// Komşunun kenarıyla birlikte: örnekler -1 ile 257, hücreler -1 ile 256 arası.
inline constexpr i32 tile_samples = tile_size + 3;
inline constexpr i32 tile_cells = tile_size + 2;
inline constexpr f32 terrain_step = 1.0f / 128.0f; // yüksekliğin basamağı
inline constexpr u8 terrain_hole = 255;

struct CellRange {
    i32 first;
    i32 last;
};
// lower ile upper arasındaki hücreler, least ile most arasında. Yoksa last, first'ten küçüktür.
[[nodiscard]] inline CellRange cells_between(f32 lower, f32 upper, i32 least, i32 most) {
    const f32 low = lower > static_cast<f32>(least) ? lower : static_cast<f32>(least);
    const f32 high = upper < static_cast<f32>(most) ? upper : static_cast<f32>(most);
    return {static_cast<i32>(std::floor(low)), static_cast<i32>(std::floor(high))};
}

// Yükseklik haritası, karonun köşesine göre. Hücrenin köşegeni (x, z) ile (x + 1, z + 1) arasıdır, ilk üçgen z
// tarafındaki. Üçgenler saklanmaz; numaraları hücre * 2 + üçgendir.
struct Terrain {
    const u16* heights; // [z][x], ilk örnek (-1, -1)
    const u8* materials; // hücre başına, ilki (-1, -1); null ise şeklin malzemesi geçerlidir
    i32 base; // en alçak yer, basamak olarak: tabanı farklı komşular kenarda yine aynı sayıyı verir
    f32 lowest;
    f32 highest;

    [[nodiscard]] f32 height(i32 x, i32 z) const {
        return static_cast<f32>(base + heights[(z + 1) * tile_samples + x + 1]) * terrain_step;
    }
    // Haritanın dışı da deliktir.
    [[nodiscard]] bool is_hole(i32 x, i32 z) const {
        return x < -1 || z < -1 || x > tile_size || z > tile_size ||
               (materials != nullptr && materials[(z + 1) * tile_cells + x + 1] == terrain_hole);
    }
    // Delikte eksi sonsuz.
    [[nodiscard]] f32 height_at(f32 x, f32 z) const;
    // Kutu bu karonun bir hücresindeki yüzeye değebilir mi.
    [[nodiscard]] bool touches(const Aabb& box) const;

    // --- TriangleMesh ile ortak arayüz ---

    // Kenardaki üçgen komşu karonundur: burada yalnızca teması kimin üstleneceğini söyler.
    [[nodiscard]] static bool is_owned(u32 triangle) {
        const i32 cell = static_cast<i32>(triangle / 2);
        const i32 x = cell % tile_cells - 1;
        const i32 z = cell / tile_cells - 1;
        return x >= 0 && z >= 0 && x < tile_size && z < tile_size;
    }
    [[nodiscard]] TriangleView view(u32 triangle) const;
    template <class F>
    void query(const Aabb& box, const F& visit) const {
        const CellRange along_x = cells_between(box.lower.x, box.upper.x, -1, tile_size);
        const CellRange along_z = cells_between(box.lower.z, box.upper.z, -1, tile_size);
        for (i32 z = along_z.first; z <= along_z.last; ++z) {
            for (i32 x = along_x.first; x <= along_x.last; ++x) {
                if (cell_touches(x, z, box)) {
                    const u32 triangle = static_cast<u32>((z + 1) * tile_cells + x + 1) * 2;
                    visit(triangle);
                    visit(triangle + 1);
                }
            }
        }
    }

private:
    [[nodiscard]] bool cell_touches(i32 x, i32 z, const Aabb& box) const;
    [[nodiscard]] Vec3 normal(i32 x, i32 z, bool second) const;
};

// Şeklin o üçgenindeki malzeme numarası. Üçgeni olmayan şekilde triangle okunmaz.
[[nodiscard]] inline u8 material_of(const Shape& shape, u32 triangle) {
    if (shape.type == ShapeType::terrain && shape.terrain->materials != nullptr) {
        return shape.terrain->materials[triangle / 2];
    }
    if (shape.type == ShapeType::mesh && shape.mesh->has_materials) {
        return shape.mesh->triangles[triangle].material;
    }
    return shape.material;
}

// 256 m'lik kare. cook_tile yazar, bütün belleği çağıranındır. Aynı karo birden çok yere konabilir.
struct Tile {
    Terrain terrain; // has_terrain değilse boş
    bool has_terrain;
    Vec3 lower; // arazinin ve parçaların sınırları, karonun köşesine göre
    Vec3 upper;
    const Shape* shapes; // 0. arazi, kalanlar sabit parçalar, ağacın yaprak sırasında
    u32 part_count;
    u32 level_count;
    u32 level_first[max_tree_levels];
    const TreeNode* nodes;

    // Payı olmayan kutu, yapraktan. Ayrıca saklansa parça başına 32 bayt daha tutardı.
    [[nodiscard]] Aabb part_box(u32 leaf) const;
    // query'nin tek şekle uygulanmışı.
    [[nodiscard]] bool touches(u32 shape, const Aabb& box) const;
    // visit(shapes içindeki yer), kutusu ve küresi box'ınkine değen her şekil için.
    template <class F>
    void query(const Aabb& box, const F& visit) const {
        Aabb bounds{};
        bounds.lower = lower;
        bounds.upper = upper;
        if (!overlaps(bounds, box)) {
            return;
        }
        if (has_terrain && terrain.touches(box)) {
            visit(0u);
        }
        if (part_count != 0) {
            visit_tree(nodes, level_first, level_count, box, [&](u32 leaf) {
                if (spheres_overlap(part_box(leaf), box)) {
                    visit(leaf + 1);
                }
            });
        }
    }
};

// Karoların şekilleri dünyanın dizisinde yer tutmaz: numarada karonun yuvası ve karodaki yeri vardır.
inline constexpr u32 tile_slots = 256; // 16 x 16
inline constexpr u32 tile_shape_bit = 1u << 31;
inline constexpr u32 tile_part_bits = 22;
inline constexpr u32 max_tile_parts = (1u << tile_part_bits) - 1;

[[nodiscard]] inline u32 tile_shape_number(u32 slot, u32 shape) {
    return tile_shape_bit | (slot << tile_part_bits) | shape;
}
[[nodiscard]] inline bool is_tile_shape(u32 number) {
    return (number & tile_shape_bit) != 0;
}
[[nodiscard]] inline u32 slot_of_tile_shape(u32 number) {
    return (number & ~tile_shape_bit) >> tile_part_bits;
}
[[nodiscard]] inline u32 place_in_tile(u32 number) {
    return number & max_tile_parts;
}

// Şekil numarasından şekle ve gövdeye, dünyanınkiler ve karolarınkiler. Yuvanın kendi gövde kaydı vardır.
struct ShapeTable {
    ShapeTable(const Shape* world_shapes) : shapes(world_shapes) {}
    ShapeTable(const Shape* world_shapes, const Tile* const* slot_tiles, u32 slot_bodies)
        : shapes(world_shapes), tiles(slot_tiles), first_tile_body(slot_bodies) {}

    [[nodiscard]] const Shape& operator[](u32 number) const {
        return is_tile_shape(number) ? tiles[slot_of_tile_shape(number)]->shapes[place_in_tile(number)]
                                     : shapes[number];
    }
    [[nodiscard]] u32 body_of(u32 number) const {
        return is_tile_shape(number) ? first_tile_body + slot_of_tile_shape(number) : shapes[number].body;
    }

    const Shape* shapes;
    const Tile* const* tiles = nullptr;
    u32 first_tile_body = 0;
};

} // namespace wimble::physics
