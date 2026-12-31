#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/mesh.h"
#include "wimble/physics/tree.h"
#include "wimble/physics/types.h"

#include <cmath>

namespace wimble::physics {

inline constexpr i32 tile_size = 256; // m, cells are 1 m
// Together with the neighbor's border: samples are -1 to 257, cells -1 to 256.
inline constexpr i32 tile_samples = tile_size + 3;
inline constexpr i32 tile_cells = tile_size + 2;
inline constexpr f32 terrain_step = 1.0f / 128.0f; // the height step
inline constexpr u8 terrain_hole = 255;

struct CellRange {
    i32 first;
    i32 last;
};
// The cells between lower and upper, within least and most. If there are none, last is smaller than first.
[[nodiscard]] inline CellRange cells_between(f32 lower, f32 upper, i32 least, i32 most) {
    const f32 low = lower > static_cast<f32>(least) ? lower : static_cast<f32>(least);
    const f32 high = upper < static_cast<f32>(most) ? upper : static_cast<f32>(most);
    return {static_cast<i32>(std::floor(low)), static_cast<i32>(std::floor(high))};
}

// A height field, relative to the tile's corner. The diagonal of a cell goes from (x, z) to (x + 1, z + 1), the first
// triangle is the one on the z side. Triangles are not stored; their numbers are cell * 2 + triangle.
struct Terrain {
    const u16* heights; // [z][x], the first sample is (-1, -1)
    const u8* materials; // per cell, the first is (-1, -1); if null the shape's material applies
    i32 base; // the lowest place, in steps: neighbors with different bases still give the same number at the border
    f32 lowest;
    f32 highest;

    [[nodiscard]] f32 height(i32 x, i32 z) const {
        return static_cast<f32>(base + heights[(z + 1) * tile_samples + x + 1]) * terrain_step;
    }
    // Outside the map is a hole too.
    [[nodiscard]] bool is_hole(i32 x, i32 z) const {
        return x < -1 || z < -1 || x > tile_size || z > tile_size ||
               (materials != nullptr && materials[(z + 1) * tile_cells + x + 1] == terrain_hole);
    }
    // Minus infinity in a hole.
    [[nodiscard]] f32 height_at(f32 x, f32 z) const;
    // Can the box touch the surface in a cell of this tile.
    [[nodiscard]] bool touches(const Aabb& box) const;

    // --- The interface shared with TriangleMesh ---

    // The triangle at the border belongs to the neighboring tile: here it only says who will claim the contact.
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

// The material number at that triangle of the shape. For a shape without triangles, triangle is not read.
[[nodiscard]] inline u8 material_of(const Shape& shape, u32 triangle) {
    if (shape.type == ShapeType::terrain && shape.terrain->materials != nullptr) {
        return shape.terrain->materials[triangle / 2];
    }
    if (shape.type == ShapeType::mesh && shape.mesh->has_materials) {
        return shape.mesh->triangles[triangle].material;
    }
    return shape.material;
}

// A square of 256 m. Written by cook_tile, all of its memory is the caller's. The same tile can be placed in several
// places.
struct Tile {
    Terrain terrain; // empty unless has_terrain
    bool has_terrain;
    Vec3 lower; // the bounds of the terrain and the parts, relative to the tile's corner
    Vec3 upper;
    const Shape* shapes; // 0 is the terrain, the rest are static parts, in the leaf order of the tree
    u32 part_count;
    u32 level_count;
    u32 level_first[max_tree_levels];
    const TreeNode* nodes;

    // The box without margin, from the leaf. Storing it separately would take another 32 bytes per part.
    [[nodiscard]] Aabb part_box(u32 leaf) const;
    // query applied to a single shape.
    [[nodiscard]] bool touches(u32 shape, const Aabb& box) const;
    // visit(place in shapes) for each shape whose box and sphere touch those of box.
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

// The shapes of the tiles take no space in the world's array: the number holds the tile's slot and the place in the
// tile.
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

// From a shape number to the shape and the body, those of the world and those of the tiles. A slot has its own body
// record.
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
