#include "wimble/physics/cook/tile_cook.h"

#include "wimble/math/quat.h"
#include "wimble/physics/collide_round.h"
#include "wimble/physics/cook/tree_cook.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/sort.h"

#include <cmath>
#include <cstring>

namespace wimble::physics {

namespace {

constexpr f64 max_height = 100'000.0; // basamak sayısı f32'de tam kalsın
constexpr usize sample_count = static_cast<usize>(tile_samples) * tile_samples;
constexpr usize cell_count = static_cast<usize>(tile_cells) * tile_cells;

bool cook_terrain(Arena& arena, const TileDesc& desc, Terrain& terrain) {
    u16* heights = arena.alloc_array<u16>(sample_count);
    u8* materials = desc.materials != nullptr ? arena.alloc_array<u8>(cell_count) : nullptr;
    if (heights == nullptr || (desc.materials != nullptr && materials == nullptr)) {
        return false;
    }
    const auto steps_at = [&desc](usize i) {
        return static_cast<i32>(std::floor(static_cast<f64>(desc.heights[i]) * 128.0 + 0.5));
    };
    i32 lowest = 0;
    i32 highest = 0;
    for (usize i = 0; i < sample_count; ++i) {
        if (!(std::abs(static_cast<f64>(desc.heights[i])) <= max_height)) { // NaN'da da
            return false;
        }
        const i32 steps = steps_at(i);
        lowest = i == 0 || steps < lowest ? steps : lowest;
        highest = i == 0 || steps > highest ? steps : highest;
    }
    if (highest - lowest > 0xFFFF) {
        return false;
    }
    for (usize i = 0; i < sample_count; ++i) {
        heights[i] = static_cast<u16>(steps_at(i) - lowest);
    }
    if (materials != nullptr) {
        std::memcpy(materials, desc.materials, cell_count);
    }
    terrain = {heights, materials, lowest, static_cast<f32>(lowest) * terrain_step,
               static_cast<f32>(highest) * terrain_step};
    return true;
}

// Bozuksa false.
bool cook_part(const ShapeDesc& desc, Shape& shape) {
    if (desc.type == ShapeType::hull && desc.hull != nullptr) {
        shape.hull = desc.hull;
    } else if (desc.type == ShapeType::mesh && desc.mesh != nullptr) {
        shape.mesh = desc.mesh;
    } else {
        return false;
    }
    const Material& material = desc.material;
    if (!(std::abs(length(desc.rotation) - 1.0f) <= 0.01f) || !std::isfinite(material.friction) ||
        !std::isfinite(material.restitution) || material.friction < 0.0f || material.restitution < 0.0f) {
        return false;
    }
    shape.type = desc.type;
    shape.offset = desc.offset;
    shape.rotation = normalize(desc.rotation);
    shape.body = no_index;
    shape.next = no_index;
    shape.radius = length(desc.offset) + outer_radius(shape);
    shape.material = material;
    return std::isfinite(shape.radius);
}

Bounds part_bounds(const Shape& shape) {
    const RelativeBounds box = relative_bounds(shape, Quat{0.0f, 0.0f, 0.0f, 1.0f});
    return {box.center - box.extent, box.center + box.extent};
}

const Tile* cook(Arena& arena, const TileDesc& desc) {
    const u32 count = desc.part_count;
    Tile* tile = arena.alloc_array<Tile>(1);
    Shape* shapes = static_cast<Shape*>(arena.alloc((static_cast<usize>(count) + 1) * sizeof(Shape), alignof(Shape)));
    if (tile == nullptr || shapes == nullptr) {
        return nullptr;
    }
    *tile = Tile{};
    tile->shapes = shapes;
    tile->part_count = count;
    shapes[0] = Shape{};
    shapes[0].type = ShapeType::terrain;
    shapes[0].terrain = &tile->terrain;
    shapes[0].rotation = {0.0f, 0.0f, 0.0f, 1.0f};
    shapes[0].body = no_index;
    shapes[0].next = no_index;
    shapes[0].material = desc.terrain;

    Bounds all = empty_bounds;
    if (desc.heights != nullptr) {
        if (!cook_terrain(arena, desc, tile->terrain)) {
            return nullptr;
        }
        tile->has_terrain = true;
        constexpr f32 size = static_cast<f32>(tile_size);
        include(all, {0.0f, tile->terrain.lowest, 0.0f});
        include(all, {size, tile->terrain.highest, size});
    }
    if (count != 0) {
        TreeNode* nodes =
            static_cast<TreeNode*>(arena.alloc(tree_node_count(count) * sizeof(TreeNode), alignof(TreeNode)));
        const ArenaMark scratch = arena.mark();
        u64* keys = arena.alloc_array<u64>(count);
        u64* key_scratch = arena.alloc_array<u64>(count);
        if (nodes == nullptr || keys == nullptr || key_scratch == nullptr) {
            return nullptr;
        }
        constexpr f32 least = -static_cast<f32>(tile_size);
        constexpr f32 most = 2.0f * static_cast<f32>(tile_size);
        Bounds parts = empty_bounds;
        for (u32 i = 0; i < count; ++i) {
            Shape shape{};
            if (!cook_part(desc.parts[i], shape)) {
                return nullptr;
            }
            const Bounds box = part_bounds(shape);
            if (!(box.lower.x >= least && box.lower.z >= least && box.upper.x <= most && box.upper.z <= most)) {
                return nullptr; // çift arama yalnızca bitişik karolara bakar
            }
            include(parts, box.lower);
            include(parts, box.upper);
        }
        for (u32 i = 0; i < count; ++i) {
            Shape shape{};
            (void)cook_part(desc.parts[i], shape);
            keys[i] = leaf_key(part_bounds(shape), parts, i);
        }
        sort_keys(keys, key_scratch, count, 0);
        for (u32 i = 0; i < count; ++i) {
            shapes[i + 1] = Shape{};
            (void)cook_part(desc.parts[static_cast<u32>(keys[i])], shapes[i + 1]);
        }
        tile->nodes = nodes;
        tile->level_count =
            build_tree(nodes, tile->level_first, count, [shapes](u32 leaf) { return part_bounds(shapes[leaf + 1]); });
        include(all, parts.lower);
        include(all, parts.upper);
        arena.rewind(scratch);
    }
    tile->lower = all.lower;
    tile->upper = all.upper;
    return tile;
}

} // namespace

const Tile* cook_tile(Arena& arena, const TileDesc& desc) {
    if (desc.part_count > max_tile_parts || (desc.part_count != 0 && desc.parts == nullptr)) {
        return nullptr;
    }
    const Material& material = desc.terrain;
    if (!std::isfinite(material.friction) || !std::isfinite(material.restitution) || material.friction < 0.0f ||
        material.restitution < 0.0f) {
        return nullptr;
    }
    const ArenaMark start = arena.mark();
    const Tile* tile = cook(arena, desc);
    if (tile == nullptr) {
        arena.rewind(start);
    }
    return tile;
}

} // namespace wimble::physics
