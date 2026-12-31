#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/physics/tree.h"

#include <limits>

// The tree of a triangle mesh and of a tile, built once from boxes that do not change.
namespace wimble::physics {

struct Bounds {
    Vec3 lower;
    Vec3 upper;
};
inline constexpr f32 no_bound = std::numeric_limits<f32>::infinity();
inline constexpr Bounds empty_bounds{{no_bound, no_bound, no_bound}, {-no_bound, -no_bound, -no_bound}};

inline void include(Bounds& bounds, const Vec3& p) {
    bounds.lower = {p.x < bounds.lower.x ? p.x : bounds.lower.x, p.y < bounds.lower.y ? p.y : bounds.lower.y,
                    p.z < bounds.lower.z ? p.z : bounds.lower.z};
    bounds.upper = {p.x > bounds.upper.x ? p.x : bounds.upper.x, p.y > bounds.upper.y ? p.y : bounds.upper.y,
                    p.z > bounds.upper.z ? p.z : bounds.upper.z};
}

[[nodiscard]] inline u32 spread_bits(u32 value) {
    value = (value | (value << 16)) & 0x030000FFu;
    value = (value | (value << 8)) & 0x0300F00Fu;
    value = (value | (value << 4)) & 0x030C30C3u;
    return (value | (value << 2)) & 0x09249249u;
}

[[nodiscard]] inline u32 grid_step(f32 value, f32 lower, f32 upper) {
    const f32 size = upper - lower;
    const f32 step = size > 0.0f ? (value - lower) / size * 1023.0f : 0.0f;
    return step > 0.0f ? (step < 1023.0f ? static_cast<u32>(step) : 1023u) : 0u;
}

// So that nearby boxes sit side by side in the tree: the upper half is the spatial order of the box's middle, the lower
// half the index.
[[nodiscard]] inline u64 leaf_key(const Bounds& box, const Bounds& all, u32 index) {
    const Vec3 middle = box.lower * 0.5f + box.upper * 0.5f;
    const u32 code = spread_bits(grid_step(middle.x, all.lower.x, all.upper.x)) |
                     (spread_bits(grid_step(middle.y, all.lower.y, all.upper.y)) << 1) |
                     (spread_bits(grid_step(middle.z, all.lower.z, all.upper.z)) << 2);
    return (static_cast<u64>(code) << 32) | index;
}

// leaf_count cannot be 0.
[[nodiscard]] inline u32 tree_node_count(u32 leaf_count) {
    u32 total = 0;
    u32 level_nodes = leaf_count;
    do {
        level_nodes = (level_nodes + 7) / 8;
        total += level_nodes;
    } while (level_nodes != 1);
    return total;
}

// In visit_tree's layout. leaf_bounds(leaf) gives the bounds, the return value is the number of levels.
template <class F>
u32 build_tree(TreeNode* nodes, u32 (&level_first)[max_tree_levels], u32 leaf_count, const F& leaf_bounds) {
    u32 level = 0;
    u32 node_count = 0;
    u32 children = leaf_count;
    do {
        level_first[level] = node_count;
        const u32 level_nodes = (children + 7) / 8;
        for (u32 slot = 0; slot < level_nodes * 8; ++slot) {
            Bounds bounds = empty_bounds;
            if (slot < children && level == 0) {
                bounds = leaf_bounds(slot);
            } else if (slot < children) {
                const TreeNode& child = nodes[level_first[level - 1] + slot];
                for (u32 lane = 0; lane < 8; ++lane) {
                    include(bounds, {child.bounds[0][lane], child.bounds[1][lane], child.bounds[2][lane]});
                    include(bounds, {child.bounds[3][lane], child.bounds[4][lane], child.bounds[5][lane]});
                }
            }
            const f32 values[6] = {bounds.lower.x, bounds.lower.y, bounds.lower.z,
                                   bounds.upper.x, bounds.upper.y, bounds.upper.z};
            for (u32 axis = 0; axis < 6; ++axis) {
                nodes[node_count + slot / 8].bounds[axis][slot % 8] = values[axis];
            }
        }
        node_count += level_nodes;
        children = level_nodes;
        ++level;
    } while (children != 1);
    return level;
}

} // namespace wimble::physics
