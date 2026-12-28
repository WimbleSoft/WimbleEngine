#include "wimble/physics/tree.h"

#include "wimble/core/assert.h"
#include "wimble/physics/sort.h"
#include "wimble/physics/storage.h"

#include <limits>

namespace wimble::physics {

namespace {

constexpr f32 infinity = std::numeric_limits<f32>::infinity();

// Bitlerin arasına ikişer boşluk koyar.
u32 spread_bits(u32 value) {
    value = (value | (value << 16)) & 0x030000FF;
    value = (value | (value << 8)) & 0x0300F00F;
    value = (value | (value << 4)) & 0x030C30C3;
    value = (value | (value << 2)) & 0x09249249;
    return value;
}

u32 grid_cell(f32 distance, f32 scale) {
    const u32 cell = static_cast<u32>(distance * scale);
    return cell < 1023 ? cell : 1023;
}

} // namespace

void BoxTree::init(Arena& arena, u32 capacity) {
    u32 nodes = 0;
    u32 levels = 0;
    for (u32 size = capacity; levels == 0 || size > 1; ++levels) {
        size = size / 8 + (size % 8 != 0 ? 1u : 0u);
        nodes += size;
    }
    WIMBLE_CHECK(capacity != 0 && levels <= max_levels, "tree capacity %u is out of range", capacity);
    nodes_ = require_array<Node>(arena, nodes);
    ids_ = require_array<u32>(arena, capacity);
    capacity_ = capacity;
    count_ = 0;
    level_count_ = 0;
}

void BoxTree::build(const Aabb* boxes, const u32* ids, u32 count, u64* keys, u64* scratch) {
    WIMBLE_ASSERT(count <= capacity_);
    count_ = count;
    level_count_ = 0;
    if (count == 0) {
        return;
    }

    const auto twice_center = [boxes](u32 id) { return boxes[id].lower + boxes[id].upper; };
    Vec3 lower = twice_center(ids[0]);
    Vec3 upper = lower;
    for (u32 i = 1; i < count; ++i) {
        const Vec3 center = twice_center(ids[i]);
        lower = {center.x < lower.x ? center.x : lower.x, center.y < lower.y ? center.y : lower.y,
                 center.z < lower.z ? center.z : lower.z};
        upper = {center.x > upper.x ? center.x : upper.x, center.y > upper.y ? center.y : upper.y,
                 center.z > upper.z ? center.z : upper.z};
    }
    const Vec3 size = upper - lower;
    const f32 wider = size.x > size.y ? size.x : size.y;
    const f32 widest = wider > size.z ? wider : size.z;
    const f32 scale = widest > 0.0f ? 1023.0f / widest : 0.0f;

    for (u32 i = 0; i < count; ++i) {
        const Vec3 center = twice_center(ids[i]) - lower;
        const u32 code = spread_bits(grid_cell(center.x, scale)) | (spread_bits(grid_cell(center.y, scale)) << 1) |
                         (spread_bits(grid_cell(center.z, scale)) << 2);
        keys[i] = (static_cast<u64>(code) << 32) | ids[i];
    }
    sort_keys(keys, scratch, count, 4);
    for (u32 i = 0; i < count; ++i) {
        ids_[i] = static_cast<u32>(keys[i]);
    }

    u32 first = 0;
    u32 nodes = count;
    do {
        nodes = (nodes + 7) / 8;
        level_first_[level_count_] = first;
        level_size_[level_count_] = nodes;
        first += nodes;
        ++level_count_;
    } while (nodes > 1);
    refit(boxes);
}

void BoxTree::refit(const Aabb* boxes) {
    if (count_ == 0) {
        return;
    }
    static constexpr Aabb nothing{{infinity, infinity, infinity}, 0.0f, {-infinity, -infinity, -infinity}, 0.0f};

    // Sekiz kutu okunup devrik alınınca satırlar alt x, y, z, dolgu, üst x, y, z, dolgu olur.
    for (u32 leaf = 0; leaf < level_size_[0]; ++leaf) {
        f32x8 rows[8];
        for (u32 lane = 0; lane < 8; ++lane) {
            const u32 slot = leaf * 8 + lane;
            const Aabb& box = slot < count_ ? boxes[ids_[slot]] : nothing;
            rows[lane] = load_aligned<f32x8>(reinterpret_cast<const f32*>(&box));
        }
        transpose8x8(rows);
        Node& node = nodes_[leaf];
        for (u32 axis = 0; axis < 3; ++axis) {
            store(node.bounds[axis], rows[axis]);
            store(node.bounds[axis + 3], rows[axis + 4]);
        }
    }

    for (u32 level = 1; level < level_count_; ++level) {
        const Node* const children = nodes_ + level_first_[level - 1];
        const u32 child_count = level_size_[level - 1];
        for (u32 index = 0; index < level_size_[level]; ++index) {
            Node& node = nodes_[level_first_[level] + index];
            for (u32 bound = 0; bound < 6; ++bound) {
                const bool is_lower = bound < 3;
                f32x8 rows[8];
                for (u32 lane = 0; lane < 8; ++lane) {
                    const u32 child = index * 8 + lane;
                    rows[lane] = child < child_count ? load_aligned<f32x8>(children[child].bounds[bound])
                                                     : splat<f32x8>(is_lower ? infinity : -infinity);
                }
                transpose8x8(rows);
                f32x8 merged = rows[0];
                for (u32 lane = 1; lane < 8; ++lane) {
                    merged = is_lower ? min(merged, rows[lane]) : max(merged, rows[lane]);
                }
                store(node.bounds[bound], merged);
            }
        }
    }
}

} // namespace wimble::physics
