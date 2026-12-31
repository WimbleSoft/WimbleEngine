#include "wimble/physics/tree.h"

#include <limits>

namespace wimble::physics {

namespace {

constexpr f32 infinity = std::numeric_limits<f32>::infinity();

constexpr u32 items_per_part = 256;
constexpr u32 nodes_per_part = 32;
// A number that is added or leaves degrades it as much as this many boxes that move: the box that takes its place
// always comes from far away.
constexpr u32 edit_wear = 4;

// Puts two spaces between each of the bits.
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

Vec3 twice_center(const Aabb& box) {
    return box.lower + box.upper;
}

Vec3 smaller_of(const Vec3& a, const Vec3& b) {
    return {a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z};
}
Vec3 larger_of(const Vec3& a, const Vec3& b) {
    return {a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z};
}

} // namespace

void BoxTree::init(Arena& arena, u32 capacity) {
    u32 nodes = 0;
    u32 levels = 0;
    for (u32 size = capacity; levels == 0 || size > 1; ++levels) {
        WIMBLE_CHECK(capacity != 0 && levels < max_levels, "tree capacity %u is out of range", capacity);
        size = size / 8 + (size % 8 != 0 ? 1u : 0u);
        level_first_[levels] = nodes;
        nodes += size;
        changed_[levels].init(arena, size);
    }
    nodes_ = require_array<Node>(arena, nodes);
    ids_ = require_array<u32>(arena, capacity);
    slots_ = require_array<u32>(arena, capacity);
    capacity_ = capacity;
    count_ = 0;
    peak_count_ = 0;
    wear_ = 0;
    is_stale_ = false;
    has_grown_ = false;
    level_count_ = 0;
}

void BoxTree::insert(u32 id) {
    WIMBLE_ASSERT(id < capacity_ && count_ < capacity_);
    changed_[0].set_once(count_ / 8);
    slots_[id] = count_;
    ids_[count_++] = id;
    peak_count_ = count_ > peak_count_ ? count_ : peak_count_;
    wear_ += edit_wear;
    is_stale_ = true;
}

void BoxTree::remove(u32 id) {
    const u32 slot = slots_[id];
    WIMBLE_ASSERT(slot < count_ && ids_[slot] == id);
    const u32 last = ids_[--count_];
    ids_[slot] = last;
    slots_[last] = slot;
    changed_[0].set_once(slot / 8);
    changed_[0].set_once(count_ / 8);
    wear_ += edit_wear;
    is_stale_ = true;
}

void BoxTree::update_levels() {
    level_count_ = 0;
    for (u32 nodes = count_; nodes > (level_count_ == 0 ? 0u : 1u); ++level_count_) {
        nodes = (nodes + 7) / 8;
        level_size_[level_count_] = nodes;
    }
}

void BoxTree::add_build_stages(StageRunner& runner, const Aabb* boxes, u64* keys, u64* scratch) {
    // All nodes will be refreshed, so the old marks no longer count.
    changed_[0].clear((peak_count_ + 7) / 8);
    peak_count_ = count_;
    wear_ = 0;
    is_stale_ = false;
    has_grown_ = false;
    update_levels();
    if (count_ == 0) {
        return;
    }
    boxes_ = boxes;
    keys_ = keys;
    for (Range& range : ranges_) {
        range = {{infinity, infinity, infinity}, {-infinity, -infinity, -infinity}};
    }

    runner.add(&BoxTree::stage<&BoxTree::measure>, this, count_, items_per_part);
    runner.add(&BoxTree::stage<&BoxTree::choose_grid>, this, 1, 1);
    runner.add(&BoxTree::stage<&BoxTree::write_keys>, this, count_, items_per_part);
    sort_.add_stages(runner, keys, scratch, count_);
    runner.add(&BoxTree::stage<&BoxTree::read_keys>, this, count_, items_per_part);
    for (u32 level = 0; level < level_count_; ++level) {
        levels_[level] = {this, level};
        runner.add(&BoxTree::refit_nodes, &levels_[level], level_size_[level], nodes_per_part);
    }
}

void BoxTree::add_refit_stages(StageRunner& runner, const Aabb* boxes) {
    boxes_ = boxes;
    is_stale_ = false;
    has_grown_ = false;
    update_levels();
    u32 nodes = peak_count_;
    if (count_ == 0) {
        changed_[0].clear((nodes + 7) / 8);
    }
    for (u32 level = 0; level < level_count_; ++level) {
        nodes = (nodes + 7) / 8;
        levels_[level] = {this, level};
        runner.add(&BoxTree::refit_changed_nodes, &levels_[level], AtomicBits::words_for(nodes), 1);
    }
    peak_count_ = count_;
}

// --- Setup ---

// Minimum and maximum, unlike a sum, are the same in whatever order they are combined.
void BoxTree::measure(u32 begin, u32 end, u32 worker) {
    Range range = ranges_[worker];
    for (u32 i = begin; i < end; ++i) {
        const Vec3 center = twice_center(boxes_[ids_[i]]);
        range.lower = smaller_of(center, range.lower);
        range.upper = larger_of(center, range.upper);
    }
    ranges_[worker] = range;
}

void BoxTree::choose_grid(u32, u32, u32) {
    Range all = ranges_[0];
    for (const Range& range : ranges_) {
        all.lower = smaller_of(range.lower, all.lower);
        all.upper = larger_of(range.upper, all.upper);
    }
    const Vec3 size = all.upper - all.lower;
    const f32 wider = size.x > size.y ? size.x : size.y;
    const f32 widest = wider > size.z ? wider : size.z;
    grid_lower_ = all.lower;
    grid_scale_ = widest > 0.0f ? 1023.0f / widest : 0.0f;
}

void BoxTree::write_keys(u32 begin, u32 end, u32) {
    for (u32 i = begin; i < end; ++i) {
        const Vec3 center = twice_center(boxes_[ids_[i]]) - grid_lower_;
        const u32 code = spread_bits(grid_cell(center.x, grid_scale_)) |
                         (spread_bits(grid_cell(center.y, grid_scale_)) << 1) |
                         (spread_bits(grid_cell(center.z, grid_scale_)) << 2);
        keys_[i] = (static_cast<u64>(code) << 32) | ids_[i];
    }
}

void BoxTree::read_keys(u32 begin, u32 end, u32) {
    for (u32 i = begin; i < end; ++i) {
        const u32 id = static_cast<u32>(keys_[i]);
        ids_[i] = id;
        slots_[id] = i;
    }
}

// --- Nodes ---

void BoxTree::refit_nodes(void* context, u32 begin, u32 end, u32) {
    const Level& level = *static_cast<const Level*>(context);
    for (u32 index = begin; index < end; ++index) {
        level.tree->refit(level.number, index);
    }
}

// The changed nodes of the level, in blocks of 64. Marks their parents for the stage of the next level.
void BoxTree::refit_changed_nodes(void* context, u32 begin, u32 end, u32) {
    const Level& level = *static_cast<const Level*>(context);
    BoxTree& tree = *level.tree;
    const bool has_parent = level.number + 1 < tree.level_count_;
    for (u32 word = begin; word < end; ++word) {
        for (u64 left = tree.changed_[level.number].take_word(word); left != 0; left &= left - 1) {
            const u32 index = word * 64 + static_cast<u32>(std::countr_zero(left));
            // A node emptied when the tree shrank does not exist itself, but its parent still counts it.
            if (index < tree.level_size_[level.number]) {
                tree.refit(level.number, index);
            }
            if (has_parent) {
                tree.changed_[level.number + 1].set_once(index / 8);
            }
        }
    }
}

void BoxTree::refit(u32 level, u32 index) {
    static constexpr Aabb nothing{{infinity, infinity, infinity}, 0.0f, {-infinity, -infinity, -infinity}, 0.0f};
    Node& node = nodes_[level_first_[level] + index];
    f32x8 rows[8];
    if (level == 0) {
        // When eight boxes are read and transposed the rows become lower x, y, z, padding, upper x, y, z, padding.
        for (u32 lane = 0; lane < 8; ++lane) {
            const u32 slot = index * 8 + lane;
            const Aabb& box = slot < count_ ? boxes_[ids_[slot]] : nothing;
            rows[lane] = load_aligned<f32x8>(reinterpret_cast<const f32*>(&box));
        }
        transpose8x8(rows);
        for (u32 axis = 0; axis < 3; ++axis) {
            store(node.bounds[axis], rows[axis]);
            store(node.bounds[axis + 3], rows[axis + 4]);
        }
        return;
    }

    const Node* const children = nodes_ + level_first_[level - 1];
    const u32 child_count = level_size_[level - 1];
    for (u32 bound = 0; bound < 6; ++bound) {
        const bool is_lower = bound < 3;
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

} // namespace wimble::physics
