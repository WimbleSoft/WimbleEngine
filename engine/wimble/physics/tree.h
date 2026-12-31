#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/sort.h"
#include "wimble/physics/stages.h"
#include "wimble/physics/storage.h"

#include <bit>
#include <cmath>
#include <limits>

namespace wimble::physics {

// Read as a single 8-wide register. The tree looks only at the box.
struct alignas(simd_alignment) Aabb {
    Vec3 lower;
    f32 sphere_radius; // a sphere centered at the box's middle that also contains the shape, only in the pair search
    Vec3 upper;
    f32 upper_padding;
};
static_assert(sizeof(Aabb) == 32);

[[nodiscard]] inline bool overlaps(const Aabb& a, const Aabb& b) {
    return a.lower.x <= b.upper.x && b.lower.x <= a.upper.x && a.lower.y <= b.upper.y && b.lower.y <= a.upper.y &&
           a.lower.z <= b.upper.z && b.lower.z <= a.upper.z;
}
// Twice the middle is used: the f32 sum of lower and upper is always the same number as in the code that enlarges the
// sphere. The margin of one in a million is for the rounding here.
[[nodiscard]] inline bool spheres_overlap(const Aabb& a, const Aabb& b) {
    const Vec3 twice = (a.lower + a.upper) - (b.lower + b.upper);
    const f32 reach = 2.000002f * (a.sphere_radius + b.sphere_radius);
    return dot(twice, twice) <= reach * reach;
}
[[nodiscard]] inline bool contains(const Aabb& outer, const Aabb& inner) {
    return outer.lower.x <= inner.lower.x && outer.lower.y <= inner.lower.y && outer.lower.z <= inner.lower.z &&
           inner.upper.x <= outer.upper.x && inner.upper.y <= outer.upper.y && inner.upper.z <= outer.upper.z;
}

// Lower x, y, z and upper x, y, z, eight children each. The lower of an empty slot is plus and the upper minus
// infinity, it touches no box.
struct alignas(64) TreeNode {
    f32 bounds[6][8];
};
inline constexpr u32 max_tree_levels = 8;

// The leaf slots that touch box in a tree whose nodes are laid out level by level, visit(u32 slot). The children of
// node n are 8n to 8n + 7 on the level below, those of level 0 are leaf slots. level_first is the first node of the
// level in nodes.
template <class F>
void visit_tree(const TreeNode* nodes, const u32* level_first, u32 level_count, const Aabb& box, const F& visit) {
    constexpr u32 level_shift = 28;
    const Vec3W<f32x8> lower{splat<f32x8>(box.lower.x), splat<f32x8>(box.lower.y), splat<f32x8>(box.lower.z)};
    const Vec3W<f32x8> upper{splat<f32x8>(box.upper.x), splat<f32x8>(box.upper.y), splat<f32x8>(box.upper.z)};
    // At most seven nodes wait per level.
    u32 stack[7 * max_tree_levels + 1];
    u32 depth = 0;
    stack[depth++] = (level_count - 1) << level_shift;
    while (depth != 0) {
        const u32 entry = stack[--depth];
        const u32 level = entry >> level_shift;
        const u32 index = entry & ((1u << level_shift) - 1);
        const TreeNode& node = nodes[level_first[level] + index];
        const auto x = mask_and(less_equal(load_aligned<f32x8>(node.bounds[0]), upper.x),
                                less_equal(lower.x, load_aligned<f32x8>(node.bounds[3])));
        const auto y = mask_and(less_equal(load_aligned<f32x8>(node.bounds[1]), upper.y),
                                less_equal(lower.y, load_aligned<f32x8>(node.bounds[4])));
        const auto z = mask_and(less_equal(load_aligned<f32x8>(node.bounds[2]), upper.z),
                                less_equal(lower.z, load_aligned<f32x8>(node.bounds[5])));
        u32 lanes = bits(mask_and(x, mask_and(y, z)));
        while (lanes != 0) {
            const u32 child = index * 8 + static_cast<u32>(std::countr_zero(lanes));
            lanes &= lanes - 1;
            if (level == 0) {
                visit(child);
            } else {
                stack[depth++] = ((level - 1) << level_shift) | child;
            }
        }
    }
}

// A ray or a swept box against boxes. The size of the swept one and the rounding margin are in the starting point: each
// face is looked at from its own point.
struct BoxRay {
    f32 near_start[3]; // for the face crossed first
    f32 far_start[3];
    f32 inverse[3]; // the inverse of the direction, never infinite
    u32 near_row[3]; // the TreeNode::bounds row of the face crossed first
};
// The rounding of the division and the subtraction. The distance is shortened by this so that a box it touches is not
// missed.
inline constexpr f32 box_ray_slack = 4e-7f;

// start is in the same axes as the boxes, lower and upper are the box of the swept one relative to start.
inline void place_box_ray(BoxRay& ray, const DVec3& start, const DVec3& lower, const DVec3& upper) {
    const f64 starts[3] = {start.x, start.y, start.z};
    const f64 lowers[3] = {lower.x, lower.y, lower.z};
    const f64 uppers[3] = {upper.x, upper.y, upper.z};
    for (u32 axis = 0; axis < 3; ++axis) {
        // At 100 km from the origin f32 counts in steps of 8 mm.
        const f64 pad = 1e-5 + 3e-7 * (std::abs(starts[axis]) + uppers[axis] - lowers[axis]);
        const f32 at_lower = static_cast<f32>(starts[axis] + uppers[axis] + pad);
        const f32 at_upper = static_cast<f32>(starts[axis] + lowers[axis] - pad);
        const bool forward = ray.near_row[axis] < 3;
        ray.near_start[axis] = forward ? at_lower : at_upper;
        ray.far_start[axis] = forward ? at_upper : at_lower;
    }
}

// direction must be unit.
[[nodiscard]] inline BoxRay make_box_ray(const DVec3& start, const DVec3& direction, const DVec3& lower,
                                         const DVec3& upper) {
    const f64 values[3] = {direction.x, direction.y, direction.z};
    BoxRay ray{};
    for (u32 axis = 0; axis < 3; ++axis) {
        // A ray that stands still on one axis: it drifts a micron in a thousand kilometers, the margin covers it.
        const f64 value = std::abs(values[axis]) < 1e-12 ? (values[axis] < 0.0 ? -1e-12 : 1e-12) : values[axis];
        ray.inverse[axis] = static_cast<f32>(1.0 / value);
        ray.near_row[axis] = value > 0.0 ? axis : axis + 3;
    }
    place_box_ray(ray, start, lower, upper);
    return ray;
}

// The distance at which it enters the box, it cannot be larger than the true one. Infinity if it does not touch.
[[nodiscard]] inline f32 distance_to_box(const BoxRay& ray, const Vec3& lower, const Vec3& upper) {
    const f32 bounds[6] = {lower.x, lower.y, lower.z, upper.x, upper.y, upper.z};
    f32 begin = 0.0f;
    f32 end = std::numeric_limits<f32>::infinity();
    for (u32 axis = 0; axis < 3; ++axis) {
        const u32 row = ray.near_row[axis];
        const f32 near_face = (bounds[row] - ray.near_start[axis]) * ray.inverse[axis];
        const f32 far_face = (bounds[(row + 3) % 6] - ray.far_start[axis]) * ray.inverse[axis];
        begin = near_face > begin ? near_face : begin;
        end = far_face < end ? far_face : end;
    }
    begin *= 1.0f - box_ray_slack;
    return begin <= end * (1.0f + box_ray_slack) ? begin : std::numeric_limits<f32>::infinity();
}

// At most eight rays walk the tree together: a node comes from memory once and its eight children are tried for each
// ray with a single instruction. visit(slot, bits of the rays), from the near box to the far. limits is the distance to
// search per ray, visit can shorten it; boxes at exactly that distance are visited too.
template <class F>
void visit_tree_along(const TreeNode* nodes, const u32* level_first, u32 level_count, const BoxRay* rays, u32 ray_bits,
                      const f64* limits, const F& visit) {
    constexpr u32 level_shift = 28;
    struct Entry {
        u32 node;
        u32 rays;
        f32 distance;
    };
    Entry stack[7 * max_tree_levels + 1];
    u32 depth = 0;
    stack[depth++] = {(level_count - 1) << level_shift, ray_bits, 0.0f};
    while (depth != 0) {
        const Entry entry = stack[--depth];
        const u32 level = entry.node >> level_shift;
        const u32 index = entry.node & ((1u << level_shift) - 1);
        const TreeNode& node = nodes[level_first[level] + index];
        u32 hits[8] = {};
        f32 nearest[8] = {};
        for (u32 left = entry.rays; left != 0; left &= left - 1) {
            const u32 number = static_cast<u32>(std::countr_zero(left));
            if (static_cast<f64>(entry.distance) > limits[number]) {
                continue;
            }
            const BoxRay& ray = rays[number];
            f32x8 begin = splat<f32x8>(0.0f);
            f32x8 end = splat<f32x8>(static_cast<f32>(limits[number]));
            for (u32 axis = 0; axis < 3; ++axis) {
                const u32 row = ray.near_row[axis];
                const f32x8 inverse = splat<f32x8>(ray.inverse[axis]);
                begin = max((load_aligned<f32x8>(node.bounds[row]) - splat<f32x8>(ray.near_start[axis])) * inverse,
                            begin);
                end = min((load_aligned<f32x8>(node.bounds[(row + 3) % 6]) - splat<f32x8>(ray.far_start[axis])) *
                              inverse,
                          end);
            }
            begin = begin * splat<f32x8>(1.0f - box_ray_slack);
            alignas(simd_alignment) f32 distances[8];
            store(distances, begin);
            for (u32 lanes = bits(less_equal(begin, end * splat<f32x8>(1.0f + box_ray_slack))); lanes != 0;
                 lanes &= lanes - 1) {
                const u32 lane = static_cast<u32>(std::countr_zero(lanes));
                nearest[lane] = hits[lane] == 0 || distances[lane] < nearest[lane] ? distances[lane] : nearest[lane];
                hits[lane] |= 1u << number;
            }
        }
        u32 order[8] = {};
        u32 count = 0;
        for (u32 lane = 0; lane < 8; ++lane) {
            if (hits[lane] == 0) {
                continue;
            }
            u32 place = count++;
            for (; place > 0 && nearest[order[place - 1]] > nearest[lane]; --place) {
                order[place] = order[place - 1];
            }
            order[place] = lane;
        }
        if (level == 0) {
            for (u32 i = 0; i < count; ++i) {
                u32 wanted = 0;
                for (u32 left = hits[order[i]]; left != 0; left &= left - 1) {
                    const u32 number = static_cast<u32>(std::countr_zero(left));
                    wanted |= static_cast<f64>(nearest[order[i]]) <= limits[number] ? 1u << number : 0u;
                }
                if (wanted != 0) {
                    visit(index * 8 + order[i], wanted);
                }
            }
        } else {
            for (u32 i = count; i-- > 0;) {
                stack[depth++] = {((level - 1) << level_shift) | (index * 8 + order[i]), hits[order[i]],
                                  nearest[order[i]]};
            }
        }
    }
}

// A search tree with eight children. The boxes are laid out in their spatial order and the nodes are consecutive groups
// of eight in this order; so no child address is stored, and only the nodes above a changed box are refreshed.
// A query changes nothing and can be made from any thread at the same time.
//
// An added number goes to the end of the order, the last one takes the place of one that leaves: for a few changes a
// refresh is enough.
//
// Building and refreshing are added to StageRunner as stages. Until those stages are done boxes, keys and scratch must
// live and no query may be made.
class BoxTree {
public:
    static constexpr u32 max_levels = max_tree_levels;
    static constexpr u32 max_build_stages = 4 + KeySort::max_stages + max_levels;

    // The numbers are smaller than capacity too. WIMBLE_CHECK if there is no space.
    void init(Arena& arena, u32 capacity);

    // No query is made until the tree is rebuilt or refreshed.
    void insert(u32 id);
    void remove(u32 id);
    [[nodiscard]] bool is_stale() const { return is_stale_; }
    // A refresh gives the right result too, but the tree has degraded so much that queries get slower. It looks at a
    // count and not at time: the order of the tree stays the same in every run.
    [[nodiscard]] bool needs_build() const { return wear_ > count_; }
    void count_moves(u32 moved) { wear_ += moved; }
    [[nodiscard]] u32 size() const { return count_; }

    // boxes is indexed by number. keys and scratch are workspaces of length size().
    void add_build_stages(StageRunner& runner, const Aabb* boxes, u64* keys, u64* scratch);
    // A number whose box changed. From any thread, before the refresh stages.
    void mark_changed(u32 id) { changed_[0].set_once(slots_[id] / 8); }
    // Between steps, from one thread: a number whose box grew. The shape stays where it is, so queries are right with
    // the old nodes too and the tree does not count as outdated, the new box goes in with the refresh of the next step.
    void mark_grown(u32 id) {
        mark_changed(id);
        ++wear_;
        has_grown_ = true;
    }
    [[nodiscard]] bool needs_update() const { return is_stale_ || has_grown_; }
    // Only the branches of the ones marked, added and removed.
    void add_refit_stages(StageRunner& runner, const Aabb* boxes);

    // visit(u32 id) for each number whose box touches box. The order depends only on the tree and box.
    template <class F>
    void query(const Aabb& box, const F& visit) const {
        WIMBLE_ASSERT(!is_stale_, "tree is queried before it is updated");
        if (count_ == 0) {
            return;
        }
        visit_tree(nodes_, level_first_, level_count_, box, [&](u32 slot) { visit(ids_[slot]); });
    }

    // The two below can also be called between steps: if a body was added or removed the tree is outdated until the
    // next step and all boxes are looked at one by one. boxes is indexed by number.

    // visit(u32 id), like query.
    template <class F>
    void query_now(const Aabb* boxes, const Aabb& box, const F& visit) const {
        if (!is_stale_) {
            query(box, visit);
            return;
        }
        for (u32 slot = 0; slot < count_; ++slot) {
            if (overlaps(boxes[ids_[slot]], box)) {
                visit(ids_[slot]);
            }
        }
    }
    // visit(u32 id, bits of the rays), like visit_tree_along. In an outdated tree the order is not by distance.
    template <class F>
    void cast_now(const Aabb* boxes, const BoxRay* rays, u32 ray_bits, const f64* limits, const F& visit) const {
        if (count_ == 0 || ray_bits == 0) {
            return;
        }
        if (!is_stale_) {
            visit_tree_along(nodes_, level_first_, level_count_, rays, ray_bits, limits,
                             [&](u32 slot, u32 hits) { visit(ids_[slot], hits); });
            return;
        }
        for (u32 slot = 0; slot < count_; ++slot) {
            const Aabb& box = boxes[ids_[slot]];
            u32 hits = 0;
            for (u32 left = ray_bits; left != 0; left &= left - 1) {
                const u32 number = static_cast<u32>(std::countr_zero(left));
                hits |= static_cast<f64>(distance_to_box(rays[number], box.lower, box.upper)) <= limits[number]
                            ? 1u << number
                            : 0u;
            }
            if (hits != 0) {
                visit(ids_[slot], hits);
            }
        }
    }

private:
    using Node = TreeNode;

    // The bounds of the centers one worker has seen.
    struct alignas(64) Range {
        Vec3 lower;
        Vec3 upper;
    };
    struct Level {
        BoxTree* tree;
        u32 number;
    };

    template <void (BoxTree::*Function)(u32 begin, u32 end, u32 worker)>
    static void stage(void* context, u32 begin, u32 end, u32 worker) {
        (static_cast<BoxTree*>(context)->*Function)(begin, end, worker);
    }

    void update_levels();
    void measure(u32 begin, u32 end, u32 worker);
    void choose_grid(u32, u32, u32);
    void write_keys(u32 begin, u32 end, u32 worker);
    void read_keys(u32 begin, u32 end, u32 worker);
    static void refit_nodes(void* context, u32 begin, u32 end, u32 worker);
    static void refit_changed_nodes(void* context, u32 begin, u32 end, u32 worker);
    void refit(u32 level, u32 index);

    Node* nodes_ = nullptr;
    u32* ids_ = nullptr; // from the place in the order to the number
    u32* slots_ = nullptr; // from the number to the place in the order
    u32 capacity_ = 0;
    u32 count_ = 0;
    u32 peak_count_ = 0; // the most since the last build or refresh, the marks reach up to this
    u32 wear_ = 0; // since the last build
    bool is_stale_ = false;
    bool has_grown_ = false;
    u32 level_count_ = 0;
    // Level 0 is the leaves; from the upper limit, so nodes do not move when the tree grows.
    u32 level_first_[max_levels] = {};
    u32 level_size_[max_levels] = {};
    AtomicBits changed_[max_levels]; // per level, the nodes whose box changed

    // Used while the stages are running.
    const Aabb* boxes_ = nullptr;
    u64* keys_ = nullptr;
    Vec3 grid_lower_{};
    f32 grid_scale_ = 0.0f;
    Level levels_[max_levels] = {};
    KeySort sort_;
    Range ranges_[JobSystem::max_workers] = {};
};

} // namespace wimble::physics
