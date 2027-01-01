#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/storage.h"
#include "wimble/physics/tiles.h"

#include <atomic>

namespace wimble::physics {

struct ManifoldPoint {
    Vec3 anchor_a; // relative to the position in A's record, in A's axes
    Vec3 anchor_b; // relative to B's, in B's axes
    f32 separation;
    f32 normal_impulse;
    u32 id;
};

// A contact surface. The solver writes its impulses, a new computation keeps them on the points with the same id. The
// solver reads only this and does not look at the pair. The distances of the points are from the last computation, the
// solver finds the current ones itself.
struct alignas(64) Manifold {
    ManifoldPoint points[4];
    Vec3 normal; // from A to B, in A's axes
    f32 friction_impulse[2];
    f32 twist_impulse;
    // Numbers, not coefficients: when the table changes the surface does not have to be touched. A shape made of
    // triangles is always A.
    u8 materials_a[4]; // per point, that of the first on an empty point
    u8 material_b;
    u32 body_a; // an empty slot if no_index
    u32 body_b;
    u8 point_count;
    u8 next_high; // number of the pair's next surface + 1, 0 if there is none. 24 bits to fit in 192 bytes
    u16 next_low;
    u32 slot; // its color and place in that color's list, no_index if it is not solved

    [[nodiscard]] u32 next() const {
        const u32 stored = (static_cast<u32>(next_high) << 16) | next_low;
        return stored == 0 ? no_index : stored - 1;
    }
    void set_next(u32 index) {
        next_high = static_cast<u8>((index + 1) >> 16);
        next_low = static_cast<u16>((index + 1) & 0xFFFF);
    }
};
static_assert(sizeof(Manifold) == 192);

// The list is solved in groups of eight. Outside the overflow set, no two surfaces of the same color touch the same
// moving body.
struct ContactColor {
    const u32* manifolds;
    u32 count;
    bool repeats_bodies; // the overflow set

    [[nodiscard]] u32 batch_count() const { return (count + 7) / 8; }
};

// restart: its body woke up and no longer counts as static. release: it has no points left, its slot is given back too.
enum class ColorChange : u8 { none, start, stop, restart, release };

// What is needed while coloring, side by side: colors are dealt out on one core, and if the surfaces themselves were
// read each would be a separate cache miss.
struct ColorRequest {
    u32 manifold;
    u32 body_a;
    u32 body_b;
    ColorChange change; // the caller's
    bool a_is_dynamic;
    bool b_is_dynamic;

    [[nodiscard]] bool both_dynamic() const { return a_is_dynamic && b_is_dynamic; }
};

// Two shapes whose enlarged boxes and spheres touch. B is the one with the smaller radius: relative motion is measured
// at B's farthest point, and the radius of a large floor would make every small rotation look like meters. Only a pair
// with points has a surface slot. A triangle mesh and a terrain are always A and can have several surfaces: the first
// is manifold, the rest are in the next() chain.
struct alignas(64) ContactPair {
    u32 shape_a; // the slot is empty if no_index
    u32 shape_b;
    u32 body_a;
    u32 body_b;
    // The pose at the last full computation, B relative to A. For a fast pair whose contact was made ahead, the
    // prediction for the moment of touching.
    Vec3 position;
    Quat rotation;
    f32 allowed_motion; // the surface is not computed again unless it has moved this much since then
    // In that pose, along the axis that separates them or overlaps the least. no_separation if it is not known: for a
    // triangle mesh and a pair for which there was no room.
    f32 separation;
    f32 radius_b;
    u32 manifold; // no_index if there is none
    // For a triangle mesh a is the length of the chain and b the touching surfaces; if b is larger the pair is waiting
    // for the chain to grow.
    SatCache cache;
    u8 point_count; // the total of all its surfaces

    [[nodiscard]] bool has_mesh() const { return cache.axis == SatAxis::mesh; }
    [[nodiscard]] u32 surface_count() const { return has_mesh() ? cache.b : 1u; }
};
static_assert(sizeof(ContactPair) == 64);

[[nodiscard]] inline u64 pair_key(u32 shape, u32 other) {
    return shape < other ? (static_cast<u64>(shape) << 32) | other : (static_cast<u64>(other) << 32) | shape;
}

// The pool of pairs and surfaces, the table of existing shape pairs, the pair list per body and the colors. Changing
// calls other than fill come from one thread; has is not called during that time either.
class ContactSet {
public:
    // Color 0 is the overflow set: its surfaces can touch the same body, so its groups are solved in order on one core.
    static constexpr u32 color_count = 33;
    static constexpr u32 overflow_color = 0;

    // WIMBLE_CHECK if there is no space. max_awake is the upper limit of moving bodies solved at the same time.
    void init(Arena& arena, u32 max_pairs, u32 max_manifolds, u32 max_bodies, u32 max_awake);

    [[nodiscard]] bool has(u64 key) const;
    // Numbers are given from a dense range starting at 0. no_index if there is no space.
    u32 add(u64 key, const ShapeTable& shapes);
    void remove(u32 index);
    void remove_all_of(u32 body);
    void remove_between(u32 body, u32 other);
    // visit(pair) for each pair of the body. The order depends on timing and is not reflected in the result.
    template <class F>
    void for_each_of(u32 body, const F& visit) const {
        for (u32 self = body_links_[body].load(std::memory_order_relaxed); self != no_index;
             self = links_[self / 2].next[self % 2]) {
            visit(self / 2);
        }
    }

    // Bulk adding: reserve gives the numbers, fill fills pair i. Fillers can run at the same time; nothing else is read
    // from this object until all are done. The result is the same as calling add in order.
    struct NewPairs {
        IndexPool::Batch pairs;
        u32 first_live;
    };
    // count cannot exceed available().
    [[nodiscard]] NewPairs reserve(u32 count);
    u32 fill(const NewPairs& reserved, u32 i, u64 key, const ShapeTable& shapes);
    // Surface slots. count cannot exceed available_manifolds().
    [[nodiscard]] IndexPool::Batch take_manifolds(u32 count) { return manifold_pool_.take_batch(count); }
    // If it is being solved, takes it out of the solver first. Clearing the number in the pair is the caller's job.
    void release_manifold(u32 manifold);
    // Extends the chain of a triangle mesh pair to cache.b surfaces as far as space allows.
    void grow(u32 index);
    // Shortens the chain to cache.b surfaces. Releasing the ones cut off is the caller's job.
    void cut_chain(ContactPair& pair);
    // visit(surface number) for each surface of the pair.
    template <class F>
    void for_each_manifold(const ContactPair& pair, const F& visit) const {
        for (u32 i = pair.manifold; i != no_index; i = pair.has_mesh() ? manifolds_[i].next() : no_index) {
            visit(i);
        }
    }

    // change stays empty. A body with solver_index 0, so a sleeping one too, counts as static.
    [[nodiscard]] ColorRequest color_request(u32 manifold, const Body* bodies, const u32* solver_index) const;
    // Gives the surface a color. The color does not change until stop_solving. False if there is no space in the
    // solver.
    [[nodiscard]] bool start_solving(const ColorRequest& request);
    void stop_solving(u32 manifold);
    // Gives a freed color to a surface in the overflow set. False if there is no free color.
    bool leave_overflow(const ColorRequest& request);
    [[nodiscard]] ContactColor color(u32 index) const {
        return {color_lists_[index], color_sizes_[index], index == overflow_color};
    }
    // The color of Manifold::slot and its place in that color's list.
    [[nodiscard]] static u32 slot_color(u32 slot) { return slot >> slot_shift; }
    [[nodiscard]] static u32 slot_place(u32 slot) { return slot & ((1u << slot_shift) - 1); }
    // Putting to sleep in bulk: takes the surfaces without any awake moving body out of the color's list. Colors can be
    // processed at the same time. forget_colors clears the masks of the sleeping bodies, finish_drop is called at the
    // end.
    void drop_sleeping(u32 color, const Body* bodies, const u32* solver_index);
    void forget_colors(u32 body) { body_colors_[body] = 0; }
    void finish_drop();
    // The total number of groups of all colors does not exceed this.
    [[nodiscard]] u32 batch_capacity() const { return batch_capacity_; }

    // All pair numbers are smaller than this, some of the slots in between may be empty.
    [[nodiscard]] u32 end() const { return pair_pool_.end(); }
    // All surface numbers are smaller than this.
    [[nodiscard]] u32 manifold_end() const { return manifold_pool_.end(); }
    [[nodiscard]] u32 count() const { return pair_pool_.used(); }
    [[nodiscard]] u32 available() const { return pair_pool_.available(); }
    [[nodiscard]] u32 available_manifolds() const { return manifold_pool_.available(); }
    [[nodiscard]] ContactPair& pair(u32 index) { return pairs_[index]; }
    [[nodiscard]] const ContactPair& pair(u32 index) const { return pairs_[index]; }
    // The numbers of the pairs the step looks at, live_count() of them, unordered but the same in every run. A new pair
    // enters here, one with neither of its bodies awake leaves.
    [[nodiscard]] const u32* live_pairs() const { return live_; }
    [[nodiscard]] u32 live_count() const { return live_count_; }
    [[nodiscard]] bool is_live(u32 index) const { return live_places_[index] != no_index; }
    void put_to_sleep(u32 index);
    // Waking in bulk: set_live fills the reserved places, from several threads.
    [[nodiscard]] u32 reserve_live(u32 count) {
        const u32 first = live_count_;
        live_count_ += count;
        return first;
    }
    void set_live(u32 place, u32 index) {
        live_[place] = index;
        live_places_[index] = place;
    }
    [[nodiscard]] Manifold& manifold(u32 index) { return manifolds_[index]; }
    [[nodiscard]] const Manifold& manifold(u32 index) const { return manifolds_[index]; }

private:
    friend struct WorldTesting;

    static constexpr u64 empty_key = ~u64{0};

    // Link = pair number * 2 + side (0: A, 1: B).
    struct Links {
        u32 next[2];
        u32 previous[2];
    };

    [[nodiscard]] u32 home_slot(u64 key) const { return static_cast<u32>((key * 0x9E3779B97F4A7C15) >> key_shift_); }
    [[nodiscard]] u32 find_slot(u64 key) const;
    void insert_key(u64 key);
    void link(u32 index, u32 side, u32 body);
    void unlink(u32 index, u32 side, u32 body);
    void remove_doomed();

    ContactPair* pairs_ = nullptr;
    Links* links_ = nullptr;
    Manifold* manifolds_ = nullptr;
    u32* live_ = nullptr;
    u32* live_places_ = nullptr; // from the pair number to its place in live_, no_index if it sleeps
    u32 live_count_ = 0;
    // The layout of both depends on the timing of the fills and is not reflected in the result.
    std::atomic<u32>* body_links_ = nullptr; // the body's first link or no_index
    std::atomic<u64>* keys_ = nullptr; // a table with open addressing, at most half full
    AtomicBits doomed_; // the ordering of pairs to be removed in bulk
    u32 key_mask_ = 0;
    u32 key_shift_ = 0;
    IndexPool pair_pool_;
    IndexPool manifold_pool_;

    static constexpr u32 slot_shift = 26; // slot = color << 26 | place in the list

    u32* body_colors_ = nullptr; // the colors used by a moving body: bit k is color k + 1
    u32* color_lists_[color_count] = {};
    u32 color_sizes_[color_count] = {};
    u32 batch_count_ = 0;
    u32 batch_capacity_ = 0;
};

// Those that have not moved enough since the last full computation to need a new one. Looks only at the pairs in lanes,
// the address of the others is not read. In a settled scene all pairs pass through here and refresh_contact is never
// reached.
[[nodiscard]] u32 find_still_pairs(const ContactPair* const (&pairs)[8], u32 lanes, const BodyRecord* records);

// The ones in lanes that can overlap by more than depth: an overlap does not grow by more than the two have moved since
// the last full computation. Not for triangle meshes.
[[nodiscard]] u32 find_deep_candidates(const ContactPair* const (&pairs)[8], u32 lanes, const BodyRecord* records,
                                       f32 depth);
[[nodiscard]] bool is_deep_candidate(const ContactPair& pair, const BodyRecord& a, const BodyRecord& b, f32 depth);
// The separation along the axis of the last full computation, all corners included. The true one is not smaller, so a
// pair that is not deep along it is not deep. manifold is the pair's surface, null if it has none. no_separation if no
// axis is known. Where enough is certain the result can be less than the separation, but not less than enough.
[[nodiscard]] f32 known_axis_separation(const ContactPair& pair, const Manifold* manifold, const BodyRecord& a,
                                        const BodyRecord& b, const ShapeTable& shapes, f32 enough);

// A surface in the current pose of its bodies.
struct CurrentSurface {
    Vec3 normal; // from A to B, in world axes
    // Negative is overlap. It can be deeper than every point: the deepest corner can lie beside the face, and then the
    // points are only where the edges cross.
    f32 separation;
    u32 point_count;
    Vec3 anchors_a[4]; // as in ManifoldPoint
    Vec3 anchors_b[4];

    [[nodiscard]] f32 point_separation(u32 i, const BodyRecord& a, const BodyRecord& b) const {
        return dot(normal, to_vec3(b.position - a.position) + rotate(b.rotation, anchors_b[i]) -
                               rotate(a.rotation, anchors_a[i]));
    }
};
// Computes the contact of a pair that is not a triangle mesh, the pair does not change.
[[nodiscard]] CurrentSurface find_current_surface(const ContactPair& pair, const BodyRecord& a, const BodyRecord& b,
                                                  const ShapeTable& shapes);
// The separation along a direction in world axes, from A to B.
[[nodiscard]] f32 separation_along(const ContactPair& pair, const BodyRecord& a, const BodyRecord& b,
                                   const ShapeTable& shapes, const Vec3& direction);
// The same points in the new pose. Does not look for new ones.
[[nodiscard]] CurrentSurface move_surface(const Manifold& manifold, const BodyRecord& a, const BodyRecord& b);

// A unit vector perpendicular to the normal, both in A's axes. It is the first friction direction of the surface, the
// second is cross(normal, this). The same rule as the 8-wide version in solver_prepare.cpp.
[[nodiscard]] Vec3 contact_tangent(const Vec3& normal);

// Brings the pair's contact to this pose of the two bodies. If they moved little, updates only the distances and
// returns true. The contact of a pair that is apart but will go deep in this step with the recorded velocities is made
// now, the distance of its points is the gap between them. manifold is the pair's surface. If the pair was not touching
// until then an empty slot is given, and if it touches all of its fields are written.
bool refresh_contact(ContactPair& pair, Manifold& manifold, const BodyRecord& a, const BodyRecord& b,
                     const ShapeTable& shapes);
// That of a triangle mesh pair. If the chain is too short it does not touch the pair, it only writes the needed count
// to cache.b. With final it settles for the deepest surfaces that fit and is computed again in the next step.
bool refresh_mesh_contact(ContactSet& contacts, ContactPair& pair, const BodyRecord& a, const BodyRecord& b,
                          const ShapeTable& shapes, bool final);

// Would two shapes with no pair set up have a contact point in this pose.
[[nodiscard]] bool are_touching(const Shape& a, const Shape& b, const BodyRecord& body_a, const BodyRecord& body_b);

} // namespace wimble::physics
