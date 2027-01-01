#include "wimble/physics/contacts.h"

#include "wimble/math/mat3.h"
#include "wimble/physics/collide_mesh.h"
#include "wimble/physics/collide_round.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/lanes.h"
#include "wimble/physics/tuning.h"

#include <bit>
#include <cmath>
#include <cstddef>
#include <new>

namespace wimble::physics {

namespace {

// If the solver's memory were allocated for the whole surface limit it would take a third of the budget. In a tight
// pile there are three to five surfaces per body.
constexpr u32 solved_manifolds_per_body = 8;

// When a surface's normal turns more than this the old friction impulse is meaningless in the new plane.
constexpr f32 same_plane_cosine = 0.9f;

// The prediction stops the bodies this far before they touch: in an overlapping pose the closest axis could point the
// wrong way.
constexpr f32 predicted_gap = 0.005f;
constexpr u32 prediction_tries = 4;
// A path that is not longer than the gap by this much pushes the pair in by at most unpredicted_depth.
constexpr f32 unpredicted_distance = contact_margin + tuning::unpredicted_depth;

// Does the solver change this body's velocity.
bool is_pushed(u32 body, const Body* bodies, const u32* solver_index) {
    return solver_index[body] != 0 && bodies[body].type == BodyType::dynamic;
}

// The pose of B relative to A.
struct Pose {
    Quat rotation;
    Vec3 position;
};

Pose relative_pose(const BodyRecord& a, const BodyRecord& b) {
    const Quat to_a = conjugate(a.rotation);
    return {to_a * b.rotation, rotate(to_a, to_vec3(b.position - a.position))};
}

// From the pose of the bodies to that of their shapes.
Pose shape_pose(const Shape& a, const Shape& b, const Pose& pose) {
    const Quat to_a = conjugate(a.rotation);
    return {normalize(to_a * pose.rotation * b.rotation),
            rotate(to_a, pose.position + rotate(pose.rotation, b.offset) - a.offset)};
}

// The result is in the axes of shape A.
HullContact collide_shapes(const Shape& a, const Shape& b, const Pose& pose, SatCache& cache,
                           f32 reach = contact_margin) {
    const Pose shapes = shape_pose(a, b, pose);
    return a.type == ShapeType::hull && b.type == ShapeType::hull
               ? collide_hulls(*a.hull, *b.hull, shapes.rotation, shapes.position, cache, reach)
               : collide_round_shapes(a, b, shapes.rotation, shapes.position);
}

// How far B's fastest point will travel relative to A in this step.
f32 step_distance(const BodyRecord& a, const BodyRecord& b, f32 radius_b) {
    const Vec3 offset = to_vec3(b.position - a.position);
    const Vec3 linear = b.velocity - a.velocity - cross(a.angular_velocity, offset);
    return (length(linear) + length(b.angular_velocity - a.angular_velocity) * radius_b) * step_dt;
}

// After the bodies move with their recorded velocities for seconds. The path relative to a rotating body is not
// straight, so the two are advanced separately.
Pose pose_after(const BodyRecord& a, const BodyRecord& b, f32 seconds) {
    const Quat to_a = conjugate(integrate(a.rotation, a.angular_velocity, seconds));
    const Vec3 offset = to_vec3(b.position - a.position) + (b.velocity - a.velocity) * seconds;
    return {to_a * integrate(b.rotation, b.angular_velocity, seconds), rotate(to_a, offset)};
}

// A fast pair that is moving apart or passing each other cannot overlap if it is still apart at the end of the step
// along the axis that separates it now: no need to try the final pose. The axis is kept fixed in the world, the share
// of the rotation is that of the farthest points.
bool stays_apart(const Shape& shape_a, const Shape& shape_b, const BodyRecord& a, const BodyRecord& b, f32 gap,
                 const SatCache& cache) {
    if (shape_a.type != ShapeType::hull || shape_b.type != ShapeType::hull) {
        return false;
    }
    const Quat turn_a = a.rotation * shape_a.rotation;
    const Quat turn = conjugate(turn_a) * (b.rotation * shape_b.rotation);
    const Vec3 axis = separating_axis(*shape_a.hull, *shape_b.hull, turn, cache);
    if (dot(axis, axis) == 0.0f) {
        return false;
    }
    const f32 along = dot(rotate(turn_a, axis), b.velocity - a.velocity);
    const f32 turning = length(a.angular_velocity) * shape_a.radius + length(b.angular_velocity) * shape_b.radius;
    return gap + (along - turning) * step_dt >= 0.0f;
}

// If a separated pair will be deeper than unpredicted_depth at the end of the step, finds its contact in the pose
// predicted_gap before touching and moves found_at there. Otherwise returns without points. gap is the current
// distance.
HullContact predict_contact(const Shape& shape_a, const Shape& shape_b, const BodyRecord& a, const BodyRecord& b,
                            f32 gap, f32 reach, Pose& found_at, SatCache& cache) {
    SatCache end_cache = cache;
    const HullContact end = collide_shapes(shape_a, shape_b, pose_after(a, b, step_dt), end_cache);
    HullContact contact{};
    if (end.point_count == 0 || end.separation >= -tuning::unpredicted_depth) {
        return contact;
    }
    // Two moments of the step at which the pair is known to be apart and overlapping. The distance between them is
    // assumed to change linearly, if that does not hold the interval narrows.
    f32 before = 0.0f;
    f32 after = 1.0f;
    f32 overlap = end.separation; // at after, negative
    for (u32 i = 0; i < prediction_tries; ++i) {
        const f32 target = gap > 2.0f * predicted_gap ? predicted_gap : 0.5f * gap;
        const f32 part = before + (after - before) * (gap - target) / (gap - overlap);
        found_at = pose_after(a, b, part * step_dt);
        contact = collide_shapes(shape_a, shape_b, found_at, cache, reach);
        if (contact.point_count == 0) {
            before = part;
            gap = contact.separation;
        } else if (contact.separation < -predicted_gap) {
            after = part;
            overlap = contact.separation;
            cache = {}; // the axis when deep may not be the one at the moment of touching
        } else {
            break;
        }
    }
    return contact;
}

// --- The corners a fast pair can land on ---

// Points closer than this on B are the same corner.
constexpr f32 same_corner_distance = 0.02f;
// The points at the end of the step join the surface only if the normal turns less than 60 degrees until then.
constexpr f32 coming_plane_cosine = 0.5f;
constexpr u32 side_corner_id = 1u << 24; // no id made by collide_hulls has this bit

// Where the line from start enters the hull, as a distance along direction; negative if it is already inside. False if
// it misses.
bool enter_hull(const Hull& hull, const Vec3& start, const Vec3& direction, f32& enter) {
    using W = f32x8;
    const Vec3W<W> from{splat<W>(start.x), splat<W>(start.y), splat<W>(start.z)};
    const Vec3W<W> along{splat<W>(direction.x), splat<W>(direction.y), splat<W>(direction.z)};
    const W zero = splat<W>(0.0f);
    const W parallel = splat<W>(1e-4f);
    W entered = splat<W>(-1e9f);
    W left = splat<W>(1e9f);
    u32 outside = 0; // parallel to a face and above it
    for (u32 first = 0; first < hull.face_count; first += 8) {
        const Vec3W<W> normal = load_lanes(hull.normals, first);
        const W cosine = dot(normal, along);
        const W below = load_aligned<W>(hull.offsets + first) - dot(normal, from);
        const auto facing = less(cosine, neg(parallel));
        const auto leaving = less(parallel, cosine);
        const W at = below / select(facing, cosine, select(leaving, cosine, splat<W>(1.0f)));
        entered = max(entered, select(facing, at, entered));
        left = min(left, select(leaving, at, left));
        outside |= bits(less(below, zero)) & ~(bits(facing) | bits(leaving));
    }
    alignas(simd_alignment) f32 entries[8];
    alignas(simd_alignment) f32 exits[8];
    store(entries, entered);
    store(exits, left);
    enter = entries[0];
    f32 leave = exits[0];
    for (u32 lane = 1; lane < 8; ++lane) {
        enter = entries[lane] > enter ? entries[lane] : enter;
        leave = exits[lane] < leave ? exits[lane] : leave;
    }
    return outside == 0 && enter <= leave;
}

// Adds the points that will touch at the end of the step if nothing pushes the pair. Of more than four the ones that
// come closest during the step stay. now and later are the poses of the shapes.
void add_coming_points(const Hull& a, const Hull& b, const Pose& now, const Pose& later, const SatCache& cache,
                       HullContact& contact) {
    SatCache end_cache = cache;
    const HullContact end = collide_hulls(a, b, later.rotation, later.position, end_cache);
    if (end.point_count == 0 || end.separation >= 0.0f || dot(end.normal, contact.normal) < coming_plane_cosine) {
        return;
    }
    const auto closest = [&](const HullContactPoint& point) {
        const f32 last =
            dot(end.normal, later.position + rotate(later.rotation, point.on_b) - point.on_a);
        return last < point.separation ? last : point.separation;
    };
    f32 heights[4];
    for (u32 i = 0; i < contact.point_count; ++i) {
        heights[i] = closest(contact.points[i]);
    }
    for (u32 i = 0; i < end.point_count; ++i) {
        HullContactPoint point = end.points[i];
        if (point.separation >= 0.0f) {
            continue;
        }
        bool known = false;
        u32 highest = 0;
        for (u32 k = 0; k < contact.point_count; ++k) {
            const Vec3 apart = contact.points[k].on_b - point.on_b;
            known = known || dot(apart, apart) < same_corner_distance * same_corner_distance;
            highest = heights[k] > heights[highest] ? k : highest;
        }
        if (known) {
            continue;
        }
        point.separation = dot(contact.normal, now.position + rotate(now.rotation, point.on_b) - point.on_a);
        const f32 height = closest(point);
        u32 place = contact.point_count;
        if (place == 4) {
            if (heights[highest] <= height) {
                continue;
            }
            place = highest;
        } else {
            ++contact.point_count;
        }
        contact.points[place] = point;
        heights[place] = height;
    }
}

// The hit of a neighbor can turn a stone about its contact within the step, and no velocity at the start of the step
// tells it. One of the four points is given to the corner that needs the smallest turn to land, whichever body it
// belongs to. Its distance is measured to the surface below it, not to the plane of the contact.
void add_side_points(const Hull& a, const Hull& b, const Pose& now, HullContact& contact) {
    HullContactPoint corners[2 * Hull::vertex_capacity];
    u32 count = 0;
    const Quat to_b = conjugate(now.rotation);
    const Vec3 normal = contact.normal;
    const Vec3 normal_in_b = rotate(to_b, normal);
    f32 gap = 0.0f;
    for (u32 i = 0; i < b.vertex_count; ++i) {
        const Vec3 on_b = get_lane(b.vertices, i);
        const Vec3 at = now.position + rotate(now.rotation, on_b);
        if (enter_hull(a, at, -normal, gap) && gap < tuning::max_side_gap) {
            corners[count++] = {at - normal * gap, on_b, gap, side_corner_id | i};
        }
    }
    for (u32 i = 0; i < a.vertex_count; ++i) {
        const Vec3 on_a = get_lane(a.vertices, i);
        const Vec3 at = rotate(to_b, on_a - now.position);
        if (enter_hull(b, at, normal_in_b, gap) && gap < tuning::max_side_gap) {
            corners[count++] = {on_a, at + normal_in_b * gap, gap, side_corner_id | (Hull::vertex_capacity + i)};
        }
    }

    // Of the two points closest to each other the higher one makes room.
    if (contact.point_count == 4) {
        u32 removed = 0;
        f32 least = 1e30f;
        for (u32 i = 1; i < 4; ++i) {
            for (u32 k = 0; k < i; ++k) {
                const Vec3 apart = contact.points[i].on_a - contact.points[k].on_a;
                if (dot(apart, apart) < least) {
                    least = dot(apart, apart);
                    removed = contact.points[i].separation > contact.points[k].separation ? i : k;
                }
            }
        }
        contact.points[removed] = contact.points[3];
        contact.point_count = 3;
    }
    while (contact.point_count < 4) {
        f32 smallest = 1e30f;
        u32 chosen = count;
        for (u32 i = 0; i < count; ++i) {
            f32 arm_square = 1e30f;
            for (u32 k = 0; k < contact.point_count; ++k) {
                const Vec3 apart = corners[i].on_a - contact.points[k].on_a;
                const f32 along = dot(apart, normal);
                const f32 square = dot(apart, apart) - along * along;
                arm_square = square < arm_square ? square : arm_square;
            }
            if (arm_square < tuning::min_side_arm * tuning::min_side_arm) {
                continue;
            }
            const f32 turn = (corners[i].separation + tuning::unpredicted_depth) / std::sqrt(arm_square);
            if (turn < smallest) {
                smallest = turn;
                chosen = i;
            }
        }
        if (chosen == count) {
            return;
        }
        contact.points[contact.point_count++] = corners[chosen];
    }
}

// Not inlined: a world without spread_fast_contacts must not carry this in its hot loop.
WIMBLE_NOINLINE void spread_points(const Shape& shape_a, const Shape& shape_b, const Pose& pose, const Pose& end,
                                   const SatCache& cache, HullContact& contact) {
    const Pose now = shape_pose(shape_a, shape_b, pose);
    add_coming_points(*shape_a.hull, *shape_b.hull, now, shape_pose(shape_a, shape_b, end), cache, contact);
    add_side_points(*shape_a.hull, *shape_b.hull, now, contact);
}

// The order in the pair: A is the triangle mesh, or else the one with the larger radius.
bool belongs_second(const Shape& shape, const Shape& other) {
    return is_made_of_triangles(other) || (!is_made_of_triangles(shape) && shape.radius < other.radius);
}

// A is a triangle mesh or a terrain. The result is in its axes.
u32 collide_surfaces(const Shape& a, const Shape& b, const Pose& pose, HullContact (&surfaces)[max_mesh_surfaces],
                     f32& separation) {
    const Pose shape = shape_pose(a, b, pose);
    return a.type == ShapeType::terrain
               ? collide_terrain(*a.terrain, b, shape.rotation, shape.position, surfaces, separation)
               : collide_mesh(*a.mesh, b, shape.rotation, shape.position, surfaces, separation);
}

// ahead: the distance they can approach in this step beyond the contact margin.
bool has_kept_still(const ContactPair& pair, const Pose& pose, f32 ahead = 0.0f) {
    // A rotation by theta moves a point at distance r by at most 2 sin(theta / 2) r.
    const Quat change = conjugate(pair.rotation) * pose.rotation;
    const f32 motion = length(pose.position - pair.position) +
                       2.0f * length(Vec3{change.x, change.y, change.z}) * pair.radius_b;
    return motion + ahead <= pair.allowed_motion;
}

void update_separations(Manifold& manifold, const Mat3& turn, const Vec3& position) {
    for (u32 i = 0; i < manifold.point_count; ++i) {
        ManifoldPoint& point = manifold.points[i];
        point.separation = dot(manifold.normal, turn * point.anchor_b + position - point.anchor_a);
    }
}

// The bodies are apart right now: a point below the plane is beside the other body and moving away, it must not push.
void drop_sunk_points(Manifold& manifold) {
    u32 kept = 0;
    for (u32 i = 0; i < manifold.point_count; ++i) {
        if (manifold.points[i].separation >= 0.0f) {
            manifold.points[kept++] = manifold.points[i];
        }
    }
    manifold.point_count = static_cast<u8>(kept);
}

// What is kept from the surface before it was computed again.
struct OldSurface {
    Vec3 normal{};
    u32 point_count = 0;
    u32 ids[4] = {};
    f32 normal_impulses[4] = {};
    f32 friction_impulse[2] = {};
    f32 twist_impulse = 0.0f;
};

OldSurface remember(const Manifold& manifold) {
    OldSurface old;
    old.point_count = manifold.point_count;
    for (u32 i = 0; i < old.point_count; ++i) {
        old.ids[i] = manifold.points[i].id;
        old.normal_impulses[i] = manifold.points[i].normal_impulse;
    }
    old.normal = manifold.normal;
    old.friction_impulse[0] = manifold.friction_impulse[0];
    old.friction_impulse[1] = manifold.friction_impulse[1];
    old.twist_impulse = manifold.twist_impulse;
    return old;
}

// Before the points, the remaining fields of the new slot.
void start_surface(Manifold& manifold, const ContactPair& pair) {
    manifold.body_a = pair.body_a;
    manifold.body_b = pair.body_b;
    manifold.point_count = 0;
    manifold.set_next(no_index);
    manifold.slot = no_index;
}

void write_surface(Manifold& manifold, const OldSurface& old, const Shape& shape_a, const Shape& shape_b,
                   const HullContact& contact) {
    manifold.point_count = static_cast<u8>(contact.point_count);
    if (contact.point_count == 0) {
        return;
    }
    const Vec3 normal = rotate(shape_a.rotation, contact.normal);
    if (old.point_count == 0 || dot(old.normal, normal) < same_plane_cosine) {
        manifold.friction_impulse[0] = 0.0f;
        manifold.friction_impulse[1] = 0.0f;
        manifold.twist_impulse = 0.0f;
    } else {
        // Even when the normal turns a little the tangents can jump by a quarter or half turn. The impulse must stay in
        // its old direction.
        const Vec3 old_tangent = contact_tangent(old.normal);
        const Vec3 kept =
            old_tangent * old.friction_impulse[0] + cross(old.normal, old_tangent) * old.friction_impulse[1];
        const Vec3 tangent = contact_tangent(normal);
        manifold.friction_impulse[0] = dot(kept, tangent);
        manifold.friction_impulse[1] = dot(kept, cross(normal, tangent));
        manifold.twist_impulse = old.twist_impulse;
    }
    manifold.normal = normal;
    for (u32 i = 0; i < 4; ++i) {
        manifold.materials_a[i] = material_of(shape_a, contact.triangles[i < contact.point_count ? i : 0]);
    }
    manifold.material_b = shape_b.material;
    for (u32 i = 0; i < contact.point_count; ++i) {
        const HullContactPoint& from = contact.points[i];
        ManifoldPoint& to = manifold.points[i];
        to.anchor_a = shape_a.offset + rotate(shape_a.rotation, from.on_a);
        to.anchor_b = shape_b.offset + rotate(shape_b.rotation, from.on_b);
        to.separation = from.separation;
        to.id = from.id;
        to.normal_impulse = 0.0f;
        for (u32 j = 0; j < old.point_count; ++j) {
            if (old.ids[j] == from.id) {
                to.normal_impulse = old.normal_impulses[j];
            }
        }
    }
}

} // namespace

void ContactSet::init(Arena& arena, u32 max_pairs, u32 max_manifolds, u32 max_bodies, u32 max_awake) {
    WIMBLE_CHECK(max_pairs != 0 && max_pairs <= (1u << 28), "pair limit %u is out of range", max_pairs);
    WIMBLE_CHECK(max_manifolds < (1u << 24), "manifold limit %u is out of range", max_manifolds);
    WIMBLE_CHECK(max_awake != 0 && max_awake <= (1u << 20), "awake body limit %u is out of range", max_awake);
    pairs_ = require_array<ContactPair>(arena, max_pairs);
    links_ = require_array<Links>(arena, max_pairs);
    manifolds_ = require_array<Manifold>(arena, max_manifolds);
    pair_pool_.init(arena, max_pairs);
    manifold_pool_.init(arena, max_manifolds);

    live_ = require_array<u32>(arena, max_pairs);
    live_places_ = require_array<u32>(arena, max_pairs);
    live_count_ = 0;
    doomed_.init(arena, max_pairs);

    body_links_ = require_array<std::atomic<u32>>(arena, max_bodies);
    for (u32 i = 0; i < max_bodies; ++i) {
        new (&body_links_[i]) std::atomic<u32>(no_index);
    }

    const u32 slots = std::bit_ceil(max_pairs * 2);
    keys_ = require_array<std::atomic<u64>>(arena, slots);
    for (u32 i = 0; i < slots; ++i) {
        new (&keys_[i]) std::atomic<u64>(empty_key);
    }
    key_mask_ = slots - 1;
    key_shift_ = 64 - static_cast<u32>(std::countr_zero(slots));

    body_colors_ = require_array<u32>(arena, max_bodies);
    for (u32 i = 0; i < max_bodies; ++i) {
        body_colors_[i] = 0;
    }
    const u32 solved = max_awake * solved_manifolds_per_body;
    batch_capacity_ = ((solved < max_manifolds ? solved : max_manifolds) + 7) / 8 + color_count;
    for (u32 color = 0; color < color_count; ++color) {
        // Every surface in a color has at least one moving body, and that body appears once in this color.
        color_lists_[color] = require_array<u32>(arena, color == overflow_color ? batch_capacity_ * 8 : max_awake);
        color_sizes_[color] = 0;
    }
    batch_count_ = 0;
}

u32 ContactSet::find_slot(u64 key) const {
    for (u32 slot = home_slot(key);; slot = (slot + 1) & key_mask_) {
        const u64 seen = keys_[slot].load(std::memory_order_relaxed);
        if (seen == key || seen == empty_key) {
            return slot;
        }
    }
}

bool ContactSet::has(u64 key) const {
    return keys_[find_slot(key)].load(std::memory_order_relaxed) == key;
}

// One of those wanting the same slot gets it, the other moves on. Nothing is removed at that time, so the search chain
// does not break.
void ContactSet::insert_key(u64 key) {
    for (u32 slot = home_slot(key);; slot = (slot + 1) & key_mask_) {
        u64 seen = keys_[slot].load(std::memory_order_relaxed);
        WIMBLE_ASSERT(seen != key, "pair is already in the set");
        if (seen == empty_key && keys_[slot].compare_exchange_strong(seen, key, std::memory_order_relaxed)) {
            return;
        }
    }
}

// Those linking to the same body at the same time: only the one that replaced the head writes the old head's previous.
void ContactSet::link(u32 index, u32 side, u32 body) {
    const u32 self = index * 2 + side;
    links_[index].previous[side] = no_index;
    const u32 next = body_links_[body].exchange(self, std::memory_order_acq_rel);
    links_[index].next[side] = next;
    if (next != no_index) {
        links_[next / 2].previous[next % 2] = self;
    }
}

void ContactSet::unlink(u32 index, u32 side, u32 body) {
    const u32 next = links_[index].next[side];
    const u32 previous = links_[index].previous[side];
    if (next != no_index) {
        links_[next / 2].previous[next % 2] = previous;
    }
    if (previous != no_index) {
        links_[previous / 2].next[previous % 2] = next;
    } else {
        body_links_[body].store(next, std::memory_order_relaxed);
    }
}

u32 ContactSet::add(u64 key, const ShapeTable& shapes) {
    return available() == 0 ? no_index : fill(reserve(1), 0, key, shapes);
}

ContactSet::NewPairs ContactSet::reserve(u32 count) {
    return {pair_pool_.take_batch(count), reserve_live(count)};
}

u32 ContactSet::fill(const NewPairs& reserved, u32 i, u64 key, const ShapeTable& shapes) {
    u32 a = static_cast<u32>(key >> 32);
    u32 b = static_cast<u32>(key);
    if (belongs_second(shapes[a], shapes[b])) {
        const u32 kept = a;
        a = b;
        b = kept;
    }
    const f32 inner_a = inner_radius(shapes[a]);
    const f32 inner_b = inner_radius(shapes[b]);
    const f32 quarter = 0.25f * (inner_a < inner_b ? inner_a : inner_b);

    const u32 index = reserved.pairs[i];
    ContactPair& pair = pairs_[index];
    pair = {};
    pair.shape_a = a;
    pair.shape_b = b;
    pair.body_a = shapes.body_of(a);
    pair.body_b = shapes.body_of(b);
    pair.allowed_motion = -1.0f; // always computed in the first step
    pair.reuse_motion = quarter < 0.02f ? quarter : 0.02f;
    pair.radius_b = shapes[b].radius;
    pair.manifold = no_index;
    if (is_made_of_triangles(shapes[a])) {
        pair.cache = {SatAxis::mesh, 0, 0};
    }

    set_live(reserved.first_live + i, index);
    insert_key(key);
    link(index, 0, pair.body_a);
    link(index, 1, pair.body_b);
    return index;
}

void ContactSet::release_manifold(u32 manifold) {
    if (manifolds_[manifold].slot != no_index) {
        stop_solving(manifold);
    }
    manifolds_[manifold].body_a = no_index;
    manifold_pool_.give_back(manifold);
}

void ContactSet::grow(u32 index) {
    ContactPair& pair = pairs_[index];
    WIMBLE_ASSERT(pair.has_mesh());
    u32 last = no_index;
    for_each_manifold(pair, [&last](u32 manifold) { last = manifold; });
    while (pair.cache.a < pair.cache.b && manifold_pool_.available() != 0) {
        const u32 added = manifold_pool_.take();
        start_surface(manifolds_[added], pair);
        if (last == no_index) {
            pair.manifold = added;
        } else {
            manifolds_[last].set_next(added);
        }
        last = added;
        ++pair.cache.a;
    }
}

void ContactSet::cut_chain(ContactPair& pair) {
    if (pair.cache.a == pair.cache.b) {
        return;
    }
    WIMBLE_ASSERT(pair.cache.b < pair.cache.a);
    if (pair.cache.b == 0) {
        pair.manifold = no_index;
    } else {
        u32 last = pair.manifold;
        for (u32 i = 1; i < pair.cache.b; ++i) {
            last = manifolds_[last].next();
        }
        manifolds_[last].set_next(no_index);
    }
    pair.cache.a = pair.cache.b;
}

void ContactSet::remove(u32 index) {
    ContactPair& pair = pairs_[index];
    WIMBLE_ASSERT(pair.shape_a != no_index);
    unlink(index, 0, pair.body_a);
    unlink(index, 1, pair.body_b);
    for (u32 manifold = pair.manifold; manifold != no_index;) {
        const u32 next = manifolds_[manifold].next();
        release_manifold(manifold);
        manifold = next;
    }
    pair_pool_.give_back(index);
    if (is_live(index)) {
        put_to_sleep(index);
    }

    const auto key_at = [this](u32 slot) { return keys_[slot].load(std::memory_order_relaxed); };
    u32 hole = find_slot(pair_key(pair.shape_a, pair.shape_b));
    WIMBLE_ASSERT(key_at(hole) != empty_key);
    // No removed mark is left: the ones after it are shifted into the hole unless that would put them before their
    // home.
    for (u32 slot = (hole + 1) & key_mask_; key_at(slot) != empty_key; slot = (slot + 1) & key_mask_) {
        const u32 distance_from_home = (slot - home_slot(key_at(slot))) & key_mask_;
        if (distance_from_home >= ((slot - hole) & key_mask_)) {
            keys_[hole].store(key_at(slot), std::memory_order_relaxed);
            hole = slot;
        }
    }
    keys_[hole].store(empty_key, std::memory_order_relaxed);
    pair.shape_a = no_index;
}

// The last one in the list comes to the freed place.
void ContactSet::put_to_sleep(u32 index) {
    const u32 place = live_places_[index];
    const u32 last = live_[--live_count_];
    set_live(place, last);
    live_places_[index] = no_index;
}

void ContactSet::remove_all_of(u32 body) {
    // The order of the links depends on timing, while the order of removal sets the numbers given out later.
    for_each_of(body, [this](u32 index) { doomed_.set(index); });
    remove_doomed();
}

void ContactSet::remove_between(u32 body, u32 other) {
    for_each_of(body, [this, other](u32 index) {
        if (pairs_[index].body_a == other || pairs_[index].body_b == other) {
            doomed_.set(index);
        }
    });
    remove_doomed();
}

void ContactSet::remove_doomed() {
    const u32 pair_end = end();
    doomed_.for_each(pair_end, [this](u32 index) { remove(index); });
    doomed_.clear(pair_end);
}

ColorRequest ContactSet::color_request(u32 manifold, const Body* bodies, const u32* solver_index) const {
    const Manifold& source = manifolds_[manifold];
    return {manifold,
            source.body_a,
            source.body_b,
            ColorChange::none,
            is_pushed(source.body_a, bodies, solver_index),
            is_pushed(source.body_b, bodies, solver_index)};
}

bool ContactSet::start_solving(const ColorRequest& request) {
    WIMBLE_ASSERT(manifolds_[request.manifold].slot == no_index && (request.a_is_dynamic || request.b_is_dynamic));
    // The mask of a body that does not move is always 0.
    const u32 free_colors = ~(body_colors_[request.body_a] | body_colors_[request.body_b]);
    // Those with a static body fill from the top: the last one solved is the contact of the body that cannot be pushed.
    u32 color = overflow_color;
    if (free_colors != 0) {
        color = request.both_dynamic() ? static_cast<u32>(std::countr_zero(free_colors)) + 1
                                       : 32 - static_cast<u32>(std::countl_zero(free_colors));
    }

    const u32 place = color_sizes_[color];
    if (place % 8 == 0) {
        if (batch_count_ == batch_capacity_) {
            return false;
        }
        ++batch_count_;
    }
    color_lists_[color][place] = request.manifold;
    ++color_sizes_[color];
    // The surface is only written: reading would mean waiting for it from another core's cache at every new contact.
    manifolds_[request.manifold].slot = (color << slot_shift) | place;
    if (color != overflow_color) {
        const u32 bit = 1u << (color - 1);
        body_colors_[request.body_a] |= request.a_is_dynamic ? bit : 0u;
        body_colors_[request.body_b] |= request.b_is_dynamic ? bit : 0u;
    }
    return true;
}

bool ContactSet::leave_overflow(const ColorRequest& request) {
    WIMBLE_ASSERT(manifolds_[request.manifold].slot >> slot_shift == overflow_color);
    // A surface taken out while there is room is sure to go back in.
    if ((body_colors_[request.body_a] | body_colors_[request.body_b]) == ~u32{0} || batch_count_ == batch_capacity_) {
        return false;
    }
    stop_solving(request.manifold);
    return start_solving(request);
}

void ContactSet::stop_solving(u32 manifold) {
    Manifold& target = manifolds_[manifold];
    WIMBLE_ASSERT(target.slot != no_index);
    const u32 color = target.slot >> slot_shift;
    const u32 place = target.slot & ((1u << slot_shift) - 1);

    // The last one in the list comes to the freed place, the other groups do not change.
    const u32 last = --color_sizes_[color];
    const u32 moved = color_lists_[color][last];
    color_lists_[color][place] = moved;
    manifolds_[moved].slot = target.slot;
    target.slot = no_index;
    if (last % 8 == 0) {
        --batch_count_;
    }
    if (color != overflow_color) {
        const u32 bit = 1u << (color - 1);
        body_colors_[target.body_a] &= ~bit;
        body_colors_[target.body_b] &= ~bit;
    }
}

void ContactSet::drop_sleeping(u32 color, const Body* bodies, const u32* solver_index) {
    u32* const list = color_lists_[color];
    const u32 count = color_sizes_[color];
    u32 kept = 0;
    for (u32 place = 0; place < count; ++place) {
        Manifold& manifold = manifolds_[list[place]];
        if (!is_pushed(manifold.body_a, bodies, solver_index) && !is_pushed(manifold.body_b, bodies, solver_index)) {
            manifold.slot = no_index;
            continue;
        }
        if (kept != place) {
            list[kept] = list[place];
            manifold.slot = (color << slot_shift) | kept;
        }
        ++kept;
    }
    color_sizes_[color] = kept;
}

void ContactSet::finish_drop() {
    batch_count_ = 0;
    for (u32 index = 0; index < color_count; ++index) {
        batch_count_ += color(index).batch_count();
    }
}

Vec3 contact_tangent(const Vec3& normal) {
    return 0.7f < std::abs(normal.x) ? normalize(Vec3{-normal.z, 0.0f, normal.x})
                                     : normalize(Vec3{0.0f, normal.z, -normal.y});
}

u32 find_still_pairs(const ContactPair* const (&pairs)[8], u32 lanes, const BodyRecord* records,
                     bool spread) {
    static_assert(offsetof(ContactPair, position) == 4 * sizeof(f32));
    static_assert(offsetof(ContactPair, rotation) == 7 * sizeof(f32));
    static_assert(offsetof(ContactPair, allowed_motion) == 11 * sizeof(f32));
    static_assert(offsetof(ContactPair, radius_b) == 13 * sizeof(f32));
    static_assert(offsetof(BodyRecord, rotation) == 6 * sizeof(f32));
    static_assert(offsetof(BodyRecord, velocity) == 10 * sizeof(f32));
    static_assert(offsetof(BodyRecord, angular_velocity) == 13 * sizeof(f32));
    static constexpr ContactPair no_pair{};

    const ContactPair* sources[8];
    const BodyRecord* a[8];
    const BodyRecord* b[8];
    alignas(simd_alignment) f32 offsets[3][8];
    alignas(simd_alignment) f32 apart[8]; // 1 for a pair whose movement in this step counts too
    bool any_apart = false;
    for (u32 lane = 0; lane < 8; ++lane) {
        const bool used = ((lanes >> lane) & 1) != 0;
        const ContactPair& pair = used ? *pairs[lane] : no_pair;
        const bool looks_ahead = used && (spread || pair.point_count == 0) && !pair.has_mesh();
        apart[lane] = looks_ahead ? 1.0f : 0.0f;
        any_apart = any_apart || looks_ahead;
        sources[lane] = &pair;
        a[lane] = &records[pair.body_a];
        b[lane] = &records[pair.body_b];
        const Vec3 offset = to_vec3(b[lane]->position - a[lane]->position);
        offsets[0][lane] = offset.x;
        offsets[1][lane] = offset.y;
        offsets[2][lane] = offset.z;
    }

    using W = f32x8;
    W low[8];
    load_rows(low, [&](u32 lane) { return as_floats(*sources[lane]); });
    W high[8];
    load_rows(high, [&](u32 lane) { return as_floats(*sources[lane]) + 8; });
    W pose_a[8];
    load_rows(pose_a, [&](u32 lane) { return as_floats(*a[lane]) + 4; });
    W pose_b[8];
    load_rows(pose_b, [&](u32 lane) { return as_floats(*b[lane]) + 4; });

    // conjugate(p) * q
    const auto relative = [](const QuatW<W>& p, const QuatW<W>& q) -> QuatW<W> {
        return {fma(p.z, q.y, fnma(p.y, q.z, fnma(p.x, q.w, p.w * q.x))),
                fnma(p.z, q.x, fnma(p.y, q.w, fma(p.x, q.z, p.w * q.y))),
                fnma(p.z, q.w, fma(p.y, q.x, fnma(p.x, q.y, p.w * q.z))),
                fma(p.z, q.z, fma(p.y, q.y, fma(p.x, q.x, p.w * q.w)))};
    };
    const QuatW<W> turn_a{pose_a[2], pose_a[3], pose_a[4], pose_a[5]};
    const QuatW<W> rotation = relative(turn_a, {pose_b[2], pose_b[3], pose_b[4], pose_b[5]});

    // rotate(conjugate(turn_a), offset)
    const Vec3W<W> axis{turn_a.x, turn_a.y, turn_a.z};
    const Vec3W<W> offset{load_aligned<W>(offsets[0]), load_aligned<W>(offsets[1]), load_aligned<W>(offsets[2])};
    const Vec3W<W> half = cross(axis, offset);
    const Vec3W<W> twice = half + half;
    const Vec3W<W> position = subtract_scaled(offset, twice, turn_a.w) + cross(axis, twice);

    // The measure in refresh_contact.
    const QuatW<W> change = relative({low[7], high[0], high[1], high[2]}, rotation);
    const Vec3W<W> turned{change.x, change.y, change.z};
    const Vec3W<W> moved = position - Vec3W<W>{low[4], low[5], low[6]};
    const W spin = sqrt(dot(turned, turned));
    W motion = fma(spin + spin, high[5], sqrt(dot(moved, moved)));
    if (any_apart) {
        // The 8-wide version of step_distance.
        W speeds_a[8];
        load_rows(speeds_a, [&](u32 lane) { return as_floats(*a[lane]) + 8; });
        W speeds_b[8];
        load_rows(speeds_b, [&](u32 lane) { return as_floats(*b[lane]) + 8; });
        const Vec3W<W> spin_a{speeds_a[5], speeds_a[6], speeds_a[7]};
        const Vec3W<W> spin_b{speeds_b[5], speeds_b[6], speeds_b[7]};
        const Vec3W<W> linear = Vec3W<W>{speeds_b[2], speeds_b[3], speeds_b[4]} -
                                Vec3W<W>{speeds_a[2], speeds_a[3], speeds_a[4]} - cross(spin_a, offset);
        const Vec3W<W> angular = spin_b - spin_a;
        const W speed = fma(sqrt(dot(angular, angular)), high[5], sqrt(dot(linear, linear)));
        const W ahead = max(speed * splat<W>(step_dt) - splat<W>(unpredicted_distance), splat<W>(0.0f));
        motion = fma(ahead, load_aligned<W>(apart), motion);
    }
    return bits(less_equal(motion, high[3])) & lanes;
}

bool refresh_contact(ContactPair& pair, Manifold& manifold, const BodyRecord& a, const BodyRecord& b,
                     const ShapeTable& shapes, bool spread) {
    const Pose pose = relative_pose(a, b);
    const f32 distance = step_distance(a, b, pair.radius_b);
    const bool is_quick = distance > unpredicted_distance;
    const bool is_new = pair.point_count == 0;
    if (has_kept_still(pair, pose, (is_new || spread) && is_quick ? distance - unpredicted_distance : 0.0f)) {
        if (!is_new) {
            update_separations(manifold, mat3_from_quat(pose.rotation), pose.position);
        }
        return true;
    }

    const Shape& shape_a = shapes[pair.shape_a];
    const Shape& shape_b = shapes[pair.shape_b];
    f32 reach = is_quick ? distance : contact_margin;
    reach = reach < tuning::max_point_reach ? reach : tuning::max_point_reach;
    HullContact contact = collide_shapes(shape_a, shape_b, pose, pair.cache, reach);
    const f32 separation = contact.separation;
    // Contacts are searched once per step. If a pair that approaches by more than the margin in the step were searched
    // only at its current place, it would be centimeters deep by the next step; the substeps do not see this.
    Pose found_at = pose;
    bool predicted = false;
    if (contact.point_count == 0 && is_quick && separation < distance - tuning::unpredicted_depth &&
        !stays_apart(shape_a, shape_b, a, b, separation, pair.cache)) {
        contact = predict_contact(shape_a, shape_b, a, b, separation, reach, found_at, pair.cache);
        predicted = contact.point_count != 0;
    }

    if (spread && is_quick && !predicted && contact.point_count != 0 && shape_a.type == ShapeType::hull &&
        shape_b.type == ShapeType::hull) {
        spread_points(shape_a, shape_b, pose, pose_after(a, b, step_dt), pair.cache, contact);
    }

    const OldSurface old = is_new ? OldSurface{} : remember(manifold);
    if (is_new && contact.point_count != 0) {
        start_surface(manifold, pair);
    }
    write_surface(manifold, old, shape_a, shape_b, contact);
    if (predicted) {
        update_separations(manifold, mat3_from_quat(pose.rotation), pose.position);
        drop_sunk_points(manifold);
    }
    pair.point_count = manifold.point_count;
    if (pair.point_count == 0) {
        // A pair without points can make a contact only when the gap between them closes.
        pair.position = pose.position;
        pair.rotation = pose.rotation;
        pair.allowed_motion = separation - contact_margin;
        return false;
    }
    pair.position = found_at.position;
    pair.rotation = found_at.rotation;
    // In a face contact the corners within 20 mm are already points of the surface. An edge contact does not know the
    // other corners nearby.
    const bool on_edges = pair.point_count == 1 && (manifold.points[0].id & edge_point_id) != 0;
    pair.allowed_motion = on_edges ? tuning::edge_reuse * pair.reuse_motion : pair.reuse_motion;
    return false;
}

bool refresh_mesh_contact(ContactSet& contacts, ContactPair& pair, const BodyRecord& a, const BodyRecord& b,
                          const ShapeTable& shapes, bool final) {
    const Pose pose = relative_pose(a, b);
    if (has_kept_still(pair, pose)) {
        if (pair.point_count != 0) {
            const Mat3 turn = mat3_from_quat(pose.rotation);
            contacts.for_each_manifold(
                pair, [&](u32 index) { update_separations(contacts.manifold(index), turn, pose.position); });
        }
        return true;
    }

    const Shape& shape_a = shapes[pair.shape_a];
    const Shape& shape_b = shapes[pair.shape_b];
    HullContact surfaces[max_mesh_surfaces];
    f32 separation = 0.0f;
    const u32 found = collide_surfaces(shape_a, shape_b, pose, surfaces, separation);
    const u32 held = pair.cache.a;
    if (found > held && !final) {
        pair.cache.b = static_cast<u8>(found);
        return false;
    }
    const u32 kept = found < held ? found : held;
    pair.position = pose.position;
    pair.rotation = pose.rotation;
    pair.allowed_motion = found == 0 ? separation - contact_margin : (found > held ? -1.0f : pair.reuse_motion);
    pair.cache.b = static_cast<u8>(kept);

    OldSurface old[max_mesh_surfaces];
    u32 old_count = 0;
    contacts.for_each_manifold(pair, [&](u32 index) {
        if (contacts.manifold(index).point_count != 0) {
            old[old_count++] = remember(contacts.manifold(index));
        }
    });
    // The order of the surfaces depends on depth and can change with every computation: impulses come from the one with
    // the closest normal.
    bool taken[max_mesh_surfaces] = {};
    u32 number = 0;
    u32 points = 0;
    contacts.for_each_manifold(pair, [&](u32 index) {
        Manifold& manifold = contacts.manifold(index);
        if (number >= kept) {
            manifold.point_count = 0;
            return;
        }
        const HullContact& contact = surfaces[number++];
        const Vec3 normal = rotate(shape_a.rotation, contact.normal);
        u32 match = max_mesh_surfaces;
        f32 closest = same_plane_cosine;
        for (u32 i = 0; i < old_count; ++i) {
            const f32 cosine = dot(old[i].normal, normal);
            if (!taken[i] && cosine >= closest) {
                closest = cosine;
                match = i;
            }
        }
        if (match != max_mesh_surfaces) {
            taken[match] = true;
        }
        write_surface(manifold, match != max_mesh_surfaces ? old[match] : OldSurface{}, shape_a, shape_b, contact);
        points += manifold.point_count;
    });
    pair.point_count = static_cast<u8>(points);
    return false;
}

bool are_touching(const Shape& a, const Shape& b, const BodyRecord& body_a, const BodyRecord& body_b) {
    if (belongs_second(a, b)) {
        return are_touching(b, a, body_b, body_a);
    }
    const Pose pose = relative_pose(body_a, body_b);
    if (is_made_of_triangles(a)) {
        HullContact surfaces[max_mesh_surfaces];
        f32 separation = 0.0f;
        return collide_surfaces(a, b, pose, surfaces, separation) != 0;
    }
    SatCache cache;
    return collide_shapes(a, b, pose, cache).point_count != 0;
}

} // namespace wimble::physics
