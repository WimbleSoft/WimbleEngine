#include "wimble/physics/contacts.h"

#include "wimble/math/mat3.h"
#include "wimble/physics/hull.h"

#include <bit>

namespace wimble::physics {

void ContactSet::init(Arena& arena, u32 max_pairs, u32 max_manifolds, u32 max_bodies) {
    WIMBLE_CHECK(max_pairs != 0 && max_pairs <= (1u << 28), "pair limit %u is out of range", max_pairs);
    pairs_ = require_array<ContactPair>(arena, max_pairs);
    links_ = require_array<Links>(arena, max_pairs);
    manifolds_ = require_array<Manifold>(arena, max_manifolds);
    pair_pool_.init(arena, max_pairs);
    manifold_pool_.init(arena, max_manifolds);

    body_links_ = require_array<u32>(arena, max_bodies);
    for (u32 i = 0; i < max_bodies; ++i) {
        body_links_[i] = no_index;
    }

    const u32 slots = std::bit_ceil(max_pairs * 2);
    keys_ = require_array<u64>(arena, slots);
    values_ = require_array<u32>(arena, slots);
    for (u32 i = 0; i < slots; ++i) {
        keys_[i] = empty_key;
    }
    key_mask_ = slots - 1;
    key_shift_ = 64 - static_cast<u32>(std::countr_zero(slots));
}

u32 ContactSet::find_slot(u64 key) const {
    u32 slot = home_slot(key);
    while (keys_[slot] != key && keys_[slot] != empty_key) {
        slot = (slot + 1) & key_mask_;
    }
    return slot;
}

bool ContactSet::has(u64 key) const {
    return keys_[find_slot(key)] == key;
}

void ContactSet::link(u32 index, u32 side, u32 body) {
    const u32 self = index * 2 + side;
    const u32 next = body_links_[body];
    links_[index].next[side] = next;
    links_[index].previous[side] = no_index;
    if (next != no_index) {
        links_[next / 2].previous[next % 2] = self;
    }
    body_links_[body] = self;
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
        body_links_[body] = next;
    }
}

u32 ContactSet::add(u64 key, const Shape* shapes) {
    if (available() == 0) {
        return no_index;
    }
    const u32 slot = find_slot(key);
    WIMBLE_ASSERT(keys_[slot] == empty_key, "pair is already in the set");

    u32 a = static_cast<u32>(key >> 32);
    u32 b = static_cast<u32>(key);
    if (shapes[a].radius < shapes[b].radius) {
        const u32 kept = a;
        a = b;
        b = kept;
    }
    const f32 inner_a = shapes[a].hull->inner_radius;
    const f32 inner_b = shapes[b].hull->inner_radius;
    const f32 quarter = 0.25f * (inner_a < inner_b ? inner_a : inner_b);

    const u32 index = pair_pool_.take();
    ContactPair& pair = pairs_[index];
    pair = {};
    pair.shape_a = a;
    pair.shape_b = b;
    pair.body_a = shapes[a].body;
    pair.body_b = shapes[b].body;
    pair.allowed_motion = -1.0f; // ilk adımda mutlaka hesaplanır
    pair.reuse_motion = quarter < 0.02f ? quarter : 0.02f;
    pair.radius_b = shapes[b].radius;
    pair.manifold = manifold_pool_.take();

    keys_[slot] = key;
    values_[slot] = index;
    link(index, 0, pair.body_a);
    link(index, 1, pair.body_b);
    return index;
}

void ContactSet::remove(u32 index) {
    ContactPair& pair = pairs_[index];
    WIMBLE_ASSERT(pair.shape_a != no_index);
    unlink(index, 0, pair.body_a);
    unlink(index, 1, pair.body_b);
    manifold_pool_.give_back(pair.manifold);
    pair_pool_.give_back(index);

    u32 hole = find_slot(pair_key(pair.shape_a, pair.shape_b));
    WIMBLE_ASSERT(values_[hole] == index);
    // Silindi işareti bırakılmaz: ardından gelenler, evlerinden öteye düşmeyecekse deliğe kaydırılır.
    for (u32 slot = (hole + 1) & key_mask_; keys_[slot] != empty_key; slot = (slot + 1) & key_mask_) {
        const u32 distance_from_home = (slot - home_slot(keys_[slot])) & key_mask_;
        if (distance_from_home >= ((slot - hole) & key_mask_)) {
            keys_[hole] = keys_[slot];
            values_[hole] = values_[slot];
            hole = slot;
        }
    }
    keys_[hole] = empty_key;
    pair.shape_a = no_index;
}

void ContactSet::remove_all_of(u32 body) {
    while (body_links_[body] != no_index) {
        remove(body_links_[body] / 2);
    }
}

bool refresh_contact(ContactPair& pair, Manifold& manifold, const BodyRecord& a, const BodyRecord& b,
                     const Shape* shapes) {
    const Quat to_a = conjugate(a.rotation);
    const Quat rotation = to_a * b.rotation;
    const Vec3 position = rotate(to_a, to_vec3(b.position - a.position));

    // theta kadar dönüş, r uzaklıktaki noktayı en çok 2 sin(theta / 2) r oynatır.
    const Quat change = conjugate(pair.rotation) * rotation;
    const f32 motion = length(position - pair.position) +
                       2.0f * length(Vec3{change.x, change.y, change.z}) * pair.radius_b;
    if (motion <= pair.allowed_motion) {
        if (pair.point_count != 0) {
            const Mat3 turn = mat3_from_quat(rotation);
            for (u32 i = 0; i < pair.point_count; ++i) {
                ManifoldPoint& point = manifold.points[i];
                point.separation = dot(manifold.normal, turn * point.anchor_b + position - point.anchor_a);
            }
        }
        return true;
    }

    const Shape& shape_a = shapes[pair.shape_a];
    const Shape& shape_b = shapes[pair.shape_b];
    const Quat to_shape_a = conjugate(shape_a.rotation);
    const HullContact contact =
        collide_hulls(*shape_a.hull, *shape_b.hull, normalize(to_shape_a * rotation * shape_b.rotation),
                      rotate(to_shape_a, position + rotate(rotation, shape_b.offset) - shape_a.offset), pair.cache);
    pair.position = position;
    pair.rotation = rotation;
    // Noktasız çift ancak aradaki boşluk kapanınca temas kurabilir.
    pair.allowed_motion = contact.point_count != 0 ? pair.reuse_motion : contact.separation - contact_margin;

    const u32 old_count = pair.point_count;
    u32 old_ids[4] = {};
    f32 old_impulses[4] = {};
    for (u32 i = 0; i < old_count; ++i) {
        old_ids[i] = manifold.points[i].id;
        old_impulses[i] = manifold.points[i].normal_impulse;
    }
    pair.point_count = static_cast<u8>(contact.point_count);
    if (contact.point_count == 0) {
        return false;
    }

    manifold.normal = rotate(shape_a.rotation, contact.normal);
    for (u32 i = 0; i < contact.point_count; ++i) {
        const HullContactPoint& from = contact.points[i];
        ManifoldPoint& to = manifold.points[i];
        to.anchor_a = shape_a.offset + rotate(shape_a.rotation, from.on_a);
        to.anchor_b = shape_b.offset + rotate(shape_b.rotation, from.on_b);
        to.separation = from.separation;
        to.id = from.id;
        to.normal_impulse = 0.0f;
        for (u32 j = 0; j < old_count; ++j) {
            if (old_ids[j] == from.id) {
                to.normal_impulse = old_impulses[j];
            }
        }
    }
    if (old_count == 0) {
        manifold.friction_impulse[0] = 0.0f;
        manifold.friction_impulse[1] = 0.0f;
        manifold.twist_impulse = 0.0f;
    }
    return false;
}

} // namespace wimble::physics
