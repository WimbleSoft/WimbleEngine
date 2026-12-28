#include "wimble/physics/contacts.h"

#include "wimble/math/mat3.h"
#include "wimble/physics/collide_round.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/lanes.h"

#include <bit>
#include <cmath>
#include <cstddef>
#include <new>

namespace wimble::physics {

namespace {

// Çözücünün belleği yüzey sınırının tamamına göre ayrılsaydı bütçenin üçte birini alırdı. Sıkışık bir yığında gövde
// başına üç-beş yüzey düşer.
constexpr u32 solved_manifolds_per_body = 8;

// Yüzeyin normali bundan çok dönünce eski sürtünme impulsu yeni düzlemde anlamsızdır.
constexpr f32 same_plane_cosine = 0.9f;

// Çözücü bu gövdenin hızını değiştirir mi.
bool is_pushed(u32 body, const Body* bodies, const u32* solver_index) {
    return solver_index[body] != 0 && bodies[body].type == BodyType::dynamic;
}

// rotation ve position, B'nin gövdesinin A'nınkine göre duruşu. Sonuç A şeklinin ekseninde.
HullContact collide_shapes(const Shape& a, const Shape& b, const Quat& rotation, const Vec3& position,
                           SatCache& cache) {
    const Quat to_a = conjugate(a.rotation);
    const Quat shape_rotation = normalize(to_a * rotation * b.rotation);
    const Vec3 shape_position = rotate(to_a, position + rotate(rotation, b.offset) - a.offset);
    return a.type == ShapeType::hull && b.type == ShapeType::hull
               ? collide_hulls(*a.hull, *b.hull, shape_rotation, shape_position, cache)
               : collide_round_shapes(a, b, shape_rotation, shape_position);
}

} // namespace

void ContactSet::init(Arena& arena, u32 max_pairs, u32 max_manifolds, u32 max_bodies, u32 max_awake) {
    WIMBLE_CHECK(max_pairs != 0 && max_pairs <= (1u << 28), "pair limit %u is out of range", max_pairs);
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
        // Bir renkteki her yüzeyin en az bir hareketli gövdesi vardır ve o gövde bu renkte bir kez geçer.
        color_lists_[color] = require_array<u32>(arena, color == overflow_color ? batch_capacity_ * 8 : max_awake);
        color_sizes_[color] = 0;
    }
    batch_count_ = 0;
    bouncy_count_ = 0;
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

// Aynı yuvayı isteyenlerden biri alır, öbürü ilerler. O sırada silme olmadığı için arama zinciri kopmaz.
void ContactSet::insert_key(u64 key) {
    for (u32 slot = home_slot(key);; slot = (slot + 1) & key_mask_) {
        u64 seen = keys_[slot].load(std::memory_order_relaxed);
        WIMBLE_ASSERT(seen != key, "pair is already in the set");
        if (seen == empty_key && keys_[slot].compare_exchange_strong(seen, key, std::memory_order_relaxed)) {
            return;
        }
    }
}

// Aynı gövdeye aynı anda bağlananlar: başı kim değiştirdiyse eski başın previous'unu yalnızca o yazar.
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

u32 ContactSet::add(u64 key, const Shape* shapes) {
    return available() == 0 ? no_index : fill(reserve(1), 0, key, shapes);
}

ContactSet::NewPairs ContactSet::reserve(u32 count) {
    return {pair_pool_.take_batch(count), manifold_pool_.take_batch(count), reserve_live(count)};
}

u32 ContactSet::fill(const NewPairs& reserved, u32 i, u64 key, const Shape* shapes) {
    u32 a = static_cast<u32>(key >> 32);
    u32 b = static_cast<u32>(key);
    if (shapes[a].radius < shapes[b].radius) {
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
    pair.body_a = shapes[a].body;
    pair.body_b = shapes[b].body;
    pair.allowed_motion = -1.0f; // ilk adımda mutlaka hesaplanır
    pair.reuse_motion = quarter < 0.02f ? quarter : 0.02f;
    pair.radius_b = shapes[b].radius;
    pair.manifold = reserved.manifolds[i];

    const Material& material_a = shapes[a].material;
    const Material& material_b = shapes[b].material;
    Manifold& manifold = manifolds_[pair.manifold];
    manifold = {};
    manifold.friction = std::sqrt(material_a.friction * material_b.friction);
    manifold.restitution =
        material_a.restitution > material_b.restitution ? material_a.restitution : material_b.restitution;
    manifold.body_a = pair.body_a;
    manifold.body_b = pair.body_b;
    manifold.slot = no_index;

    set_live(reserved.first_live + i, index);
    insert_key(key);
    link(index, 0, pair.body_a);
    link(index, 1, pair.body_b);
    return index;
}

void ContactSet::remove(u32 index) {
    ContactPair& pair = pairs_[index];
    WIMBLE_ASSERT(pair.shape_a != no_index);
    unlink(index, 0, pair.body_a);
    unlink(index, 1, pair.body_b);
    if (manifolds_[pair.manifold].slot != no_index) {
        stop_solving(pair.manifold);
    }
    manifold_pool_.give_back(pair.manifold);
    pair_pool_.give_back(index);
    if (is_live(index)) {
        put_to_sleep(index);
    }

    const auto key_at = [this](u32 slot) { return keys_[slot].load(std::memory_order_relaxed); };
    u32 hole = find_slot(pair_key(pair.shape_a, pair.shape_b));
    WIMBLE_ASSERT(key_at(hole) != empty_key);
    // Silindi işareti bırakılmaz: ardından gelenler, evlerinden öteye düşmeyecekse deliğe kaydırılır.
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

// Boşalan yere listenin sonuncusu gelir.
void ContactSet::put_to_sleep(u32 index) {
    const u32 place = live_places_[index];
    const u32 last = live_[--live_count_];
    set_live(place, last);
    live_places_[index] = no_index;
}

void ContactSet::remove_all_of(u32 body) {
    // Bağların sırası zamanlamaya bağlı, silme sırası ise sonra verilecek numaraları belirler.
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
    return {no_index,
            manifold,
            source.body_a,
            source.body_b,
            ColorChange::none,
            is_pushed(source.body_a, bodies, solver_index),
            is_pushed(source.body_b, bodies, solver_index),
            source.restitution > 0.0f};
}

bool ContactSet::start_solving(const ColorRequest& request) {
    WIMBLE_ASSERT(manifolds_[request.manifold].slot == no_index && (request.a_is_dynamic || request.b_is_dynamic));
    // Hareketli olmayan gövdenin maskesi hep 0'dır.
    const u32 free_colors = ~(body_colors_[request.body_a] | body_colors_[request.body_b]);
    // Sabit cisimle olanlar üstten doldurur: son çözülen, itilemeyen cismin teması olur.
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
    // Yüzeye yalnızca yazılır: okumak, her yeni temasta onu başka çekirdeğin önbelleğinden beklemek olurdu.
    manifolds_[request.manifold].slot = (color << slot_shift) | place;
    if (color != overflow_color) {
        const u32 bit = 1u << (color - 1);
        body_colors_[request.body_a] |= request.a_is_dynamic ? bit : 0u;
        body_colors_[request.body_b] |= request.b_is_dynamic ? bit : 0u;
    }
    bouncy_count_ += request.bounces ? 1u : 0u;
    return true;
}

bool ContactSet::leave_overflow(const ColorRequest& request) {
    WIMBLE_ASSERT(manifolds_[request.manifold].slot >> slot_shift == overflow_color);
    // Yer varken çıkarılan yüzey mutlaka geri girer.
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

    // Boşalan yere listenin sonuncusu gelir, öbür gruplar değişmez.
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
    bouncy_count_ -= target.restitution > 0.0f ? 1u : 0u;
}

void ContactSet::drop_sleeping(u32 color, const Body* bodies, const u32* solver_index) {
    u32* const list = color_lists_[color];
    const u32 count = color_sizes_[color];
    u32 kept = 0;
    u32 bouncy = 0;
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
        bouncy += manifold.restitution > 0.0f ? 1u : 0u;
    }
    color_sizes_[color] = kept;
    kept_bouncy_[color] = bouncy;
}

void ContactSet::finish_drop() {
    batch_count_ = 0;
    bouncy_count_ = 0;
    for (u32 index = 0; index < color_count; ++index) {
        batch_count_ += color(index).batch_count();
        bouncy_count_ += kept_bouncy_[index];
    }
}

Vec3 contact_tangent(const Vec3& normal) {
    return 0.7f < std::abs(normal.x) ? normalize(Vec3{-normal.z, 0.0f, normal.x})
                                     : normalize(Vec3{0.0f, normal.z, -normal.y});
}

u32 find_still_pairs(const ContactPair* const (&pairs)[8], u32 lanes, const BodyRecord* records) {
    static_assert(offsetof(ContactPair, position) == 4 * sizeof(f32));
    static_assert(offsetof(ContactPair, rotation) == 7 * sizeof(f32));
    static_assert(offsetof(ContactPair, allowed_motion) == 11 * sizeof(f32));
    static_assert(offsetof(ContactPair, radius_b) == 13 * sizeof(f32));
    static_assert(offsetof(BodyRecord, rotation) == 6 * sizeof(f32));
    static constexpr ContactPair no_pair{};

    const ContactPair* sources[8];
    const BodyRecord* a[8];
    const BodyRecord* b[8];
    alignas(simd_alignment) f32 offsets[3][8];
    for (u32 lane = 0; lane < 8; ++lane) {
        const ContactPair& pair = ((lanes >> lane) & 1) != 0 ? *pairs[lane] : no_pair;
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

    // refresh_contact'teki ölçü.
    const QuatW<W> change = relative({low[7], high[0], high[1], high[2]}, rotation);
    const Vec3W<W> turned{change.x, change.y, change.z};
    const Vec3W<W> moved = position - Vec3W<W>{low[4], low[5], low[6]};
    const W spin = sqrt(dot(turned, turned));
    const W motion = fma(spin + spin, high[5], sqrt(dot(moved, moved)));
    return bits(less_equal(motion, high[3])) & lanes;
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
    const HullContact contact = collide_shapes(shape_a, shape_b, rotation, position, pair.cache);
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
    manifold.point_count = contact.point_count;
    if (contact.point_count == 0) {
        return false;
    }

    const Vec3 normal = rotate(shape_a.rotation, contact.normal);
    if (old_count == 0 || dot(manifold.normal, normal) < same_plane_cosine) {
        manifold.friction_impulse[0] = 0.0f;
        manifold.friction_impulse[1] = 0.0f;
        manifold.twist_impulse = 0.0f;
    } else {
        // Normal azıcık dönünce de teğetler çeyrek ya da yarım tur atlayabilir. İmpuls eski yönünde kalmalı.
        const Vec3 old_tangent = contact_tangent(manifold.normal);
        const Vec3 kept = old_tangent * manifold.friction_impulse[0] +
                          cross(manifold.normal, old_tangent) * manifold.friction_impulse[1];
        const Vec3 tangent = contact_tangent(normal);
        manifold.friction_impulse[0] = dot(kept, tangent);
        manifold.friction_impulse[1] = dot(kept, cross(normal, tangent));
    }
    manifold.normal = normal;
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
    return false;
}

bool are_touching(const Shape& a, const Shape& b, const BodyRecord& body_a, const BodyRecord& body_b) {
    // Sıra çiftteki gibi: A, yarıçapı büyük olandır.
    if (a.radius < b.radius) {
        return are_touching(b, a, body_b, body_a);
    }
    const Quat to_a = conjugate(body_a.rotation);
    SatCache cache;
    return collide_shapes(a, b, to_a * body_b.rotation, rotate(to_a, to_vec3(body_b.position - body_a.position)), cache)
               .point_count != 0;
}

} // namespace wimble::physics
