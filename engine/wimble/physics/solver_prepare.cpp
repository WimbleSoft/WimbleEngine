#include "wimble/physics/solver_contact.h"

#include <cstddef>

namespace wimble::physics {

namespace {

// Manifold'un float sırasıyla alanları.
constexpr usize point_floats = sizeof(ManifoldPoint) / sizeof(f32);
constexpr usize anchor_a_at = offsetof(ManifoldPoint, anchor_a) / sizeof(f32);
constexpr usize anchor_b_at = offsetof(ManifoldPoint, anchor_b) / sizeof(f32);
constexpr usize impulse_at = offsetof(ManifoldPoint, normal_impulse) / sizeof(f32);
constexpr usize normal_at = offsetof(Manifold, normal) / sizeof(f32);
constexpr usize friction_impulse_at = offsetof(Manifold, friction_impulse) / sizeof(f32);
constexpr usize twist_impulse_at = offsetof(Manifold, twist_impulse) / sizeof(f32);
constexpr usize friction_at = offsetof(Manifold, friction) / sizeof(f32);
constexpr usize restitution_at = offsetof(Manifold, restitution) / sizeof(f32);
static_assert(offsetof(BodyRecord, rotation) == 6 * sizeof(f32));
static_assert(offsetof(BodyRecord, velocity) == 10 * sizeof(f32));

constexpr f32 tiny = 1e-30f;

constexpr Manifold empty_manifold{};
constexpr BodyRecord idle_record{{0.0, 0.0, 0.0}, {0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};

template <class W>
Vec3W<W> keep(const typename W::Mask& mask, const Vec3W<W>& v) {
    const W zero = splat<W>(0.0f);
    return {select(mask, v.x, zero), select(mask, v.y, zero), select(mask, v.z, zero)};
}

// value sıfırsa ya da eksiyse 0: iki tarafı da itilemeyen boş şerit.
template <class W>
W inverse_or_zero(const W& value) {
    const W zero = splat<W>(0.0f);
    return select(less(zero, value), splat<W>(1.0f) / value, zero);
}

// Normale dik bir birim vektör. A'nın eksenlerinde hesaplanır: normal orada değişmedikçe yön de değişmez ve
// saklanan sürtünme impulsu sonraki adımda aynı yöndedir.
template <class W>
Vec3W<W> find_tangent(const Vec3W<W>& n) {
    const W zero = splat<W>(0.0f);
    const auto steep = less(splat<W>(0.7f), abs(n.x));
    const W y = select(steep, zero, n.z);
    const W x = select(steep, neg(n.z), zero);
    const W z = select(steep, n.x, neg(n.y));
    const W square = fma(z, z, fma(y, y, x * x));
    const W scale = splat<W>(1.0f) / sqrt(max(square, splat<W>(tiny)));
    return Vec3W<W>{x, y, z} * scale;
}

template <class W>
Mat3W<W> load_rotation(const BodyRecord* const (&records)[8]) {
    W rows[8];
    load_rows(rows, [&](u32 lane) { return as_floats(*records[lane]) + 4; });
    return matrix_from(QuatW<W>{rows[2], rows[3], rows[4], rows[5]});
}

template <class W>
struct RecordMotion {
    Vec3W<W> linear;
    Vec3W<W> angular;
};

template <class W>
RecordMotion<W> load_velocity(const BodyRecord* const (&records)[8]) {
    W rows[8];
    load_rows(rows, [&](u32 lane) { return as_floats(*records[lane]) + 8; });
    return {{rows[2], rows[3], rows[4]}, {rows[5], rows[6], rows[7]}};
}

template <class W>
void load_inertia(const BodyInertia* inertias, const u32 (&index)[8], W& inverse_mass, SymmetricW<W>& inverse_inertia) {
    W rows[8];
    load_rows(rows, [&](u32 lane) { return as_floats(inertias[index[lane]]); });
    inverse_mass = rows[0];
    inverse_inertia = {rows[1], rows[2], rows[3], rows[4], rows[5], rows[6]};
}

} // namespace

template <class W>
void prepare_contacts(const ContactSources& sources, const ContactSet& contacts, const ContactColor& color,
                      ContactBatch<W>* batches, u32 begin, u32 end) {
    const W zero = splat<W>(0.0f);
    const W one = splat<W>(1.0f);
    const W half = splat<W>(0.5f);
    for (u32 i = begin; i < end; ++i) {
        ContactBatch<W>& batch = batches[i];
        const Manifold* manifolds[8];
        const BodyRecord* records_a[8];
        const BodyRecord* records_b[8];
        alignas(simd_alignment) f32 offsets[3][8];
        alignas(simd_alignment) f32 counts[8];
        for (u32 lane = 0; lane < 8; ++lane) {
            const u32 entry = i * color.lanes + lane;
            if (lane < color.lanes && entry < color.count) {
                const Manifold& manifold = contacts.manifold(color.manifolds[entry]);
                manifolds[lane] = &manifold;
                records_a[lane] = &sources.records[manifold.body_a];
                records_b[lane] = &sources.records[manifold.body_b];
                batch.body_a[lane] = sources.solver_index[manifold.body_a];
                batch.body_b[lane] = sources.solver_index[manifold.body_b];
            } else {
                manifolds[lane] = &empty_manifold;
                records_a[lane] = &idle_record;
                records_b[lane] = &idle_record;
                batch.body_a[lane] = 0;
                batch.body_b[lane] = 0;
            }
            const Vec3 offset = to_vec3(records_b[lane]->position - records_a[lane]->position);
            offsets[0][lane] = offset.x;
            offsets[1][lane] = offset.y;
            offsets[2][lane] = offset.z;
            counts[lane] = static_cast<f32>(manifolds[lane]->point_count);
        }

        W fields[6][8];
        for (u32 row = 0; row < 6; ++row) {
            load_rows(fields[row], [&](u32 lane) { return as_floats(*manifolds[lane]) + row * 8; });
        }
        const auto field = [&](usize at) -> const W& { return fields[at / 8][at % 8]; };
        const auto vector_field = [&](usize at) -> Vec3W<W> { return {field(at), field(at + 1), field(at + 2)}; };

        load_inertia(sources.inertias, batch.body_a, batch.inverse_mass_a, batch.inverse_inertia_a);
        load_inertia(sources.inertias, batch.body_b, batch.inverse_mass_b, batch.inverse_inertia_b);
        const auto a_moves = less(zero, batch.inverse_mass_a);
        const auto b_moves = less(zero, batch.inverse_mass_b);
        batch.writes_a = bits(a_moves);
        batch.writes_b = bits(b_moves);
        batch.inverse_dt = sources.inverse_dt;
        const auto both_move = mask_and(a_moves, b_moves);
        const Softness& soft = sources.between_dynamic;
        const Softness& stiff = sources.with_fixed;
        batch.bias_rate = select(both_move, splat<W>(soft.bias_rate), splat<W>(stiff.bias_rate));
        batch.mass_scale = select(both_move, splat<W>(soft.mass_scale), splat<W>(stiff.mass_scale));
        batch.impulse_scale = select(both_move, splat<W>(soft.impulse_scale), splat<W>(stiff.impulse_scale));

        const Mat3W<W> turn_a = load_rotation<W>(records_a);
        const Mat3W<W> turn_b = load_rotation<W>(records_b);
        const Vec3W<W> offset{load_aligned<W>(offsets[0]), load_aligned<W>(offsets[1]), load_aligned<W>(offsets[2])};
        const Vec3W<W> local_normal = vector_field(normal_at);
        const Vec3W<W> normal = turn_a * local_normal;
        const Vec3W<W> tangent = turn_a * find_tangent(local_normal);
        batch.normal = normal;
        batch.tangent = tangent;

        // --- Noktalar ---

        const W mass_sum = batch.inverse_mass_a + batch.inverse_mass_b;
        const W count = load_aligned<W>(counts);
        Vec3W<W> r_a[4];
        Vec3W<W> r_b[4];
        Vec3W<W> turned_a[4]; // I^-1 cross(r, n)
        Vec3W<W> turned_b[4];
        W active[4]; // 1 ya da 0
        for (u32 k = 0; k < 4; ++k) {
            ContactBatchPoint<W>& point = batch.points[k];
            const usize at = k * point_floats;
            const auto used = less(splat<W>(static_cast<f32>(k)), count);
            active[k] = select(used, one, zero);
            // Boş noktanın yuvasında önceki temastan kalan değerler durur.
            r_a[k] = keep<W>(used, turn_a * vector_field(at + anchor_a_at));
            r_b[k] = keep<W>(used, turn_b * vector_field(at + anchor_b_at));
            point.arm_a = cross(r_a[k], normal);
            point.arm_b = cross(r_b[k], normal);
            point.separation = dot(normal, offset + (r_b[k] - r_a[k]));
            point.impulse = select(used, field(at + impulse_at), zero);
            turned_a[k] = batch.inverse_inertia_a * point.arm_a;
            turned_b[k] = batch.inverse_inertia_b * point.arm_b;
        }
        const auto coupling = [&](u32 p, u32 q) -> W {
            return mass_sum + (dot(batch.points[p].arm_a, turned_a[q]) + dot(batch.points[p].arm_b, turned_b[q]));
        };
        for (u32 k = 0; k < 4; ++k) {
            batch.points[k].mass = active[k] * inverse_or_zero(coupling(k, k));
        }
        batch.coupling[0] = coupling(0, 1);
        batch.coupling[1] = coupling(0, 2);
        batch.coupling[2] = coupling(0, 3);
        batch.coupling[3] = coupling(1, 2);
        batch.coupling[4] = coupling(1, 3);
        batch.coupling[5] = coupling(2, 3);

        // --- Sürtünme ve burulma, noktaların ortasında ---

        const W share = one / max(count, one);
        const Vec3W<W> middle_a = ((r_a[0] + r_a[1]) + (r_a[2] + r_a[3])) * share;
        const Vec3W<W> middle_b = ((r_b[0] + r_b[1]) + (r_b[2] + r_b[3])) * share;
        // Kuvvet iki gövdeye aynı dünya noktasından uygulanmazsa açısal momentum doğardı.
        const Vec3W<W> correction = (offset + (middle_b - middle_a)) * half;
        batch.center_a = middle_a + correction;
        batch.center_b = middle_b - correction;

        W spread = zero;
        for (u32 k = 0; k < 4; ++k) {
            const Vec3W<W> away = r_a[k] - middle_a;
            spread = fma(active[k], dot(away, away), spread);
        }
        batch.friction = field(friction_at);
        batch.twist_limit = batch.friction * sqrt(spread * share);
        batch.twist_mass = inverse_or_zero(dot(normal, batch.inverse_inertia_a * normal) +
                                           dot(normal, batch.inverse_inertia_b * normal));
        batch.twist_impulse = field(twist_impulse_at);

        const Vec3W<W> tangent_2 = cross(normal, tangent);
        const Vec3W<W> arm_a1 = cross(batch.center_a, tangent);
        const Vec3W<W> arm_a2 = cross(batch.center_a, tangent_2);
        const Vec3W<W> arm_b1 = cross(batch.center_b, tangent);
        const Vec3W<W> arm_b2 = cross(batch.center_b, tangent_2);
        const Vec3W<W> turned_a2 = batch.inverse_inertia_a * arm_a2;
        const Vec3W<W> turned_b2 = batch.inverse_inertia_b * arm_b2;
        const W k11 = mass_sum + (dot(arm_a1, batch.inverse_inertia_a * arm_a1) +
                                  dot(arm_b1, batch.inverse_inertia_b * arm_b1));
        const W k12 = dot(arm_a1, turned_a2) + dot(arm_b1, turned_b2);
        const W k22 = mass_sum + (dot(arm_a2, turned_a2) + dot(arm_b2, turned_b2));
        const W inverse_determinant = inverse_or_zero(fnma(k12, k12, k11 * k22));
        batch.friction_mass[0] = k22 * inverse_determinant;
        batch.friction_mass[1] = neg(k12) * inverse_determinant;
        batch.friction_mass[2] = k11 * inverse_determinant;
        batch.friction_impulse[0] = field(friction_impulse_at);
        batch.friction_impulse[1] = field(friction_impulse_at + 1);

        // --- Sekme ---

        batch.restitution = field(restitution_at);
        batch.bouncy_lanes = bits(less(zero, batch.restitution));
        if (batch.bouncy_lanes != 0) {
            const RecordMotion<W> a = load_velocity<W>(records_a);
            const RecordMotion<W> b = load_velocity<W>(records_b);
            const W linear = dot(normal, b.linear - a.linear);
            for (u32 k = 0; k < 4; ++k) {
                const ContactBatchPoint<W>& point = batch.points[k];
                batch.approach_speed[k] = linear + (dot(point.arm_b, b.angular) - dot(point.arm_a, a.angular));
                batch.largest_impulse[k] = zero;
            }
        }
    }
}

template <class W>
void store_impulses(ContactSet& contacts, const ContactColor& color, const ContactBatch<W>* batches, u32 begin,
                    u32 end) {
    for (u32 i = begin; i < end; ++i) {
        const ContactBatch<W>& batch = batches[i];
        alignas(simd_alignment) f32 values[7][8];
        for (u32 k = 0; k < 4; ++k) {
            store(values[k], batch.points[k].impulse);
        }
        store(values[4], batch.friction_impulse[0]);
        store(values[5], batch.friction_impulse[1]);
        store(values[6], batch.twist_impulse);
        for (u32 lane = 0; lane < color.lanes; ++lane) {
            const u32 entry = i * color.lanes + lane;
            if (entry >= color.count) {
                break;
            }
            Manifold& manifold = contacts.manifold(color.manifolds[entry]);
            for (u32 k = 0; k < 4; ++k) {
                manifold.points[k].normal_impulse = values[k][lane];
            }
            manifold.friction_impulse[0] = values[4][lane];
            manifold.friction_impulse[1] = values[5][lane];
            manifold.twist_impulse = values[6][lane];
        }
    }
}

template void prepare_contacts<f32x8>(const ContactSources&, const ContactSet&, const ContactColor&,
                                      ContactBatch<f32x8>*, u32, u32);
template void prepare_contacts<f32x8_ref>(const ContactSources&, const ContactSet&, const ContactColor&,
                                          ContactBatch<f32x8_ref>*, u32, u32);
template void store_impulses<f32x8>(ContactSet&, const ContactColor&, const ContactBatch<f32x8>*, u32, u32);
template void store_impulses<f32x8_ref>(ContactSet&, const ContactColor&, const ContactBatch<f32x8_ref>*, u32, u32);

} // namespace wimble::physics
