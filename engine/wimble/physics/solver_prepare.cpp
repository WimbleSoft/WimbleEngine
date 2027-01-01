#include "wimble/physics/solver_contact.h"

#include "wimble/physics/material.h"

#include <cstddef>

namespace wimble::physics {

namespace {

// The fields of Manifold in float order.
constexpr usize point_floats = sizeof(ManifoldPoint) / sizeof(f32);
constexpr usize anchor_a_at = offsetof(ManifoldPoint, anchor_a) / sizeof(f32);
constexpr usize anchor_b_at = offsetof(ManifoldPoint, anchor_b) / sizeof(f32);
constexpr usize impulse_at = offsetof(ManifoldPoint, normal_impulse) / sizeof(f32);
constexpr usize normal_at = offsetof(Manifold, normal) / sizeof(f32);
constexpr usize friction_impulse_at = offsetof(Manifold, friction_impulse) / sizeof(f32);
constexpr usize twist_impulse_at = offsetof(Manifold, twist_impulse) / sizeof(f32);
static_assert(offsetof(BodyRecord, rotation) == 6 * sizeof(f32));
static_assert(offsetof(BodyRecord, velocity) == 10 * sizeof(f32));

constexpr f32 tiny = 1e-30f;
// A point this far from the surface has no share in friction, m.
constexpr f32 friction_range = 0.005f;

constexpr Manifold empty_manifold{};
constexpr BodyRecord idle_record{{0.0, 0.0, 0.0}, {0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};

template <class W>
Vec3W<W> keep(const typename W::Mask& mask, const Vec3W<W>& v) {
    const W zero = splat<W>(0.0f);
    return {select(mask, v.x, zero), select(mask, v.y, zero), select(mask, v.z, zero)};
}

// A unit vector perpendicular to the normal. Computed in A's axes: as long as the normal does not change there the
// direction does not change either, and the stored friction impulse has the same direction in the next step. The rule
// must stay the same as in contact_tangent: when the normal changes, that is what turns the impulse to the new
// directions.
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

// The same two materials mostly come one after another, so the square root is taken once.
class MaterialMixer {
public:
    explicit MaterialMixer(const Material* materials)
        : materials_(materials), mixed_(combine(materials[0], materials[0])) {}

    [[nodiscard]] SurfaceMaterial mix(u8 a, u8 b) {
        if (a != a_ || b != b_) {
            a_ = a;
            b_ = b;
            mixed_ = combine(materials_[a], materials_[b]);
        }
        return mixed_;
    }

private:
    const Material* materials_;
    SurfaceMaterial mixed_;
    u8 a_ = 0;
    u8 b_ = 0;
};

// The coefficients of eight surfaces, per point.
struct PointMaterials {
    alignas(simd_alignment) f32 friction[4][8];
    alignas(simd_alignment) f32 restitution[4][8];
    bool has_border; // the points of a surface are on different materials, otherwise only the first rows are written
};

// The lanes after used are empty.
void load_materials(MaterialMixer& mixer, const Manifold* const (&manifolds)[8], u32 used, PointMaterials& out) {
    out.has_border = false;
    for (u32 lane = 0; lane < 8; ++lane) {
        const Manifold& manifold = *manifolds[lane];
        const SurfaceMaterial first =
            lane < used ? mixer.mix(manifold.materials_a[0], manifold.material_b) : SurfaceMaterial{0.0f, 0.0f};
        out.friction[0][lane] = first.friction;
        out.restitution[0][lane] = first.restitution;
        for (const u8 material : manifold.materials_a) {
            out.has_border = out.has_border || material != manifold.materials_a[0];
        }
    }
    if (!out.has_border) {
        return;
    }
    for (u32 k = 1; k < 4; ++k) {
        for (u32 lane = 0; lane < 8; ++lane) {
            const Manifold& manifold = *manifolds[lane];
            const SurfaceMaterial point =
                lane < used ? mixer.mix(manifold.materials_a[k], manifold.material_b) : SurfaceMaterial{0.0f, 0.0f};
            out.friction[k][lane] = point.friction;
            out.restitution[k][lane] = point.restitution;
        }
    }
}

// The sum of the differences from the first point: the coefficient of a surface with one material does not change even
// if the weights do not add up to exactly 1.
template <class W>
W weigh(const f32 (&values)[4][8], const W (&weights)[4], bool has_border) {
    const W first = load_aligned<W>(values[0]);
    if (!has_border) {
        return first;
    }
    W sum = first;
    for (u32 k = 1; k < 4; ++k) {
        sum = fma(weights[k], load_aligned<W>(values[k]) - first, sum);
    }
    return max(sum, splat<W>(0.0f));
}

// Finds bodies that appear in more than one slot and raises the inverse masses to match the mass of their parts.
template <class W>
void split_repeated_bodies(ContactBatch<W>& batch) {
    alignas(simd_alignment) f32 pieces[2][8];
    batch.repeats_bodies = false;
    for (u32 place = 0; place < 16; ++place) {
        const u32 body = batch.body_at(place);
        u32 count = 0;
        u32 earlier = 0;
        for (u32 other = 0; body != 0 && other < 16; ++other) {
            if (batch.body_at(other) == body) {
                ++count;
                earlier += other < place ? 1u : 0u;
            }
        }
        batch.sharers[place] = static_cast<u8>(earlier == 0 ? count : 0);
        batch.repeats_bodies = batch.repeats_bodies || count > 1;
        pieces[place / 8][place % 8] = count > 1 ? static_cast<f32>(count) : 1.0f;
    }
    if (!batch.repeats_bodies) {
        return;
    }
    const auto scale = [](W& inverse_mass, SymmetricW<W>& i, const W& factor) {
        inverse_mass = inverse_mass * factor;
        i = {i.xx * factor, i.yy * factor, i.zz * factor, i.xy * factor, i.xz * factor, i.yz * factor};
    };
    scale(batch.inverse_mass_a, batch.inverse_inertia_a, load_aligned<W>(pieces[0]));
    scale(batch.inverse_mass_b, batch.inverse_inertia_b, load_aligned<W>(pieces[1]));
}

} // namespace

template <class W>
WIMBLE_FLATTEN void prepare_contacts(const ContactSources& sources, const ContactSet& contacts, const ContactColor& color,
                      ContactBatch<W>* batches, u32 begin, u32 end) {
    const W zero = splat<W>(0.0f);
    const W one = splat<W>(1.0f);
    const W half = splat<W>(0.5f);
    MaterialMixer mixer(sources.materials);
    PointMaterials materials;
    for (u32 i = begin; i < end; ++i) {
        ContactBatch<W>& batch = batches[i];
        const Manifold* manifolds[8];
        const BodyRecord* records_a[8];
        const BodyRecord* records_b[8];
        alignas(simd_alignment) f32 offsets[3][8];
        alignas(simd_alignment) f32 counts[8];
        for (u32 lane = 0; lane < 8; ++lane) {
            const u32 entry = i * 8 + lane;
            if (entry < color.count) {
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
        batch.repeats_bodies = false;
        if (color.repeats_bodies) {
            split_repeated_bodies(batch);
        }
        const auto a_moves = less(zero, batch.inverse_mass_a);
        const auto b_moves = less(zero, batch.inverse_mass_b);
        batch.writes_a = static_cast<u8>(bits(a_moves));
        batch.writes_b = static_cast<u8>(bits(b_moves));
        batch.inverse_dt = sources.inverse_dt;
        const auto both_move = mask_and(a_moves, b_moves);
        const Softness& soft = sources.between_dynamic;
        const Softness& stiff = sources.with_fixed;
        batch.bias_rate = select(both_move, splat<W>(soft.bias_rate), splat<W>(stiff.bias_rate));
        batch.deep_rate = select(both_move, splat<W>(sources.deep_rate), zero);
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

        // --- Points ---

        const W mass_sum = batch.inverse_mass_a + batch.inverse_mass_b;
        const W count = load_aligned<W>(counts);
        Vec3W<W> r_a[4];
        Vec3W<W> r_b[4];
        Vec3W<W> turned_a[4]; // I^-1 cross(r, n)
        Vec3W<W> turned_b[4];
        W active[4]; // 1 or 0
        for (u32 k = 0; k < 4; ++k) {
            ContactBatchPoint<W>& point = batch.points[k];
            const usize at = k * point_floats;
            const auto used = less(splat<W>(static_cast<f32>(k)), count);
            active[k] = select(used, one, zero);
            // The slot of an empty point holds values left from an earlier contact.
            const Vec3W<W> on_a = keep<W>(used, turn_a * vector_field(at + anchor_a_at));
            const Vec3W<W> on_b = keep<W>(used, turn_b * vector_field(at + anchor_b_at));
            const Vec3W<W> between = offset + (on_b - on_a);
            point.separation = dot(normal, between);
            point.current_separation = point.separation;
            // As a surface is reused, the two points slide away from each other. If the force were not applied to both
            // bodies at the same world point, the middle of the two, it would create angular momentum. The points of a
            // contact made ahead, however, meet at the moment they touch: on each body its own point is right. The
            // point of a body coming from the side can already be close to the plane, its distance along the surface
            // gives it away: a reused surface does not slide that far.
            const W slip_square = fnma(point.separation, point.separation, dot(between, between));
            const auto touches =
                mask_and(used, mask_and(less_equal(point.separation, splat<W>(contact_margin)),
                                        less_equal(slip_square, splat<W>(4.0f * contact_margin * contact_margin))));
            const Vec3W<W> half_way = keep<W>(touches, between * half);
            r_a[k] = on_a + half_way;
            r_b[k] = on_b - half_way;
            point.arm_a = cross(r_a[k], normal);
            point.arm_b = cross(r_b[k], normal);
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

        // --- Friction and twist, at the middle of the touching points ---

        // A point in the list can be centimeters away from the surface. The weight does not come from the impulse: a
        // shifting center tilts the body, on a tilted body the load shifts more, and a resting box would jitter. In a
        // contact made ahead no point touches yet, then the distance is measured from the closest one: that one will
        // touch first.
        W nearest = splat<W>(1e30f);
        for (u32 k = 0; k < 4; ++k) {
            nearest = min(nearest, select(less(zero, active[k]), batch.points[k].separation, nearest));
        }
        nearest = max(nearest, zero);
        W nearness[4]; // 1 on a touching point, 0 at friction_range away from it and on an empty point
        for (u32 k = 0; k < 4; ++k) {
            const W left = fnma(splat<W>(1.0f / friction_range), batch.points[k].separation - nearest, one);
            nearness[k] = active[k] * max(min(left, one), zero);
        }
        const W share = inverse_or_zero((nearness[0] + nearness[1]) + (nearness[2] + nearness[3]));
        W weights[4]; // their sum is 1, 0 on an empty lane
        for (u32 k = 0; k < 4; ++k) {
            weights[k] = nearness[k] * share;
        }
        const auto middle_of = [&weights](const Vec3W<W>(&points)[4]) -> Vec3W<W> {
            return add_scaled(add_scaled(add_scaled(points[0] * weights[0], points[1], weights[1]), points[2], weights[2]),
                              points[3], weights[3]);
        };
        batch.center_a = middle_of(r_a);
        batch.center_b = middle_of(r_b);

        W spread = zero;
        for (u32 k = 0; k < 4; ++k) {
            const Vec3W<W> away = r_a[k] - batch.center_a;
            spread = fma(weights[k], dot(away, away), spread);
        }
        load_materials(mixer, manifolds, color.count - i * 8, materials);
        batch.friction = weigh<W>(materials.friction, weights, materials.has_border);
        batch.twist_limit = batch.friction * sqrt(spread);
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

        // --- Bounce ---

        batch.restitution = weigh<W>(materials.restitution, weights, materials.has_border);
        batch.bouncy_lanes = static_cast<u8>(bits(less(zero, batch.restitution)));
        if (batch.bouncy_lanes != 0) {
            // A suspended body and one waiting for space to wake stay in place. The velocity in the record is for
            // later, nothing bounces off it.
            for (u32 lane = 0; lane < 8; ++lane) {
                if (batch.body_a[lane] == 0 || sources.bodies[manifolds[lane]->body_a].suspended) {
                    records_a[lane] = &idle_record;
                }
                if (batch.body_b[lane] == 0 || sources.bodies[manifolds[lane]->body_b].suspended) {
                    records_b[lane] = &idle_record;
                }
            }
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
        for (u32 lane = 0; lane < 8 && i * 8 + lane < color.count; ++lane) {
            const u32 entry = i * 8 + lane;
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
