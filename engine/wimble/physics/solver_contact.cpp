#include "wimble/physics/solver_contact.h"

#include "wimble/physics/tuning.h"

namespace wimble::physics {

namespace {

constexpr f32 max_push_speed = 3.0f;
constexpr f32 min_bounce_speed = 1.0f;
// Dört köşesine düşen kutuda tek tur, geri sekme hızının %3,5'ini alır ve kutuyu döndürür. İkincisinde kalan %0,5'tir.
constexpr u32 bounce_passes = 2;
constexpr f32 tiny = 1e-30f;

// Birkaç yuvada geçen gövdenin hızı, parçalarının ortalamasıdır. Farklar toplanır ki SolverBody'nin öbür alanları
// yuvarlanmasın.
template <class W>
void store_split_motions(const ContactBatch<W>& batch, SolverBody* bodies, const Motion<W>& a, const Motion<W>& b) {
    W rows[2][8] = {{a.linear.x, a.linear.y, a.linear.z, a.angular.x, a.angular.y, a.angular.z, a.kept[0], a.kept[1]},
                    {b.linear.x, b.linear.y, b.linear.z, b.angular.x, b.angular.y, b.angular.z, b.kept[0], b.kept[1]}};
    transpose8x8(rows[0]);
    transpose8x8(rows[1]);
    const u32 writes = batch.writes_a | (static_cast<u32>(batch.writes_b) << 8);
    for (u32 place = 0; place < 16; ++place) {
        const u32 sharers = batch.sharers[place];
        if (sharers == 0 || ((writes >> place) & 1) == 0) {
            continue;
        }
        const u32 body = batch.body_at(place);
        f32* const target = as_floats(bodies[body]);
        if (sharers == 1) {
            store(target, rows[place / 8][place % 8]);
            continue;
        }
        const W old = load<W>(target);
        W change = splat<W>(0.0f);
        for (u32 other = place; other < 16; ++other) {
            if (batch.body_at(other) == body) {
                change = change + (rows[other / 8][other % 8] - old);
            }
        }
        store(target, fma(change, splat<W>(1.0f / static_cast<f32>(sharers)), old));
    }
}

template <class W>
void store_motions(const ContactBatch<W>& batch, SolverBody* bodies, const Motion<W>& a, const Motion<W>& b) {
    if (batch.repeats_bodies) {
        store_split_motions(batch, bodies, a, b);
        return;
    }
    store_motion(bodies, batch.body_a, batch.writes_a, a);
    store_motion(bodies, batch.body_b, batch.writes_b, b);
}

template <class W>
void push(const ContactBatch<W>& batch, Motion<W>& a, Motion<W>& b, const Vec3W<W>& impulse, const Vec3W<W>& torque_a,
          const Vec3W<W>& torque_b) {
    a.linear = subtract_scaled(a.linear, impulse, batch.inverse_mass_a);
    a.angular = a.angular - batch.inverse_inertia_a * torque_a;
    b.linear = add_scaled(b.linear, impulse, batch.inverse_mass_b);
    b.angular = b.angular + batch.inverse_inertia_b * torque_b;
}

template <class W>
void push_along_normal(const ContactBatch<W>& batch, Motion<W>& a, Motion<W>& b, const W (&impulses)[4]) {
    const ContactBatchPoint<W>(&points)[4] = batch.points;
    const Vec3W<W> torque_a = add_scaled(
        add_scaled(add_scaled(points[0].arm_a * impulses[0], points[1].arm_a, impulses[1]), points[2].arm_a, impulses[2]),
        points[3].arm_a, impulses[3]);
    const Vec3W<W> torque_b = add_scaled(
        add_scaled(add_scaled(points[0].arm_b * impulses[0], points[1].arm_b, impulses[1]), points[2].arm_b, impulses[2]),
        points[3].arm_b, impulses[3]);
    const W total = (impulses[0] + impulses[1]) + (impulses[2] + impulses[3]);
    push(batch, a, b, batch.normal * total, torque_a, torque_b);
}

// Noktaların normal yönündeki göreli hızı.
template <class W>
void find_speeds(const ContactBatch<W>& batch, const Motion<W>& a, const Motion<W>& b, W (&speeds)[4]) {
    const W linear = dot(batch.normal, b.linear - a.linear);
    for (u32 i = 0; i < 4; ++i) {
        const ContactBatchPoint<W>& point = batch.points[i];
        speeds[i] = linear + (dot(point.arm_b, b.angular) - dot(point.arm_a, a.angular));
    }
}

// solve(i, hız), i. noktanın impuls değişimini döndürür. Her nokta öncekilerin değişimini görür.
template <class W, class Solve>
void solve_in_turn(const ContactBatch<W>& batch, W (&speeds)[4], W (&changes)[4], const Solve& solve) {
    const W(&k)[6] = batch.coupling;
    changes[0] = solve(0, speeds[0]);
    speeds[1] = fma(k[0], changes[0], speeds[1]);
    changes[1] = solve(1, speeds[1]);
    speeds[2] = fma(k[3], changes[1], fma(k[1], changes[0], speeds[2]));
    changes[2] = solve(2, speeds[2]);
    speeds[3] = fma(k[5], changes[2], fma(k[4], changes[1], fma(k[2], changes[0], speeds[3])));
    changes[3] = solve(3, speeds[3]);
}

// Gövdenin adım başından beri hareketi, üstündeki r noktasını normal yönünde along + dot(turn, cross(r, normal))
// kadar oynattı.
template <class W>
struct NormalDrift {
    W along;
    Vec3W<W> turn;
};

// change = R^T n - n olsun. dot(R r - r, n) = dot(change, r) ve r = n dot(n, r) + n x (r x n) olduğundan r'nin
// kendisi gerekmez. Normal boyunca olan kısımda bütün noktalar için merkezinki kullanılır: aradaki en çok birkaç
// santimetrelik fark, change'in normal yönündeki ikinci dereceden küçük payıyla çarpılır.
template <class W>
NormalDrift<W> find_drift(const SolverBody* bodies, const u32 (&index)[8], const Vec3W<W>& normal,
                          const Vec3W<W>& center) {
    W rows[8];
    load_rows(rows, [&](u32 lane) { return as_floats(bodies[index[lane]]) + 8; });
    const Vec3W<W> position{rows[0], rows[1], rows[2]};
    const Vec3W<W> axis{rows[4], rows[5], rows[6]};
    const Vec3W<W> half = cross(axis, normal);
    const Vec3W<W> twice = half + half;
    const Vec3W<W> change = subtract_scaled(cross(axis, twice), twice, rows[7]);
    return {fma(dot(change, normal), dot(normal, center), dot(normal, position)), cross(change, normal)};
}

template <class W>
void solve_twist(ContactBatch<W>& batch, const W& normal_impulse, Motion<W>& a, Motion<W>& b) {
    const W speed = dot(batch.normal, b.angular - a.angular);
    const W limit = batch.twist_limit * normal_impulse;
    const W old = batch.twist_impulse;
    batch.twist_impulse = max(min(fnma(batch.twist_mass, speed, old), limit), neg(limit));
    const Vec3W<W> torque = batch.normal * (batch.twist_impulse - old);
    a.angular = a.angular - batch.inverse_inertia_a * torque;
    b.angular = b.angular + batch.inverse_inertia_b * torque;
}

template <class W>
void solve_friction(ContactBatch<W>& batch, const W& normal_impulse, Motion<W>& a, Motion<W>& b) {
    const Vec3W<W> tangent_2 = cross(batch.normal, batch.tangent);
    const Vec3W<W> sliding =
        (b.linear + cross(b.angular, batch.center_b)) - (a.linear + cross(a.angular, batch.center_a));
    const W speed_1 = dot(sliding, batch.tangent);
    const W speed_2 = dot(sliding, tangent_2);
    const W old_1 = batch.friction_impulse[0];
    const W old_2 = batch.friction_impulse[1];
    const W wanted_1 = fnma(batch.friction_mass[1], speed_2, fnma(batch.friction_mass[0], speed_1, old_1));
    const W wanted_2 = fnma(batch.friction_mass[2], speed_2, fnma(batch.friction_mass[1], speed_1, old_2));

    const W limit = batch.friction * normal_impulse;
    const W square = fma(wanted_2, wanted_2, wanted_1 * wanted_1);
    const W scale = select(less(limit * limit, square), limit / sqrt(max(square, splat<W>(tiny))), splat<W>(1.0f));
    batch.friction_impulse[0] = wanted_1 * scale;
    batch.friction_impulse[1] = wanted_2 * scale;

    const Vec3W<W> impulse = add_scaled(batch.tangent * (batch.friction_impulse[0] - old_1), tangent_2,
                                        batch.friction_impulse[1] - old_2);
    push(batch, a, b, impulse, cross(batch.center_a, impulse), cross(batch.center_b, impulse));
}

template <bool use_bias, class W>
void solve_batches(ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end) {
    const W zero = splat<W>(0.0f);
    for (u32 i = begin; i < end; ++i) {
        ContactBatch<W>& batch = batches[i];
        Motion<W> a = load_motion<W>(bodies, batch.body_a);
        Motion<W> b = load_motion<W>(bodies, batch.body_b);
        const NormalDrift<W> drift_a = find_drift(bodies, batch.body_a, batch.normal, batch.center_a);
        const NormalDrift<W> drift_b = find_drift(bodies, batch.body_b, batch.normal, batch.center_b);
        const W drift = drift_b.along - drift_a.along;
        const W inverse_dt = splat<W>(batch.inverse_dt);

        W speeds[4];
        find_speeds(batch, a, b, speeds);
        W changes[4];
        solve_in_turn(batch, speeds, changes, [&](u32 index, const W& speed) -> W {
            ContactBatchPoint<W>& point = batch.points[index];
            const W separation = point.separation + drift +
                                 (dot(point.arm_b, drift_b.turn) - dot(point.arm_a, drift_a.turn));
            // Aralık varsa bu alt adımda tam kapanmasına izin verilir.
            const W closing_speed = separation * inverse_dt;
            const W old = point.impulse;
            W wanted;
            if constexpr (use_bias) {
                const auto open = less(zero, separation);
                const W deeper = min(separation + splat<W>(tuning::deep_contact), zero);
                const W push_speed =
                    max(fma(deeper, batch.deep_rate, separation * batch.bias_rate), splat<W>(-max_push_speed));
                const W bias = select(open, closing_speed, push_speed);
                const W mass_scale = select(open, splat<W>(1.0f), batch.mass_scale);
                const W impulse_scale = select(open, zero, batch.impulse_scale);
                wanted = fnma(impulse_scale, old, fnma(point.mass * mass_scale, speed + bias, old));
            } else {
                wanted = fnma(point.mass, speed + max(closing_speed, zero), old);
            }
            const W impulse = max(wanted, zero);
            point.impulse = impulse;
            if (batch.bouncy_lanes != 0) {
                batch.largest_impulse[index] = max(batch.largest_impulse[index], impulse);
            }
            return impulse - old;
        });
        push_along_normal(batch, a, b, changes);

        if constexpr (!use_bias) {
            const ContactBatchPoint<W>(&points)[4] = batch.points;
            const W normal_impulse = (points[0].impulse + points[1].impulse) + (points[2].impulse + points[3].impulse);
            batch.total_impulse = batch.total_impulse + normal_impulse;
            solve_twist(batch, normal_impulse, a, b);
            solve_friction(batch, normal_impulse, a, b);
        }
        store_motions(batch, bodies, a, b);
    }
}

} // namespace

Softness make_softness(f32 hertz, f32 damping, f32 dt) {
    const f32 omega = 2.0f * 3.14159265f * hertz;
    const f32 a1 = 2.0f * damping + dt * omega;
    const f32 a2 = dt * omega * a1;
    const f32 a3 = 1.0f / (1.0f + a2);
    return {omega / a1, a2 * a3, a3};
}

template <class W>
void warm_start_contacts(const ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end) {
    for (u32 i = begin; i < end; ++i) {
        const ContactBatch<W>& batch = batches[i];
        const ContactBatchPoint<W>(&points)[4] = batch.points;
        Motion<W> a = load_motion<W>(bodies, batch.body_a);
        Motion<W> b = load_motion<W>(bodies, batch.body_b);
        const W impulses[4] = {points[0].impulse, points[1].impulse, points[2].impulse, points[3].impulse};
        push_along_normal(batch, a, b, impulses);
        const Vec3W<W> friction = add_scaled(batch.tangent * batch.friction_impulse[0],
                                             cross(batch.normal, batch.tangent), batch.friction_impulse[1]);
        const Vec3W<W> twist = batch.normal * batch.twist_impulse;
        push(batch, a, b, friction, cross(batch.center_a, friction) + twist, cross(batch.center_b, friction) + twist);
        store_motions(batch, bodies, a, b);
    }
}

template <class W>
void solve_contacts(ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end, bool use_bias) {
    if (use_bias) {
        solve_batches<true>(batches, bodies, begin, end);
    } else {
        solve_batches<false>(batches, bodies, begin, end);
    }
}

template <class W>
void apply_restitution(ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end) {
    const W zero = splat<W>(0.0f);
    const W threshold = splat<W>(-min_bounce_speed);
    for (u32 i = begin; i < end; ++i) {
        ContactBatch<W>& batch = batches[i];
        if (batch.bouncy_lanes == 0) {
            continue;
        }
        Motion<W> a = load_motion<W>(bodies, batch.body_a);
        Motion<W> b = load_motion<W>(bodies, batch.body_b);
        for (u32 pass = 0; pass < bounce_passes; ++pass) {
            W speeds[4];
            find_speeds(batch, a, b, speeds);
            W changes[4];
            solve_in_turn(batch, speeds, changes, [&](u32 index, const W& speed) -> W {
                ContactBatchPoint<W>& point = batch.points[index];
                const W& approach = batch.approach_speed[index];
                // Impuls hiç oluşmadıysa cisimler birbirine değmemiştir.
                const auto bounces =
                    mask_and(mask_and(less(approach, threshold), less(zero, batch.largest_impulse[index])),
                             less(zero, batch.restitution));
                const W old = point.impulse;
                const W wanted = fnma(point.mass, fma(batch.restitution, approach, speed), old);
                point.impulse = select(bounces, max(wanted, zero), old);
                return point.impulse - old;
            });
            batch.total_impulse = batch.total_impulse + ((changes[0] + changes[1]) + (changes[2] + changes[3]));
            push_along_normal(batch, a, b, changes);
        }
        store_motions(batch, bodies, a, b);
    }
}

template <class W>
void read_approach_speeds(ContactBatch<W>* batches, const SolverBody* bodies, u32 begin, u32 end) {
    for (u32 i = begin; i < end; ++i) {
        ContactBatch<W>& batch = batches[i];
        if (batch.bouncy_lanes != 0) {
            find_speeds(batch, load_motion<W>(bodies, batch.body_a), load_motion<W>(bodies, batch.body_b),
                        batch.approach_speed);
        }
    }
}

template void read_approach_speeds<f32x8>(ContactBatch<f32x8>*, const SolverBody*, u32, u32);
template void read_approach_speeds<f32x8_ref>(ContactBatch<f32x8_ref>*, const SolverBody*, u32, u32);
template void warm_start_contacts<f32x8>(const ContactBatch<f32x8>*, SolverBody*, u32, u32);
template void warm_start_contacts<f32x8_ref>(const ContactBatch<f32x8_ref>*, SolverBody*, u32, u32);
template void solve_contacts<f32x8>(ContactBatch<f32x8>*, SolverBody*, u32, u32, bool);
template void solve_contacts<f32x8_ref>(ContactBatch<f32x8_ref>*, SolverBody*, u32, u32, bool);
template void apply_restitution<f32x8>(ContactBatch<f32x8>*, SolverBody*, u32, u32);
template void apply_restitution<f32x8_ref>(ContactBatch<f32x8_ref>*, SolverBody*, u32, u32);

} // namespace wimble::physics
