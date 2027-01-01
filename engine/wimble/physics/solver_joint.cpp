#include "wimble/physics/solver_joint.h"

#include <cstddef>

namespace wimble::physics {

namespace {

constexpr f32 tiny = 1e-30f;
constexpr f32 pi = 3.14159265f;
// A joint set up wide open and a limit exceeded by a lot are corrected at most at this speed. The 3 m/s of contacts
// would leave the joint open in an impact.
constexpr f32 max_point_speed = 10.0f; // m/s
constexpr f32 max_limit_speed = 10.0f; // rad/s

static_assert(offsetof(Joint, frame_a) == 8 * sizeof(f32));
static_assert(offsetof(Joint, impulses) == 16 * sizeof(f32));
static_assert(offsetof(BodyRecord, rotation) == 6 * sizeof(f32));
static_assert(offsetof(SolverBody, delta_position) == 8 * sizeof(f32));

constexpr Joint empty_joint{};
constexpr BodyRecord idle_record{{0.0, 0.0, 0.0}, {0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};

template <class W>
struct WideSoftness {
    W bias_rate;
    W mass_scale;
    W impulse_scale;
    W inverse_dt;
};

// The body's motion since the start of the step.
template <class W>
struct Drift {
    Vec3W<W> position;
    QuatW<W> rotation;
};

template <class W>
Drift<W> load_drift(const SolverBody* bodies, const u32 (&index)[8]) {
    W rows[8];
    load_rows(rows, [&](u32 lane) { return as_floats(bodies[index[lane]]) + 8; });
    return {{rows[0], rows[1], rows[2]}, {rows[4], rows[5], rows[6], rows[7]}};
}

template <class W>
SymmetricW<W> sum(const SymmetricW<W>& a, const SymmetricW<W>& b) {
    return {a.xx + b.xx, a.yy + b.yy, a.zz + b.zz, a.xy + b.xy, a.xz + b.xz, a.yz + b.yz};
}

// m is a symmetric matrix whose diagonal is not negative. On an empty lane (m = 0) the result is zero.
template <class W>
SymmetricW<W> inverse(const SymmetricW<W>& m) {
    const W xx = fnma(m.yz, m.yz, m.yy * m.zz);
    const W xy = fnma(m.xy, m.zz, m.xz * m.yz);
    const W xz = fnma(m.xz, m.yy, m.xy * m.yz);
    const W scale = inverse_or_zero(fma(m.xz, xz, fma(m.xy, xy, m.xx * xx)));
    return {xx * scale,
            fnma(m.xz, m.xz, m.xx * m.zz) * scale,
            fnma(m.xy, m.xy, m.xx * m.yy) * scale,
            xy * scale,
            xz * scale,
            fnma(m.xx, m.yz, m.xy * m.xz) * scale};
}

// The part from rotation of the velocity a unit impulse at the point causes there: -[r] I^-1 [r].
template <class W>
SymmetricW<W> turning_response(const SymmetricW<W>& i, const Vec3W<W>& r) {
    // I^-1 cross(r, axis), for the three axes.
    const Vec3W<W> x{fnma(r.y, i.xz, r.z * i.xy), fnma(r.y, i.yz, r.z * i.yy), fnma(r.y, i.zz, r.z * i.yz)};
    const Vec3W<W> y{fnma(r.z, i.xx, r.x * i.xz), fnma(r.z, i.xy, r.x * i.yz), fnma(r.z, i.xz, r.x * i.zz)};
    const Vec3W<W> z{fnma(r.x, i.xy, r.y * i.xx), fnma(r.x, i.yy, r.y * i.xy), fnma(r.x, i.yz, r.y * i.xz)};
    return {fnma(r.y, x.z, r.z * x.y), fnma(r.z, y.x, r.x * y.z), fnma(r.x, z.y, r.y * z.x),
            fnma(r.y, y.z, r.z * y.y), fnma(r.y, z.z, r.z * z.y), fnma(r.z, z.x, r.x * z.z)};
}

// The second column of the rotation matrix.
template <class W>
Vec3W<W> y_axis(const QuatW<W>& q) {
    const W two = splat<W>(2.0f);
    return {two * fnma(q.w, q.z, q.x * q.y), fnma(two, fma(q.z, q.z, q.x * q.x), splat<W>(1.0f)),
            two * fma(q.w, q.x, q.y * q.z)};
}

// The 8-wide version of atan2_approx in math/trig.h, y cannot be negative.
template <class W>
W angle_from(const W& y, const W& x) {
    const W ax = abs(x);
    const W lower = min(y, ax);
    const W upper = max(max(y, ax), splat<W>(tiny));
    const auto shifted = less(upper * splat<W>(0.414213562f), lower);
    const W t = select(shifted, lower - upper, lower) / select(shifted, lower + upper, upper);
    const W z = t * t;
    W series = fma(splat<W>(8.05374449538e-2f), z, splat<W>(-1.38776856032e-1f));
    series = fma(series, z, splat<W>(1.99777106478e-1f));
    series = fma(series, z, splat<W>(-3.33329491539e-1f));
    W angle = fma(series * z, t, t);
    angle = select(shifted, angle + splat<W>(0.25f * pi), angle);
    angle = select(less(ax, y), splat<W>(0.5f * pi) - angle, angle);
    return select(less(x, splat<W>(0.0f)), splat<W>(pi) - angle, angle);
}

// The rotation of B relative to A around Y, [-pi, pi]. The sideways lean is separated.
template <class W>
W twist_angle(const QuatW<W>& a, const QuatW<W>& b) {
    // The y and w of conjugate(a) * b.
    const W y = fnma(a.z, b.x, fnma(a.y, b.w, fma(a.x, b.z, a.w * b.y)));
    const W w = fma(a.z, b.z, fma(a.y, b.y, fma(a.x, b.x, a.w * b.w)));
    const W half = angle_from(abs(y), abs(w));
    const W angle = half + half;
    return select(less(y * w, splat<W>(0.0f)), neg(angle), angle);
}

template <class W>
SphericalAxes<W> find_spherical_axes(const QuatW<W>& frame_a, const QuatW<W>& frame_b) {
    const W one = splat<W>(1.0f);
    const Vec3W<W> a = y_axis(frame_a);
    const Vec3W<W> b = y_axis(frame_b);
    const Vec3W<W> swing = cross(a, b);
    const W sine = sqrt(dot(swing, swing));
    const W cosine = dot(a, b);
    // On a bone leaning sideways the twist is around the middle of the two axes. In the exactly opposite case there is
    // no direction, the divisor is clamped.
    return {swing * (one / max(sine, splat<W>(1e-6f))), (a + b) * (one / max(one + cosine, splat<W>(0.1f))),
            angle_from(sine, cosine), twist_angle(frame_a, frame_b)};
}

template <class W>
HingeAxes<W> find_hinge_axes(const QuatW<W>& frame_a, const QuatW<W>& frame_b) {
    const Mat3W<W> a = matrix_from(frame_a);
    const Vec3W<W> b = y_axis(frame_b);
    return {a.cy, {cross(b, a.cx), cross(b, a.cz)}, {dot(b, a.cx), dot(b, a.cz)}, twist_angle(frame_a, frame_b)};
}

template <class W>
Vec3W<W> total_torque(const JointBatch<W>& batch, const SphericalAxes<W>& axes) {
    return add_scaled(subtract_scaled(batch.angular_impulse, axes.cone, batch.cone_impulse), axes.twist,
                      batch.limit_impulses[0] - batch.limit_impulses[1]);
}
template <class W>
Vec3W<W> total_torque(const JointBatch<W>& batch, const HingeAxes<W>& axes) {
    return add_scaled(add_scaled(axes.align[0] * batch.angular_impulse.x, axes.align[1], batch.angular_impulse.y),
                      axes.axis, batch.angular_impulse.z + (batch.limit_impulses[0] - batch.limit_impulses[1]));
}

// The relative rotation of two bodies. The rows see only this, the total of the impulses passes to the bodies once at
// the end.
template <class W>
struct Turning {
    SymmetricW<W> response; // the sum of the inverse inertias
    Vec3W<W> speed; // of B relative to A
    Vec3W<W> impulse; // to B, the opposite to A

    void push(const Vec3W<W>& change) {
        impulse = impulse + change;
        speed = speed + response * change;
    }
};

// A row that can only push. room is what is left to the limit, speed its rate of change. Returns the change of the
// impulse.
template <bool use_bias, class W>
W push_from_limit(const WideSoftness<W>& soft, const W& room, const W& speed, const W& mass, W& impulse) {
    const W zero = splat<W>(0.0f);
    const W old = impulse;
    // If there is room, it is allowed to close exactly in this substep.
    const W closing_speed = room * soft.inverse_dt;
    W wanted;
    if constexpr (use_bias) {
        const auto open = less(zero, room);
        const W bias = select(open, closing_speed, max(room * soft.bias_rate, splat<W>(-max_limit_speed)));
        const W mass_scale = select(open, splat<W>(1.0f), soft.mass_scale);
        const W impulse_scale = select(open, zero, soft.impulse_scale);
        wanted = fnma(impulse_scale, old, fnma(mass * mass_scale, speed + bias, old));
    } else {
        wanted = fnma(mass, speed + max(closing_speed, zero), old);
    }
    impulse = max(wanted, zero);
    return impulse - old;
}

template <bool use_bias, class W>
void solve_range(JointBatch<W>& batch, const WideSoftness<W>& soft, const Vec3W<W>& axis, const W& angle,
                 Turning<W>& turning) {
    const W response = dot(axis, turning.response * axis);
    const W mass = inverse_or_zero(response);
    const W speed = dot(axis, turning.speed);
    const W up = push_from_limit<use_bias>(soft, angle - batch.lower, speed, mass, batch.limit_impulses[0]);
    const W down = push_from_limit<use_bias>(soft, batch.upper - angle, neg(fma(response, up, speed)), mass,
                                             batch.limit_impulses[1]);
    turning.push(axis * (up - down));
}

template <class W>
void solve_ball_friction(JointBatch<W>& batch, Turning<W>& turning) {
    const Vec3W<W> old = batch.angular_impulse;
    const Vec3W<W> wanted = old - batch.friction_mass * turning.speed;
    const W limit = batch.friction_limit;
    const W square = dot(wanted, wanted);
    const W scale = select(less(limit * limit, square), limit / sqrt(max(square, splat<W>(tiny))), splat<W>(1.0f));
    batch.angular_impulse = wanted * scale;
    turning.push(batch.angular_impulse - old);
}

template <class W>
void solve_hinge_friction(JointBatch<W>& batch, const Vec3W<W>& axis, Turning<W>& turning) {
    const W mass = inverse_or_zero(dot(axis, turning.response * axis));
    const W limit = batch.friction_limit;
    const W old = batch.angular_impulse.z;
    batch.angular_impulse.z = max(min(fnma(mass, dot(axis, turning.speed), old), limit), neg(limit));
    turning.push(axis * (batch.angular_impulse.z - old));
}

template <bool use_bias, class W>
void solve_alignment(JointBatch<W>& batch, [[maybe_unused]] const WideSoftness<W>& soft, const HingeAxes<W>& axes,
                     Turning<W>& turning) {
    const Vec3W<W> turned_0 = turning.response * axes.align[0];
    const Vec3W<W> turned_1 = turning.response * axes.align[1];
    const W k00 = dot(axes.align[0], turned_0);
    const W k01 = dot(axes.align[0], turned_1);
    const W k11 = dot(axes.align[1], turned_1);
    const W scale = inverse_or_zero(fnma(k01, k01, k00 * k11));
    W speed_0 = dot(axes.align[0], turning.speed);
    W speed_1 = dot(axes.align[1], turning.speed);
    if constexpr (use_bias) {
        speed_0 = fma(axes.errors[0], soft.bias_rate, speed_0);
        speed_1 = fma(axes.errors[1], soft.bias_rate, speed_1);
    }
    W removed_0 = fnma(k01, speed_1, k11 * speed_0) * scale;
    W removed_1 = fnma(k01, speed_0, k00 * speed_1) * scale;
    if constexpr (use_bias) {
        removed_0 = fma(batch.angular_impulse.x, soft.impulse_scale, removed_0 * soft.mass_scale);
        removed_1 = fma(batch.angular_impulse.y, soft.impulse_scale, removed_1 * soft.mass_scale);
    }
    batch.angular_impulse.x = batch.angular_impulse.x - removed_0;
    batch.angular_impulse.y = batch.angular_impulse.y - removed_1;
    turning.push(axes.align[0] * neg(removed_0) - axes.align[1] * removed_1);
}

template <class W>
Vec3W<W> total_torque(const JointBatch<W>& batch) {
    return batch.type == JointType::spherical ? total_torque(batch, batch.spherical) : total_torque(batch, batch.hinge);
}

// Everything that depends only on where the bodies are. moved is the change of the offset between the bodies.
template <class W>
void find_pose(JointBatch<W>& batch, const Vec3W<W>& moved, const QuatW<W>& turn_a, const QuatW<W>& turn_b) {
    const QuatW<W> frame_a = turn_a * batch.frame_a;
    const QuatW<W> frame_b = turn_b * batch.frame_b;
    if (batch.type == JointType::spherical) {
        batch.spherical = find_spherical_axes(frame_a, frame_b);
    } else {
        batch.hinge = find_hinge_axes(frame_a, frame_b);
    }
    batch.arm_a = rotate(turn_a, batch.anchor_a);
    batch.arm_b = rotate(turn_b, batch.anchor_b);
    batch.gap = (batch.offset + moved) + (batch.arm_b - batch.arm_a);
    SymmetricW<W> k =
        sum(turning_response(batch.inverse_inertia_a, batch.arm_a), turning_response(batch.inverse_inertia_b, batch.arm_b));
    const W mass_sum = batch.inverse_mass_a + batch.inverse_mass_b;
    k.xx = k.xx + mass_sum;
    k.yy = k.yy + mass_sum;
    k.zz = k.zz + mass_sum;
    batch.point_mass = inverse(k);
}

template <bool use_bias, class W>
void solve_angles(JointBatch<W>& batch, const WideSoftness<W>& soft, Turning<W>& turning) {
    if (batch.type == JointType::spherical) {
        const SphericalAxes<W>& axes = batch.spherical;
        if constexpr (!use_bias) {
            solve_ball_friction(batch, turning);
        }
        solve_range<use_bias>(batch, soft, axes.twist, axes.twist_angle, turning);
        const W mass = inverse_or_zero(dot(axes.cone, turning.response * axes.cone));
        const W closed = push_from_limit<use_bias>(soft, batch.cone - axes.cone_angle, neg(dot(axes.cone, turning.speed)),
                                                   mass, batch.cone_impulse);
        turning.push(axes.cone * neg(closed));
        batch.torque = total_torque(batch, axes);
    } else {
        const HingeAxes<W>& axes = batch.hinge;
        if constexpr (!use_bias) {
            solve_hinge_friction(batch, axes.axis, turning);
        }
        solve_range<use_bias>(batch, soft, axes.axis, axes.angle, turning);
        solve_alignment<use_bias>(batch, soft, axes, turning);
        batch.torque = total_torque(batch, axes);
    }
}

// The connection point last: a joint that opens is more visible than a limit exceeded by a few degrees.
template <bool use_bias, class W>
void solve_point(JointBatch<W>& batch, [[maybe_unused]] const WideSoftness<W>& soft, Motion<W>& a, Motion<W>& b) {
    Vec3W<W> speed = (b.linear + cross(b.angular, batch.arm_b)) - (a.linear + cross(a.angular, batch.arm_a));
    if constexpr (use_bias) {
        const W size = max(sqrt(dot(batch.gap, batch.gap)), splat<W>(tiny));
        speed = add_scaled(speed, batch.gap, min(soft.bias_rate, splat<W>(max_point_speed) / size));
    }
    Vec3W<W> removed = batch.point_mass * speed;
    if constexpr (use_bias) {
        removed = add_scaled(removed * soft.mass_scale, batch.impulse, soft.impulse_scale);
    }
    batch.impulse = batch.impulse - removed;
    a.linear = add_scaled(a.linear, removed, batch.inverse_mass_a);
    a.angular = a.angular + batch.inverse_inertia_a * cross(batch.arm_a, removed);
    b.linear = subtract_scaled(b.linear, removed, batch.inverse_mass_b);
    b.angular = b.angular - batch.inverse_inertia_b * cross(batch.arm_b, removed);
}

template <bool use_bias, class W>
WIMBLE_FLATTEN void solve_batches(const JointSources& sources, JointBatch<W>* batches, SolverBody* bodies, u32 begin,
                                  u32 end) {
    const W zero = splat<W>(0.0f);
    const WideSoftness<W> soft{splat<W>(sources.softness.bias_rate), splat<W>(sources.softness.mass_scale),
                               splat<W>(sources.softness.impulse_scale), splat<W>(1.0f / sources.dt)};
    for (u32 i = begin; i < end; ++i) {
        JointBatch<W>& batch = batches[i];
        Motion<W> a = load_motion<W>(bodies, batch.body_a);
        Motion<W> b = load_motion<W>(bodies, batch.body_b);
        if constexpr (!use_bias) {
            const Drift<W> drift_a = load_drift<W>(bodies, batch.body_a);
            const Drift<W> drift_b = load_drift<W>(bodies, batch.body_b);
            const Vec3W<W> arm_a = batch.arm_a;
            const Vec3W<W> arm_b = batch.arm_b;
            find_pose(batch, drift_b.position - drift_a.position, drift_a.rotation, drift_b.rotation);
            const Vec3W<W> turned = total_torque(batch) - batch.torque;
            batch.lag_a = cross(batch.arm_a - arm_a, batch.impulse) + turned;
            batch.lag_b = cross(batch.arm_b - arm_b, batch.impulse) + turned;
        } else {
            a.angular = a.angular - batch.inverse_inertia_a * batch.lag_a;
            b.angular = b.angular + batch.inverse_inertia_b * batch.lag_b;
        }

        Turning<W> turning{sum(batch.inverse_inertia_a, batch.inverse_inertia_b), b.angular - a.angular,
                           {zero, zero, zero}};
        solve_angles<use_bias>(batch, soft, turning);
        a.angular = a.angular - batch.inverse_inertia_a * turning.impulse;
        b.angular = b.angular + batch.inverse_inertia_b * turning.impulse;
        solve_point<use_bias>(batch, soft, a, b);

        store_motion(bodies, batch.body_a, batch.writes_a, a);
        store_motion(bodies, batch.body_b, batch.writes_b, b);
    }
}

template <class W>
QuatW<W> load_rotation(const BodyRecord* const (&records)[8]) {
    W rows[8];
    load_rows(rows, [&](u32 lane) { return as_floats(*records[lane]) + 4; });
    return {rows[2], rows[3], rows[4], rows[5]};
}

} // namespace

template <class W>
WIMBLE_FLATTEN void prepare_joints(const JointSources& sources, const JointSet& joints, JointBatch<W>* batches,
                                   u32 begin, u32 end) {
    const W zero = splat<W>(0.0f);
    for (u32 i = begin; i < end; ++i) {
        const JointGroup& group = joints.group(i);
        JointBatch<W>& batch = batches[i];
        batch.type = group.type;
        const Joint* lanes[8];
        const BodyRecord* records_a[8];
        const BodyRecord* records_b[8];
        alignas(simd_alignment) f32 offsets[3][8];
        alignas(simd_alignment) f32 cones[8];
        alignas(simd_alignment) f32 frictions[8];
        for (u32 lane = 0; lane < 8; ++lane) {
            if (lane < group.count) {
                const Joint& joint = joints.joint(joints.order()[group.first + lane]);
                lanes[lane] = &joint;
                records_a[lane] = &sources.records[joint.body_a];
                records_b[lane] = &sources.records[joint.body_b];
                batch.body_a[lane] = sources.solver_index[joint.body_a];
                batch.body_b[lane] = sources.solver_index[joint.body_b];
            } else {
                lanes[lane] = &empty_joint;
                records_a[lane] = &idle_record;
                records_b[lane] = &idle_record;
                batch.body_a[lane] = 0;
                batch.body_b[lane] = 0;
            }
            const Vec3 offset = to_vec3(records_b[lane]->position - records_a[lane]->position);
            offsets[0][lane] = offset.x;
            offsets[1][lane] = offset.y;
            offsets[2][lane] = offset.z;
            cones[lane] = lanes[lane]->cone;
            frictions[lane] = lanes[lane]->friction_torque * sources.dt;
        }
        W anchors[8];
        load_rows(anchors, [&](u32 lane) { return as_floats(*lanes[lane]); });
        W frames[8];
        load_rows(frames, [&](u32 lane) { return as_floats(*lanes[lane]) + 8; });
        W impulses[8];
        load_rows(impulses, [&](u32 lane) { return as_floats(*lanes[lane]) + 16; });

        load_inertia(sources.inertias, batch.body_a, batch.inverse_mass_a, batch.inverse_inertia_a);
        load_inertia(sources.inertias, batch.body_b, batch.inverse_mass_b, batch.inverse_inertia_b);
        batch.writes_a = static_cast<u8>(bits(less(zero, batch.inverse_mass_a)));
        batch.writes_b = static_cast<u8>(bits(less(zero, batch.inverse_mass_b)));

        const QuatW<W> turn_a = load_rotation<W>(records_a);
        const QuatW<W> turn_b = load_rotation<W>(records_b);
        batch.offset = {load_aligned<W>(offsets[0]), load_aligned<W>(offsets[1]), load_aligned<W>(offsets[2])};
        batch.anchor_a = rotate(turn_a, Vec3W<W>{anchors[0], anchors[1], anchors[2]});
        batch.anchor_b = rotate(turn_b, Vec3W<W>{anchors[4], anchors[5], anchors[6]});
        batch.frame_a = turn_a * QuatW<W>{frames[0], frames[1], frames[2], frames[3]};
        batch.frame_b = turn_b * QuatW<W>{frames[4], frames[5], frames[6], frames[7]};
        batch.lower = anchors[3];
        batch.upper = anchors[7];
        batch.cone = load_aligned<W>(cones);
        batch.friction_limit = load_aligned<W>(frictions);

        batch.impulse = {impulses[0], impulses[1], impulses[2]};
        batch.angular_impulse = {impulses[3], impulses[4], impulses[5]};
        batch.cone_impulse = impulses[6];
        batch.limit_impulses[0] = max(impulses[7], zero);
        batch.limit_impulses[1] = max(neg(impulses[7]), zero);
        const QuatW<W> unturned{zero, zero, zero, splat<W>(1.0f)};
        find_pose(batch, {zero, zero, zero}, unturned, unturned);
        if (batch.type == JointType::spherical) {
            batch.friction_mass = inverse(sum(batch.inverse_inertia_a, batch.inverse_inertia_b));
        }
        batch.torque = total_torque(batch);
        batch.lag_a = {zero, zero, zero};
        batch.lag_b = {zero, zero, zero};
    }
}

template <class W>
WIMBLE_FLATTEN void warm_start_joints(const JointBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end) {
    for (u32 i = begin; i < end; ++i) {
        const JointBatch<W>& batch = batches[i];
        Motion<W> a = load_motion<W>(bodies, batch.body_a);
        Motion<W> b = load_motion<W>(bodies, batch.body_b);
        a.linear = subtract_scaled(a.linear, batch.impulse, batch.inverse_mass_a);
        a.angular = a.angular - batch.inverse_inertia_a * (cross(batch.arm_a, batch.impulse) + batch.torque);
        b.linear = add_scaled(b.linear, batch.impulse, batch.inverse_mass_b);
        b.angular = b.angular + batch.inverse_inertia_b * (cross(batch.arm_b, batch.impulse) + batch.torque);
        store_motion(bodies, batch.body_a, batch.writes_a, a);
        store_motion(bodies, batch.body_b, batch.writes_b, b);
    }
}

template <class W>
void solve_joints(const JointSources& sources, JointBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end,
                  bool use_bias) {
    if (use_bias) {
        solve_batches<true>(sources, batches, bodies, begin, end);
    } else {
        solve_batches<false>(sources, batches, bodies, begin, end);
    }
}

template <class W>
void store_joint_impulses(JointSet& joints, const JointBatch<W>* batches, u32 begin, u32 end) {
    for (u32 i = begin; i < end; ++i) {
        const JointBatch<W>& batch = batches[i];
        W rows[8] = {batch.impulse.x,         batch.impulse.y,         batch.impulse.z,
                     batch.angular_impulse.x, batch.angular_impulse.y, batch.angular_impulse.z,
                     batch.cone_impulse,      batch.limit_impulses[0] - batch.limit_impulses[1]};
        transpose8x8(rows);
        const JointGroup& group = joints.group(i);
        for (u32 lane = 0; lane < group.count; ++lane) {
            store(joints.joint(joints.order()[group.first + lane]).impulses, rows[lane]);
        }
    }
}

template void prepare_joints<f32x8>(const JointSources&, const JointSet&, JointBatch<f32x8>*, u32, u32);
template void prepare_joints<f32x8_ref>(const JointSources&, const JointSet&, JointBatch<f32x8_ref>*, u32, u32);
template void warm_start_joints<f32x8>(const JointBatch<f32x8>*, SolverBody*, u32, u32);
template void warm_start_joints<f32x8_ref>(const JointBatch<f32x8_ref>*, SolverBody*, u32, u32);
template void solve_joints<f32x8>(const JointSources&, JointBatch<f32x8>*, SolverBody*, u32, u32, bool);
template void solve_joints<f32x8_ref>(const JointSources&, JointBatch<f32x8_ref>*, SolverBody*, u32, u32, bool);
template void store_joint_impulses<f32x8>(JointSet&, const JointBatch<f32x8>*, u32, u32);
template void store_joint_impulses<f32x8_ref>(JointSet&, const JointBatch<f32x8_ref>*, u32, u32);

} // namespace wimble::physics
