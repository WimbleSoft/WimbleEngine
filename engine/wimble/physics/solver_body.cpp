#include "wimble/physics/solver_body.h"

#include "wimble/math/mat3.h"
#include "wimble/physics/lanes.h"

#include <bit>
#include <cstddef>

namespace wimble::physics {

namespace {

constexpr f32 max_speed = 400.0f;
constexpr f32 max_substep_angle = 0.785398163f; // 45 degrees

static_assert(offsetof(BodyRecord, rotation) == 6 * sizeof(f32));
static_assert(offsetof(BodyRecord, velocity) == 10 * sizeof(f32));
static_assert(offsetof(SolverBody, delta_position) == 8 * sizeof(f32));
static_assert(offsetof(SolverBody, delta_rotation) == 12 * sizeof(f32));

constexpr BodyRecord idle_record{{0.0, 0.0, 0.0}, {0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
constexpr Body idle_body{};

template <class W>
void limit_length(Vec3W<W>& v, f32 limit) {
    const W square = dot(v, v);
    const W limit_square = splat<W>(limit * limit);
    const auto over = less(limit_square, square);
    if (any(over)) {
        const W one = splat<W>(1.0f);
        v = v * select(over, splat<W>(limit) / sqrt(max(square, limit_square)), one);
    }
}

// The w x Iw torque would create energy with an explicit step. The equation is written with the velocity at the end of
// the substep and solved with one Newton round. The math is in the axes at the start of the step: the inertia is
// constant there. A lane with zero inertia does not change.
template <class W>
void apply_gyroscopic_torque(Vec3W<W>& angular_velocity, const QuatW<W>& delta_rotation, const WorldInertia& inertia,
                             const W& dt) {
    const f32(&i)[6][8] = inertia.value;
    const SymmetricW<W> tensor{load_aligned<W>(i[0]), load_aligned<W>(i[1]), load_aligned<W>(i[2]),
                               load_aligned<W>(i[3]), load_aligned<W>(i[4]), load_aligned<W>(i[5])};
    const W zero = splat<W>(0.0f);
    const Mat3W<W> turn = matrix_from(delta_rotation);
    const Vec3W<W> spin{dot(turn.cx, angular_velocity), dot(turn.cy, angular_velocity), dot(turn.cz, angular_velocity)};
    const Vec3W<W> momentum = tensor * spin;
    const Vec3W<W> error = cross(spin, momentum) * dt;
    // For column c, c + (spin x c - momentum x axis) dt.
    const auto column = [&](const Vec3W<W>& c, const Vec3W<W>& momentum_x_axis) -> Vec3W<W> {
        return add_scaled(c, cross(spin, c) - momentum_x_axis, dt);
    };
    const Vec3W<W> cx = column({tensor.xx, tensor.xy, tensor.xz}, {zero, momentum.z, neg(momentum.y)});
    const Vec3W<W> cy = column({tensor.xy, tensor.yy, tensor.yz}, {neg(momentum.z), zero, momentum.x});
    const Vec3W<W> cz = column({tensor.xz, tensor.yz, tensor.zz}, {momentum.y, neg(momentum.x), zero});

    const Vec3W<W> yz = cross(cy, cz);
    const W determinant = dot(cx, yz);
    const auto solvable = less(zero, determinant);
    const W scale = splat<W>(1.0f) / select(solvable, determinant, splat<W>(1.0f));
    const Vec3W<W> change = Vec3W<W>{dot(error, yz), dot(cx, cross(error, cz)), dot(cx, cross(cy, error))} * scale;
    const Vec3W<W> result = turn * (spin - change);
    angular_velocity = {select(solvable, result.x, angular_velocity.x), select(solvable, result.y, angular_velocity.y),
                        select(solvable, result.z, angular_velocity.z)};
}

} // namespace

template <class W>
WIMBLE_FLATTEN void begin_bodies(const SolverBodies& bodies, u32 begin, u32 end) {
    alignas(simd_alignment) static constexpr f32 no_motion[8] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    const W zero = splat<W>(0.0f);
    for (u32 group = begin; group < end; ++group) {
        const u32 first = group * 8;
        const BodyRecord* records[8];
        const Body* sources[8];
        u32 gyroscopic = 0;
        for (u32 lane = 0; lane < 8; ++lane) {
            const bool used = first + lane < bodies.awake_count;
            const u32 index = used ? bodies.awake[first + lane] : 0;
            records[lane] = used ? &bodies.records[index] : &idle_record;
            sources[lane] = used ? &bodies.bodies[index] : &idle_body;
            gyroscopic |= (sources[lane]->gyroscopic ? 1u : 0u) << lane;
        }

        W pose[8];
        load_rows(pose, [&](u32 lane) { return as_floats(*records[lane]) + 4; });
        W velocity[8];
        load_rows(velocity, [&](u32 lane) { return as_floats(*records[lane]) + 8; });
        W mass[8];
        load_rows(mass, [&](u32 lane) { return as_floats(*sources[lane]); });

        // R I R^T
        const Mat3W<W> turn = matrix_from(QuatW<W>{pose[2], pose[3], pose[4], pose[5]});
        const Mat3W<W> turned{turn * Vec3W<W>{mass[1], mass[4], mass[5]}, turn * Vec3W<W>{mass[4], mass[2], mass[6]},
                              turn * Vec3W<W>{mass[5], mass[6], mass[3]}};
        const Vec3W<W> turned_x{turned.cx.x, turned.cy.x, turned.cz.x};
        const Vec3W<W> turned_y{turned.cx.y, turned.cy.y, turned.cz.y};
        const Vec3W<W> turned_z{turned.cx.z, turned.cy.z, turned.cz.z};
        const Vec3W<W> turn_x{turn.cx.x, turn.cy.x, turn.cz.x};
        const Vec3W<W> turn_y{turn.cx.y, turn.cy.y, turn.cz.y};
        const Vec3W<W> turn_z{turn.cx.z, turn.cy.z, turn.cz.z};
        W inertia[8] = {mass[0],
                        dot(turned_x, turn_x),
                        dot(turned_y, turn_y),
                        dot(turned_z, turn_z),
                        dot(turned_x, turn_y),
                        dot(turned_x, turn_z),
                        dot(turned_y, turn_z),
                        zero};
        BodyInertia* const inertias = bodies.inertias + 1 + first;
        store_rows(inertia, [&](u32 lane) { return as_floats(inertias[lane]); });

        SolverBody* const targets = bodies.solver_bodies + 1 + first;
        W motion[8] = {velocity[2],
                       velocity[3],
                       velocity[4],
                       velocity[5],
                       velocity[6],
                       velocity[7],
                       select(less(zero, mass[0]), splat<W>(bodies.gravity), zero),
                       zero};
        store_rows(motion, [&](u32 lane) { return as_floats(targets[lane]); });
        const W still = load_aligned<W>(no_motion);
        for (u32 lane = 0; lane < 8; ++lane) {
            store(as_floats(targets[lane]) + 8, still);
        }

        bodies.gyroscopic_lanes[group] = static_cast<u8>(gyroscopic);
        if (gyroscopic != 0) {
            bodies.gyroscopic_inertias[group] = {};
        }
        for (; gyroscopic != 0; gyroscopic &= gyroscopic - 1) {
            const u32 lane = static_cast<u32>(std::countr_zero(gyroscopic));
            const f32(&v)[6] = inertias[lane].inverse_inertia;
            const Mat3 tensor = inverse_symmetric({{v[0], v[3], v[4]}, {v[3], v[1], v[5]}, {v[4], v[5], v[2]}});
            const f32 values[6] = {tensor.cx.x, tensor.cy.y, tensor.cz.z, tensor.cy.x, tensor.cz.x, tensor.cz.y};
            for (u32 k = 0; k < 6; ++k) {
                bodies.gyroscopic_inertias[group].value[k][lane] = values[k];
            }
        }
    }
}

// This is also the warm start of every substep but the first. What the constraints changed in the velocity of the body
// during the last substep is the effect of all their impulses together, so it is added once here instead of once per
// contact and joint.
template <class W>
WIMBLE_FLATTEN void integrate_velocities(const SolverBodies& bodies, u32 begin, u32 end, bool first_substep) {
    const W dt = splat<W>(bodies.dt);
    for (u32 group = begin; group < end; ++group) {
        SolverBody* const targets = bodies.solver_bodies + 1 + group * 8;
        const auto address = [&](u32 lane) { return as_floats(targets[lane]); };
        W rows[8];
        load_rows(rows, address);
        UnpushedMotion* const unpushed = bodies.unpushed + 1 + group * 8;
        const auto unpushed_address = [&](u32 lane) { return unpushed[lane].value; };
        W pushed[6];
        if (first_substep) {
            for (W& part : pushed) {
                part = splat<W>(0.0f);
            }
        } else {
            W before[8];
            load_rows(before, unpushed_address);
            for (u32 i = 0; i < 6; ++i) {
                pushed[i] = rows[i] - before[i];
            }
        }
        Vec3W<W> velocity{rows[0], fnma(rows[6], dt, rows[1]), rows[2]};
        Vec3W<W> angular_velocity{rows[3], rows[4], rows[5]};
        if (bodies.gyroscopic_lanes[group] != 0) {
            W delta[8];
            load_rows(delta, [&](u32 lane) { return as_floats(targets[lane]) + 8; });
            apply_gyroscopic_torque(angular_velocity, {delta[4], delta[5], delta[6], delta[7]},
                                    bodies.gyroscopic_inertias[group], dt);
        }
        limit_length(velocity, max_speed);
        limit_length(angular_velocity, max_substep_angle / bodies.dt);
        W result[8] = {velocity.x,         velocity.y,         velocity.z, angular_velocity.x,
                       angular_velocity.y, angular_velocity.z, rows[6],    rows[7]};
        W start[8];
        for (u32 i = 0; i < 8; ++i) {
            start[i] = i < 6 ? result[i] + pushed[i] : result[i];
        }
        store_rows(result, unpushed_address); // transposes
        store_rows(start, address);
    }
}

template <class W>
WIMBLE_FLATTEN void integrate_positions(const SolverBodies& bodies, u32 begin, u32 end) {
    const W dt = splat<W>(bodies.dt);
    const W half_dt = splat<W>(0.5f * bodies.dt);
    const W one = splat<W>(1.0f);
    for (u32 group = begin; group < end; ++group) {
        SolverBody* const targets = bodies.solver_bodies + 1 + group * 8;
        W motion[8];
        load_rows(motion, [&](u32 lane) { return as_floats(targets[lane]); });
        const auto address = [&](u32 lane) { return as_floats(targets[lane]) + 8; };
        W delta[8];
        load_rows(delta, address);
        // The constraints can push the velocity above the limit in the integration: a pile flying apart would go
        // kilometers in a step.
        Vec3W<W> velocity{motion[0], motion[1], motion[2]};
        Vec3W<W> angular_velocity{motion[3], motion[4], motion[5]};
        limit_length(velocity, max_speed);
        limit_length(angular_velocity, max_substep_angle / bodies.dt);

        // The 8-wide version of integrate in math/quat.h: q += (w * dt / 2) * q, then unit length.
        const W x = angular_velocity.x * half_dt;
        const W y = angular_velocity.y * half_dt;
        const W z = angular_velocity.z * half_dt;
        const QuatW<W> q{delta[4], delta[5], delta[6], delta[7]};
        const W next_x = fnma(z, q.y, fma(y, q.z, fma(x, q.w, q.x)));
        const W next_y = fnma(x, q.z, fma(z, q.x, fma(y, q.w, q.y)));
        const W next_z = fnma(y, q.x, fma(x, q.y, fma(z, q.w, q.z)));
        const W next_w = fnma(z, q.z, fnma(y, q.y, fnma(x, q.x, q.w)));
        const W square = fma(next_w, next_w, fma(next_z, next_z, fma(next_y, next_y, next_x * next_x)));
        const W scale = one / sqrt(square);

        W result[8] = {fma(velocity.x, dt, delta[0]),
                       fma(velocity.y, dt, delta[1]),
                       fma(velocity.z, dt, delta[2]),
                       delta[3],
                       next_x * scale,
                       next_y * scale,
                       next_z * scale,
                       next_w * scale};
        store_rows(result, address);
    }
}

template void begin_bodies<f32x8>(const SolverBodies&, u32, u32);
template void begin_bodies<f32x8_ref>(const SolverBodies&, u32, u32);
template void integrate_velocities<f32x8>(const SolverBodies&, u32, u32, bool);
template void integrate_velocities<f32x8_ref>(const SolverBodies&, u32, u32, bool);
template void integrate_positions<f32x8>(const SolverBodies&, u32, u32);
template void integrate_positions<f32x8_ref>(const SolverBodies&, u32, u32);

} // namespace wimble::physics
