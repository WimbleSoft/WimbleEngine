#include "wimble/physics/solver_body.h"

#include "wimble/math/mat3.h"
#include "wimble/physics/lanes.h"

#include <bit>
#include <cstddef>

namespace wimble::physics {

namespace {

constexpr f32 max_speed = 400.0f;
constexpr f32 max_substep_angle = 0.785398163f; // 45 derece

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

// w x Iw torku açık adımla enerji üretirdi. Denklem alt adımın sonundaki hızla yazılır, tek Newton turu çözülür.
// Hesap, adımın başındaki eksenlerde: eylemsizlik orada sabittir.
void apply_gyroscopic_torque(SolverBody& body, const WorldInertia& inertia, f32 dt) {
    const f32(&i)[6] = inertia.value;
    const Mat3 tensor{{i[0], i[3], i[4]}, {i[3], i[1], i[5]}, {i[4], i[5], i[2]}};
    const Vec3 spin = rotate(conjugate(body.delta_rotation), body.angular_velocity);
    const Vec3 momentum = tensor * spin;
    const Vec3 error = cross(spin, momentum) * dt;
    const Vec3 cx = tensor.cx + (cross(spin, tensor.cx) - cross(momentum, {1.0f, 0.0f, 0.0f})) * dt;
    const Vec3 cy = tensor.cy + (cross(spin, tensor.cy) - cross(momentum, {0.0f, 1.0f, 0.0f})) * dt;
    const Vec3 cz = tensor.cz + (cross(spin, tensor.cz) - cross(momentum, {0.0f, 0.0f, 1.0f})) * dt;

    const Vec3 yz = cross(cy, cz);
    const f32 determinant = dot(cx, yz);
    if (!(determinant > 0.0f)) {
        return;
    }
    const Vec3 change =
        Vec3{dot(error, yz), dot(cx, cross(error, cz)), dot(cx, cross(cy, error))} * (1.0f / determinant);
    body.angular_velocity = rotate(body.delta_rotation, spin - change);
}

} // namespace

template <class W>
void begin_bodies(const SolverBodies& bodies, u32 begin, u32 end) {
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
        for (; gyroscopic != 0; gyroscopic &= gyroscopic - 1) {
            const u32 lane = static_cast<u32>(std::countr_zero(gyroscopic));
            const f32(&v)[6] = inertias[lane].inverse_inertia;
            const Mat3 tensor = inverse_symmetric({{v[0], v[3], v[4]}, {v[3], v[1], v[5]}, {v[4], v[5], v[2]}});
            bodies.gyroscopic_inertias[first + lane] = {
                {tensor.cx.x, tensor.cy.y, tensor.cz.z, tensor.cy.x, tensor.cz.x, tensor.cz.y}};
        }
    }
}

template <class W>
void integrate_velocities(const SolverBodies& bodies, u32 begin, u32 end) {
    const W dt = splat<W>(bodies.dt);
    for (u32 group = begin; group < end; ++group) {
        SolverBody* const targets = bodies.solver_bodies + 1 + group * 8;
        for (u32 lanes = bodies.gyroscopic_lanes[group]; lanes != 0; lanes &= lanes - 1) {
            const u32 lane = static_cast<u32>(std::countr_zero(lanes));
            apply_gyroscopic_torque(targets[lane], bodies.gyroscopic_inertias[group * 8 + lane], bodies.dt);
        }

        const auto address = [&](u32 lane) { return as_floats(targets[lane]); };
        W rows[8];
        load_rows(rows, address);
        Vec3W<W> velocity{rows[0], fnma(rows[6], dt, rows[1]), rows[2]};
        Vec3W<W> angular_velocity{rows[3], rows[4], rows[5]};
        limit_length(velocity, max_speed);
        limit_length(angular_velocity, max_substep_angle / bodies.dt);
        W result[8] = {velocity.x,         velocity.y,         velocity.z, angular_velocity.x,
                       angular_velocity.y, angular_velocity.z, rows[6],    rows[7]};
        store_rows(result, address);
    }
}

template <class W>
void integrate_positions(const SolverBodies& bodies, u32 begin, u32 end) {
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

        // math/quat.h'deki integrate'in sekizlisi: q += (w * dt / 2) * q, sonra birim uzunluk.
        const W x = motion[3] * half_dt;
        const W y = motion[4] * half_dt;
        const W z = motion[5] * half_dt;
        const QuatW<W> q{delta[4], delta[5], delta[6], delta[7]};
        const W next_x = fnma(z, q.y, fma(y, q.z, fma(x, q.w, q.x)));
        const W next_y = fnma(x, q.z, fma(z, q.x, fma(y, q.w, q.y)));
        const W next_z = fnma(y, q.x, fma(x, q.y, fma(z, q.w, q.z)));
        const W next_w = fnma(z, q.z, fnma(y, q.y, fnma(x, q.x, q.w)));
        const W square = fma(next_w, next_w, fma(next_z, next_z, fma(next_y, next_y, next_x * next_x)));
        const W scale = one / sqrt(square);

        W result[8] = {fma(motion[0], dt, delta[0]),
                       fma(motion[1], dt, delta[1]),
                       fma(motion[2], dt, delta[2]),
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
template void integrate_velocities<f32x8>(const SolverBodies&, u32, u32);
template void integrate_velocities<f32x8_ref>(const SolverBodies&, u32, u32);
template void integrate_positions<f32x8>(const SolverBodies&, u32, u32);
template void integrate_positions<f32x8_ref>(const SolverBodies&, u32, u32);

} // namespace wimble::physics
