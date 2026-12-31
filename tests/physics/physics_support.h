#pragma once

#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <random>

namespace wimble::test {

inline constexpr Quat no_rotation{0.0f, 0.0f, 0.0f, 1.0f};

// [-1, 1)
inline f32 random_signed(std::mt19937& random) {
    return static_cast<f32>(random() >> 8) * 0x1p-23f - 1.0f;
}

inline f32 random_between(std::mt19937& random, f32 lower, f32 upper) {
    return lower + (upper - lower) * 0.5f * (random_signed(random) + 1.0f);
}

inline Vec3 random_vec3(std::mt19937& random) {
    const f32 x = random_signed(random);
    const f32 y = random_signed(random);
    const f32 z = random_signed(random);
    return {x, y, z};
}

inline Quat random_rotation(std::mt19937& random) {
    for (;;) {
        const Vec3 v = random_vec3(random);
        const Quat q{v.x, v.y, v.z, random_signed(random)};
        if (length(q) > 0.1f) {
            return normalize(q);
        }
    }
}

// axis must be unit.
inline Quat rotation_about(const Vec3& axis, f32 radians) {
    const Vec3 v = axis * std::sin(0.5f * radians);
    return {v.x, v.y, v.z, std::cos(0.5f * radians)};
}

// A body with a single shape. hull must outlive the body.
inline physics::BodyId add_body(physics::World& world, const physics::Hull& hull, physics::BodyType type,
                                const DVec3& position, const Quat& rotation = no_rotation, const Vec3& velocity = {},
                                const Vec3& angular_velocity = {}) {
    physics::ShapeDesc shape;
    shape.hull = &hull;
    physics::BodyDesc body;
    body.type = type;
    body.position = position;
    body.rotation = rotation;
    body.velocity = velocity;
    body.angular_velocity = angular_velocity;
    body.shapes = &shape;
    body.shape_count = 1;
    return world.create_body(body);
}

// A sphere if half_height is 0, otherwise a capsule on its own Y axis. The origin is the middle of the shape.
inline physics::BodyId add_round(physics::World& world, f32 radius, f32 half_height, physics::BodyType type,
                                 const DVec3& position, const Quat& rotation = no_rotation, const Vec3& velocity = {},
                                 const Vec3& angular_velocity = {}) {
    physics::ShapeDesc shape;
    shape.type = half_height > 0.0f ? physics::ShapeType::capsule : physics::ShapeType::sphere;
    shape.radius = radius;
    shape.half_height = half_height;
    physics::BodyDesc body;
    body.type = type;
    body.position = position;
    body.rotation = rotation;
    body.velocity = velocity;
    body.angular_velocity = angular_velocity;
    body.shapes = &shape;
    body.shape_count = 1;
    return world.create_body(body);
}

inline physics::WorldDesc small_world() {
    physics::WorldDesc desc;
    desc.max_bodies = 1024;
    desc.max_awake = 1024;
    desc.max_shapes = 2048;
    desc.max_pairs = 16384;
    desc.max_manifolds = 16384;
    desc.max_joints = 1024;
    desc.allow_sleep = false; // sleep's own tests turn it on
    return desc;
}

} // namespace wimble::test
