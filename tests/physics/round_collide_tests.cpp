#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/physics/collide_round.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/world.h"

#include <algorithm>
#include <cmath>
#include <random>

using namespace wimble;
using namespace wimble::physics;

namespace {

Shape round_shape(f32 radius, f32 half_height) {
    Shape shape{};
    shape.type = half_height > 0.0f ? ShapeType::capsule : ShapeType::sphere;
    shape.round = {radius, half_height};
    return shape;
}

Shape hull_shape(const Hull& hull) {
    Shape shape{};
    shape.type = ShapeType::hull;
    shape.hull = &hull;
    return shape;
}

// The distance of the shape's extreme point along the normal, in 64 bits. It shares nothing with the engine's contact
// code.
struct Wide {
    f64 x;
    f64 y;
    f64 z;
};
f64 reach(const Shape& shape, const Quat& rotation, const Vec3& position, const Wide& normal) {
    const auto along = [&](const Vec3& point) {
        const Vec3 placed = rotate(rotation, point) + position;
        return normal.x * placed.x + normal.y * placed.y + normal.z * placed.z;
    };
    if (shape.type != ShapeType::hull) {
        const f32 half = shape.round.half_height;
        return std::max(along({0.0f, half, 0.0f}), along({0.0f, -half, 0.0f})) + static_cast<f64>(shape.round.radius);
    }
    f64 farthest = -1e30;
    for (u32 i = 0; i < shape.hull->vertex_count; ++i) {
        farthest = std::max(farthest, along(get_lane(shape.hull->vertices, i)));
    }
    return farthest;
}

// normal is from A to B. The largest over all directions is the true distance, or minus the depth if they overlap.
f64 separation_along(const Shape& a, const Shape& b, const Quat& rotation, const Vec3& position, const Wide& normal) {
    return -reach(b, rotation, position, {-normal.x, -normal.y, -normal.z}) -
           reach(a, test::no_rotation, {0.0f, 0.0f, 0.0f}, normal);
}

// Spreads directions over the sphere and searches around the best, narrowing down. What it finds never exceeds the true
// value.
f64 sampled_separation(const Shape& a, const Shape& b, const Quat& rotation, const Vec3& position,
                       std::mt19937& random) {
    const auto unit = [](f64 x, f64 y, f64 z) {
        const f64 size = std::sqrt(x * x + y * y + z * z);
        return size > 1e-9 ? Wide{x / size, y / size, z / size} : Wide{1.0, 0.0, 0.0};
    };
    Wide best_normal{1.0, 0.0, 0.0};
    f64 best = -1e30;
    const auto try_normal = [&](const Wide& normal) {
        const f64 separation = separation_along(a, b, rotation, position, normal);
        if (separation > best) {
            best = separation;
            best_normal = normal;
        }
    };
    for (u32 i = 0; i < 400; ++i) {
        const Vec3 v = test::random_vec3(random);
        try_normal(unit(v.x, v.y, v.z));
    }
    for (f64 size = 0.3; size > 1e-4; size *= 0.6) {
        for (u32 i = 0; i < 12; ++i) {
            const Vec3 v = test::random_vec3(random);
            try_normal(unit(best_normal.x + size * v.x, best_normal.y + size * v.y, best_normal.z + size * v.z));
        }
    }
    return best;
}

// The true distance between the axis of the round shape and the other shape (its axis if round, itself if a box). The
// distance is convex along the axis, it is found by narrowing the range. extents are the half sizes of the box.
f64 core_distance(const Shape& a, const Shape& b, const Quat& rotation, const Vec3& position, const Vec3& extents) {
    const bool a_is_box = a.type == ShapeType::hull;
    const bool b_is_box = b.type == ShapeType::hull;
    const Quat to_b{-rotation.x, -rotation.y, -rotation.z, rotation.w};
    const f64 half = static_cast<f64>(b_is_box ? a.round.half_height : b.round.half_height);
    const f64 other_half = a_is_box || b_is_box ? 0.0 : static_cast<f64>(a.round.half_height);
    const Vec3 center = b_is_box ? -rotate(to_b, position) : position;
    const Vec3 axis = rotate(b_is_box ? to_b : rotation, {0.0f, 1.0f, 0.0f});
    const auto outside = [](f64 value, f64 limit) { return std::max(std::abs(value) - limit, 0.0); };
    const auto distance = [&](f64 t) {
        const Wide point{center.x + t * axis.x, center.y + t * axis.y, center.z + t * axis.z};
        const bool is_box = a_is_box || b_is_box;
        const f64 x = is_box ? outside(point.x, extents.x) : point.x;
        const f64 y = outside(point.y, is_box ? static_cast<f64>(extents.y) : other_half);
        const f64 z = is_box ? outside(point.z, extents.z) : point.z;
        return std::sqrt(x * x + y * y + z * z);
    };
    f64 lower = -half;
    f64 upper = half;
    for (u32 i = 0; i < 60; ++i) {
        const f64 third = (upper - lower) / 3.0;
        if (distance(lower + third) <= distance(upper - third)) {
            upper -= third;
        } else {
            lower += third;
        }
    }
    return distance(0.5 * (lower + upper));
}

struct PairCounts {
    u32 deep = 0; // the axes, or an axis and a hull, overlap
    u32 touching = 0;
    u32 apart = 0;
};

void require_matches(const Shape& a, const Shape& b, const Vec3& extents, std::mt19937& random, PairCounts& counts) {
    const Quat rotation = test::random_rotation(random);
    const Vec3 position = test::random_vec3(random) * 0.6f;
    const HullContact contact = collide_round_shapes(a, b, rotation, position);
    const f64 separation = static_cast<f64>(contact.separation);
    const f64 cores = core_distance(a, b, rotation, position, extents);
    const f64 radii = (a.type == ShapeType::hull ? 0.0 : static_cast<f64>(a.round.radius)) +
                      (b.type == ShapeType::hull ? 0.0 : static_cast<f64>(b.round.radius));
    constexpr f64 tolerance = 0.001;
    if (contact.separation > contact_margin) {
        // For a distant pair it stops early: what it gives does not exceed the true distance.
        REQUIRE_EQ(contact.point_count, 0u);
        REQUIRE_LE(separation, cores - radii + tolerance);
        ++counts.apart;
        return;
    }
    // The normal really provides the given distance.
    const Vec3& n = contact.normal;
    REQUIRE_LE(std::abs(length(n) - 1.0f), 1e-4f);
    REQUIRE_LE(std::abs(separation_along(a, b, rotation, position, {n.x, n.y, n.z}) - separation), tolerance);
    if (cores > tolerance) {
        REQUIRE_LE(std::abs(cores - radii - separation), tolerance);
    } else {
        // The axis is inside the other shape, the distance is undefined: no direction gives a shorter way out.
        REQUIRE_LE(sampled_separation(a, b, rotation, position, random), separation + tolerance);
    }

    REQUIRE_GT(contact.point_count, 0u);
    f32 nearest = 1.0f;
    for (u32 i = 0; i < contact.point_count; ++i) {
        const HullContactPoint& point = contact.points[i];
        const Vec3 between = rotate(rotation, point.on_b) + position - point.on_a;
        REQUIRE_LE(std::abs(dot(n, between) - point.separation), 1e-4f);
        nearest = std::min(nearest, point.separation);
    }
    if (contact.point_count == 2) {
        REQUIRE_NE(contact.points[0].id, contact.points[1].id);
    }
    const f32 smallest = std::min(a.type == ShapeType::hull ? 1.0f : a.round.radius,
                                  b.type == ShapeType::hull ? 1.0f : b.round.radius);
    if (contact.separation < -smallest) {
        ++counts.deep;
    } else {
        ++counts.touching;
        // In a shallow contact the closest point is in the list.
        REQUIRE_LE(nearest, contact.separation + 0.002f);
    }
}

} // namespace

TEST_CASE(round_shapes_match_sampling) {
    std::mt19937 random(61);
    PairCounts with_hull;
    PairCounts round_only;
    const u32 count = 3'000 / test::slow_divisor;
    for (u32 i = 0; i < count; ++i) {
        const f32 radius_a = test::random_between(random, 0.05f, 0.3f);
        const f32 radius_b = test::random_between(random, 0.05f, 0.3f);
        const f32 half_a = i % 2 == 0 ? 0.0f : test::random_between(random, 0.05f, 0.5f);
        const f32 half_b = i % 4 < 2 ? 0.0f : test::random_between(random, 0.05f, 0.5f);
        const f32 x = test::random_between(random, 0.1f, 0.5f);
        const f32 y = test::random_between(random, 0.1f, 0.5f);
        const f32 z = test::random_between(random, 0.1f, 0.5f);
        const Hull box = make_box({x, y, z});
        const Shape a = round_shape(radius_a, half_a);
        const Shape b = round_shape(radius_b, half_b);
        const Vec3 extents{x, y, z};
        require_matches(a, b, extents, random, round_only);
        require_matches(hull_shape(box), a, extents, random, with_hull);
        require_matches(b, hull_shape(box), extents, random, with_hull);
    }
    // The random pairs really tried all three cases.
    REQUIRE_GT(round_only.touching, count / 20);
    REQUIRE_GT(round_only.apart, count / 20);
    REQUIRE_GT(with_hull.touching, count / 20);
    REQUIRE_GT(with_hull.deep, count / 20);
    REQUIRE_GT(with_hull.apart, count / 20);
}

TEST_CASE(lying_capsule_has_two_points) {
    const Hull ground = make_box({50.0f, 0.5f, 50.0f});
    const Shape floor = hull_shape(ground);
    const Shape capsule = round_shape(0.1f, 0.4f);
    const Quat lying = test::rotation_about({0.0f, 0.0f, 1.0f}, 1.57079633f);
    // Far from the middle of the ground: a large face, a small capsule.
    const HullContact contact = collide_round_shapes(floor, capsule, lying, {40.0f, 0.599f, -30.0f});
    REQUIRE_EQ(contact.point_count, 2u);
    REQUIRE_EQ(contact.normal.y, 1.0f);
    for (const u32 i : {0u, 1u}) {
        REQUIRE_LE(std::abs(contact.points[i].separation + 0.001f), 1e-5f);
        REQUIRE_LE(std::abs(contact.points[i].on_a.y - 0.5f), 1e-5f);
    }
    REQUIRE_LE(std::abs(std::abs(contact.points[0].on_a.x - contact.points[1].on_a.x) - 0.8f), 1e-4f);

    // Two capsules on top of each other, axes parallel and shifted by 0.3 m: the shared length is 0.5 m. The same when
    // one is reversed.
    for (const f32 turn : {0.0f, 3.14159265f}) {
        const Quat rotation = test::rotation_about({0.0f, 0.0f, 1.0f}, turn);
        const HullContact stacked = collide_round_shapes(capsule, capsule, rotation, {0.199f, 0.3f, 0.0f});
        REQUIRE_EQ(stacked.point_count, 2u);
        REQUIRE_LE(std::abs(stacked.normal.x - 1.0f), 1e-5f);
        REQUIRE_LE(std::abs(stacked.points[0].on_a.y + 0.1f), 1e-5f);
        REQUIRE_LE(std::abs(stacked.points[1].on_a.y - 0.4f), 1e-5f);
    }

    // A capsule that sticks out of the box on both sides is clipped to the box's edges.
    const Hull box = make_box({0.2f, 0.2f, 0.2f});
    const HullContact bridge = collide_round_shapes(hull_shape(box), capsule, lying, {0.0f, 0.3f, 0.0f});
    REQUIRE_EQ(bridge.point_count, 2u);
    for (const u32 i : {0u, 1u}) {
        REQUIRE_LE(std::abs(std::abs(bridge.points[i].on_a.x) - 0.2f), 0.001f);
    }
}

TEST_CASE(capsule_along_an_edge_has_two_points) {
    // A capsule leaning diagonally on the edge of the box, its end sticking out 0.2 m: like one lying in the gap
    // between two boxes.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    const Shape capsule = round_shape(0.1f, 0.4f);
    for (const f32 turn : {-1.57079633f, 1.57079633f}) {
        const Quat lying = test::rotation_about({1.0f, 0.0f, 0.0f}, turn);
        const HullContact contact = collide_round_shapes(hull_shape(box), capsule, lying, {0.575f, 0.566f, 0.3f});
        REQUIRE_EQ(contact.point_count, 2u);
        REQUIRE_NE(contact.points[0].id, contact.points[1].id);
        for (const u32 i : {0u, 1u}) {
            REQUIRE_LE(std::abs(contact.points[i].separation), 0.001f);
            REQUIRE_LE(std::abs(contact.points[i].on_a.x - 0.5f), 1e-5f);
            REQUIRE_LE(std::abs(contact.points[i].on_a.y - 0.5f), 1e-5f);
        }
        const f32 z0 = contact.points[0].on_a.z;
        const f32 z1 = contact.points[1].on_a.z;
        REQUIRE_LE(std::abs(std::min(z0, z1) + 0.1f), 0.001f);
        REQUIRE_LE(std::abs(std::max(z0, z1) - 0.5f), 0.001f);
    }
}

TEST_CASE(crossed_capsules_touch_near_the_crossing) {
    // Two 2 m rods cross at 5.5 degrees, the middle of the upper one is 0.5 m from the crossing. At the ends the axes
    // slip sideways, there is no contact there.
    const Shape rod = round_shape(0.05f, 1.0f);
    const Quat turn = test::rotation_about({1.0f, 0.0f, 0.0f}, 0.0959931f);
    const Vec3 position = Vec3{0.0999f, 0.0f, 0.0f} + rotate(turn, {0.0f, 0.5f, 0.0f});
    const HullContact contact = collide_round_shapes(rod, rod, turn, position);
    REQUIRE_LE(std::abs(contact.normal.x - 1.0f), 1e-4f);
    REQUIRE_EQ(contact.point_count, 2u);
    for (const u32 i : {0u, 1u}) {
        const Vec3 between = rotate(turn, contact.points[i].on_b) + position - contact.points[i].on_a;
        const Vec3 sideways = between - contact.normal * dot(contact.normal, between);
        REQUIRE_LE(length(sideways), 0.015f);
        REQUIRE_LE(std::abs(contact.points[i].on_a.y), 0.2f);
    }
}

TEST_CASE(coincident_round_shapes_are_finite) {
    const Hull box = make_box({0.3f, 0.3f, 0.3f});
    const Shape shapes[3] = {round_shape(0.2f, 0.0f), round_shape(0.1f, 0.3f), hull_shape(box)};
    for (const Shape& a : shapes) {
        for (const Shape& b : shapes) {
            if (a.type == ShapeType::hull && b.type == ShapeType::hull) {
                continue;
            }
            const HullContact contact = collide_round_shapes(a, b, test::no_rotation, {0.0f, 0.0f, 0.0f});
            REQUIRE_LE(std::abs(length(contact.normal) - 1.0f), 1e-4f);
            REQUIRE_LT(contact.separation, -0.15f);
            REQUIRE_GT(contact.point_count, 0u);
        }
    }
}

TEST_CASE(round_shapes_rest_on_the_ground) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    const Quat lying = test::rotation_about({0.0f, 0.0f, 1.0f}, 1.57079633f);
    const BodyId bodies[2] = {test::add_round(world, 0.25f, 0.0f, BodyType::dynamic, {-2.0, 0.35, 0.0}),
                              test::add_round(world, 0.05f, 0.15f, BodyType::dynamic, {2.0, 0.15, 0.0}, lying)};
    const f64 radii[2] = {0.25, 0.05};
    for (u32 i = 0; i < 180; ++i) {
        world.step(*jobs);
    }
    REQUIRE_EQ(world.stats().manifolds, 2u);
    REQUIRE_EQ(world.stats().points, 3u);
    for (const u32 i : {0u, 1u}) {
        const BodyState state = world.state(bodies[i]);
        REQUIRE_GE(state.position.y - radii[i], -0.002);
        REQUIRE_LE(state.position.y - radii[i], 0.0005);
        REQUIRE_LT(length(state.velocity), 0.01f);
    }
}
