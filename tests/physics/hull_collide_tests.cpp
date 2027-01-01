#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/cook/hull_cook.h"
#include "wimble/physics/hull.h"

#include <algorithm>
#include <cmath>
#include <random>

using namespace wimble;
using namespace wimble::physics;

namespace {

struct Placed {
    Hull hull;
    Quat rotation;
    Vec3 position;
};

// The contact of two hulls in the world, the normal in world axes.
HullContact collide(const Placed& a, const Placed& b, SatCache& cache) {
    const Quat to_a = conjugate(a.rotation);
    HullContact contact =
        collide_hulls(a.hull, b.hull, to_a * b.rotation, rotate(to_a, b.position - a.position), cache);
    contact.normal = rotate(a.rotation, contact.normal);
    return contact;
}

HullContact collide(const Placed& a, const Placed& b) {
    SatCache cache;
    return collide(a, b, cache);
}

} // namespace

TEST_CASE(box_hull_is_consistent) {
    const Hull box = make_box({0.5f, 1.0f, 2.0f});
    REQUIRE_EQ(box.vertex_count, 8u);
    REQUIRE_EQ(box.face_count, 6u);
    REQUIRE_EQ(box.edge_count, 12u);
    REQUIRE_EQ(box.volume, 8.0f);
    REQUIRE_EQ(box.inner_radius, 0.5f);
    for (u32 face = 0; face < box.face_count; ++face) {
        const Vec3 normal = get_lane(box.normals, face);
        u32 half_edge = box.face_edge[face];
        for (u32 i = 0; i < 4; ++i) {
            const u32 next = box.half_edge_next[half_edge];
            const Vec3 start = get_lane(box.vertices, box.half_edge_origin[half_edge]);
            const Vec3 end = get_lane(box.vertices, box.half_edge_origin[next]);
            const Vec3 after = get_lane(box.vertices, box.half_edge_origin[box.half_edge_next[next]]);
            REQUIRE_EQ(dot(normal, start), box.offsets[face]);
            REQUIRE_GT(dot(normal, cross(end - start, after - end)), 0.0f);
            // The other half of the edge has the opposite direction.
            REQUIRE_EQ(box.half_edge_origin[half_edge ^ 1u], box.half_edge_origin[next]);
            const Vec3 expected = (half_edge & 1) != 0 ? get_lane(box.edge_right, half_edge / 2)
                                                       : get_lane(box.edge_left, half_edge / 2);
            REQUIRE_EQ(dot(expected, normal), 1.0f);
            half_edge = next;
        }
        REQUIRE_EQ(half_edge, static_cast<u32>(box.face_edge[face]));
    }
    for (u32 edge = 0; edge < box.edge_count; ++edge) {
        const Vec3 turned = cross(get_lane(box.edge_left, edge), get_lane(box.edge_right, edge));
        REQUIRE_EQ(dot(turned, get_lane(box.edge_directions, edge)), 1.0f);
    }
}

TEST_CASE(box_box_faces) {
    const Placed lower{make_box({0.5f, 0.5f, 0.5f}), test::no_rotation, {0.0f, 0.0f, 0.0f}};
    const Placed upper{make_box({0.4f, 0.5f, 0.3f}), test::no_rotation, {0.05f, 0.999f, 0.1f}};
    for (const bool swapped : {false, true}) {
        const HullContact contact = swapped ? collide(upper, lower) : collide(lower, upper);
        REQUIRE_EQ(contact.point_count, 4u);
        REQUIRE_LE(std::abs(contact.normal.y - (swapped ? -1.0f : 1.0f)), 1e-6f);
        for (const HullContactPoint& point : contact.points) {
            REQUIRE_LE(std::abs(point.separation + 0.001f), 1e-5f);
            // The corners of the small box: the contact surface is its base. The limit includes the clip margin.
            const Vec3 on_upper = swapped ? point.on_a : point.on_b;
            REQUIRE_LE(std::abs(std::abs(on_upper.x) - 0.4f), 0.001f);
            REQUIRE_LE(std::abs(std::abs(on_upper.z) - 0.3f), 0.001f);
        }
        for (u32 i = 0; i < 4; ++i) {
            for (u32 j = 0; j < i; ++j) {
                REQUIRE_NE(contact.points[i].id, contact.points[j].id);
            }
        }
    }
}

TEST_CASE(box_box_clips_to_the_shared_area) {
    // Equal boxes shifted by half a box as in the pyramid: the contact area is [0, 0.5] in x.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    const HullContact contact =
        collide({box, test::no_rotation, {0.0f, 0.0f, 0.0f}}, {box, test::no_rotation, {0.5f, 1.0f, 0.0f}});
    REQUIRE_EQ(contact.point_count, 4u);
    f32 lowest = 1.0f;
    f32 highest = -1.0f;
    for (const HullContactPoint& point : contact.points) {
        lowest = std::min(lowest, point.on_a.x);
        highest = std::max(highest, point.on_a.x);
        REQUIRE_LE(std::abs(std::abs(point.on_a.z) - 0.5f), 1e-5f);
    }
    REQUIRE_LE(std::abs(lowest), 1e-5f);
    REQUIRE_LE(std::abs(highest - 0.5f), 0.001f);
}

TEST_CASE(box_box_keeps_four_of_eight_points) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    const f32 eighth_turn = 0.785398163f;
    const HullContact contact =
        collide({box, test::no_rotation, {0.0f, 0.0f, 0.0f}},
                {box, test::rotation_about({0.0f, 1.0f, 0.0f}, eighth_turn), {0.0f, 0.999f, 0.0f}});
    REQUIRE_EQ(contact.point_count, 4u);
    // The shared area is an octagon. Its opposite corners are 1.08 m apart, the four points must not gather at one
    // corner.
    const Vec3 first = contact.points[0].on_a;
    f32 spread = 0.0f;
    for (const HullContactPoint& point : contact.points) {
        REQUIRE_LE(std::abs(point.separation + 0.001f), 1e-5f);
        spread = std::max(spread, length(point.on_a - first));
    }
    REQUIRE_GT(spread, 0.9f);
}

TEST_CASE(box_box_edges) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    const f32 eighth_turn = 0.785398163f;
    const f32 half_diagonal = 0.70710678f;
    // The upper edge of the lower one runs along x, the lower edge of the upper one along z.
    const Placed lower{box, test::rotation_about({1.0f, 0.0f, 0.0f}, eighth_turn), {0.0f, 0.0f, 0.0f}};
    const Placed upper{box, test::rotation_about({0.0f, 0.0f, 1.0f}, eighth_turn),
                       {0.1f, 2.0f * half_diagonal - 0.001f, 0.2f}};
    const HullContact contact = collide(lower, upper);
    REQUIRE_EQ(contact.point_count, 1u);
    REQUIRE_LE(std::abs(contact.normal.y - 1.0f), 1e-5f);
    REQUIRE_LE(std::abs(contact.points[0].separation + 0.001f), 1e-5f);
    const Vec3 on_lower = rotate(lower.rotation, contact.points[0].on_a);
    REQUIRE_LE(std::abs(on_lower.x - 0.1f), 1e-5f);
    REQUIRE_LE(std::abs(on_lower.y - half_diagonal), 1e-5f);
    REQUIRE_LE(std::abs(on_lower.z), 1e-5f);
}

TEST_CASE(box_box_separated) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    const Placed lower{box, test::no_rotation, {0.0f, 0.0f, 0.0f}};
    SatCache cache;
    const HullContact far_contact = collide(lower, {box, test::no_rotation, {0.0f, 1.021f, 0.0f}}, cache);
    REQUIRE_EQ(far_contact.point_count, 0u);
    REQUIRE_LE(std::abs(far_contact.separation - 0.021f), 1e-5f);
    // The second computation returns from the stored axis, the result is the same.
    REQUIRE(cache.axis == SatAxis::face_a);
    const HullContact again = collide(lower, {box, test::no_rotation, {0.0f, 1.021f, 0.0f}}, cache);
    REQUIRE_EQ(again.point_count, 0u);
    REQUIRE_LE(std::abs(again.separation - far_contact.separation), 1e-6f);
    // If the stored axis no longer separates, the contact is still found.
    REQUIRE_EQ(collide(lower, {box, test::no_rotation, {0.0f, 1.019f, 0.0f}}, cache).point_count, 4u);
}

// --- Comparison with brute force ---

namespace {

// All the math is in 64 bits, it shares nothing with the 8-wide code.
struct Exact {
    f64 x;
    f64 y;
    f64 z;
};
Exact exact(const Vec3& v) {
    return {v.x, v.y, v.z};
}
f64 exact_dot(const Exact& a, const Exact& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
Exact exact_cross(const Exact& a, const Exact& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Exact exact_rotate(const Quat& rotation, const Exact& v) {
    const Exact axis{rotation.x, rotation.y, rotation.z};
    const f64 w = rotation.w;
    const f64 scale = 2.0 / (exact_dot(axis, axis) + w * w);
    const Exact once = exact_cross(axis, v);
    const Exact twice = exact_cross(axis, once);
    return {v.x + scale * (w * once.x + twice.x), v.y + scale * (w * once.y + twice.y),
            v.z + scale * (w * once.z + twice.z)};
}

struct ExactBox {
    Exact vertices[8];
    Exact normals[6];
    Exact edge_points[12];
    Exact edge_directions[12];
};

ExactBox place(const Hull& hull, const Quat& rotation, const Vec3& position) {
    const auto move = [&](const Vec3& point) {
        const Exact turned = exact_rotate(rotation, exact(point));
        return Exact{turned.x + position.x, turned.y + position.y, turned.z + position.z};
    };
    ExactBox box{};
    for (u32 i = 0; i < 8; ++i) {
        box.vertices[i] = move(get_lane(hull.vertices, i));
    }
    for (u32 i = 0; i < 6; ++i) {
        box.normals[i] = exact_rotate(rotation, exact(get_lane(hull.normals, i)));
    }
    for (u32 i = 0; i < 12; ++i) {
        box.edge_points[i] = move(get_lane(hull.edge_points, i));
        box.edge_directions[i] = exact_rotate(rotation, exact(get_lane(hull.edge_directions, i)));
    }
    return box;
}

f64 farthest(const ExactBox& box, const Exact& axis) {
    f64 result = -1e30;
    for (const Exact& vertex : box.vertices) {
        result = std::max(result, exact_dot(axis, vertex));
    }
    return result;
}

f64 nearest(const ExactBox& box, const Exact& axis) {
    return -farthest(box, {-axis.x, -axis.y, -axis.z});
}

// The face normals and the edge pairs where both edges are the extreme of their body in that direction. Pairs that are
// not extreme are not faces of the Minkowski difference: for overlapping bodies they do not change the result, but for
// separated bodies they can give an axis facing corner to corner that the engine does not search.
f64 brute_force_separation(const ExactBox& a, const ExactBox& b) {
    f64 best = -1e30;
    for (const Exact& normal : a.normals) {
        best = std::max(best, nearest(b, normal) - farthest(a, normal));
    }
    for (const Exact& normal : b.normals) {
        best = std::max(best, nearest(a, normal) - farthest(b, normal));
    }
    for (u32 i = 0; i < 12; ++i) {
        for (u32 j = 0; j < 12; ++j) {
            const Exact axis = exact_cross(a.edge_directions[i], b.edge_directions[j]);
            const f64 size = std::sqrt(exact_dot(axis, axis));
            if (size < 1e-6) {
                continue;
            }
            for (const f64 sign : {1.0, -1.0}) {
                const Exact n{axis.x * sign / size, axis.y * sign / size, axis.z * sign / size};
                const f64 end_a = farthest(a, n);
                const f64 end_b = nearest(b, n);
                if (end_a - exact_dot(n, a.edge_points[i]) < 1e-6 && exact_dot(n, b.edge_points[j]) - end_b < 1e-6) {
                    best = std::max(best, end_b - end_a);
                }
            }
        }
    }
    return best;
}

Hull random_box(std::mt19937& random) {
    const f32 x = test::random_between(random, 0.1f, 0.6f);
    const f32 y = test::random_between(random, 0.1f, 0.6f);
    const f32 z = test::random_between(random, 0.1f, 0.6f);
    return make_box({x, y, z});
}

} // namespace

TEST_CASE(sat_matches_brute_force) {
    std::mt19937 random(11);
    u32 overlapping = 0;
    u32 by_edge = 0;
    const u32 count = 10'000 / test::slow_divisor;
    for (u32 i = 0; i < count; ++i) {
        const Hull a = random_box(random);
        const Hull b = random_box(random);
        const Quat rotation = test::random_rotation(random);
        const Vec3 position = test::random_vec3(random) * 0.9f;

        const HullSeparation found = find_separation(a, b, rotation, position, 1e9f);
        const f32 by_faces = std::max(found.face_a.separation, found.face_b.separation);
        const f32 separation = std::max(by_faces, found.edge.separation);
        const f64 expected =
            brute_force_separation(place(a, test::no_rotation, {0.0f, 0.0f, 0.0f}), place(b, rotation, position));
        REQUIRE_LE(std::abs(separation - expected), 1e-4);
        overlapping += separation < 0.0f ? 1u : 0u;
        by_edge += found.edge.separation > by_faces ? 1u : 0u;
    }
    // The random pairs really tried both cases.
    REQUIRE_GT(overlapping, count / 10);
    REQUIRE_LT(overlapping, count);
    REQUIRE_GT(by_edge, count / 100);
}

TEST_CASE(skipped_edge_pairs_never_hold_the_axis) {
    std::mt19937 random(21);
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 16 * mib}));
    std::vector<const Hull*> hulls;
    const Hull boxes[2] = {random_box(random), random_box(random)};
    hulls.push_back(&boxes[0]);
    hulls.push_back(&boxes[1]);
    while (hulls.size() < 40) {
        Vec3 points[20];
        const u32 count = 8 + static_cast<u32>(hulls.size()) % 13;
        const Vec3 size = test::random_vec3(random);
        for (u32 i = 0; i < count; ++i) {
            const Vec3 at = normalize(test::random_vec3(random));
            points[i] = {at.x * (0.2f + std::abs(size.x) * 0.3f), at.y * (0.2f + std::abs(size.y) * 0.3f),
                         at.z * (0.2f + std::abs(size.z) * 0.3f) + 0.1f};
        }
        const Hull* const hull = cook_hull(arena, points, count);
        if (hull != nullptr) {
            hulls.push_back(hull);
        }
    }
    u32 by_edge = 0;
    u32 skipped = 0;
    const u32 pairs = 100'000 / test::slow_divisor;
    for (u32 i = 0; i < pairs; ++i) {
        const Hull& a = *hulls[random() % hulls.size()];
        const Hull& b = *hulls[random() % hulls.size()];
        const Quat rotation = test::random_rotation(random);
        const Vec3 position = test::random_vec3(random) * 0.9f;
        const HullSeparation full = find_separation(a, b, rotation, position, 1e9f);
        const HullSeparation quick = find_separation(a, b, rotation, position, 1e9f, false);
        const f32 by_faces = std::max(full.face_a.separation, full.face_b.separation);
        REQUIRE_EQ(quick.face_a.separation, full.face_a.separation);
        REQUIRE_EQ(quick.face_b.separation, full.face_b.separation);
        if (full.edge.separation > by_faces) {
            REQUIRE_EQ(quick.edge.separation, full.edge.separation);
            ++by_edge;
        } else {
            REQUIRE_LE(quick.edge.separation, by_faces);
            skipped += quick.edge.separation != full.edge.separation ? 1u : 0u;
        }
    }
    REQUIRE_GT(by_edge, pairs / 100);
    REQUIRE_GT(skipped, pairs / 100);
}

TEST_CASE(contact_points_lie_on_both_boxes) {
    std::mt19937 random(12);
    u32 touching = 0;
    u32 empty = 0;
    for (u32 i = 0; i < 20'000 / test::slow_divisor; ++i) {
        const Hull a = random_box(random);
        const Hull b = random_box(random);
        const Quat rotation = test::random_rotation(random);
        const Vec3 position = test::random_vec3(random) * 0.9f;
        SatCache cache;
        const HullContact contact = collide_hulls(a, b, rotation, position, cache);
        if (contact.separation > 0.0f) {
            continue;
        }
        ++touching;
        empty += contact.point_count == 0 ? 1u : 0u;
        REQUIRE_LE(std::abs(length(contact.normal) - 1.0f), 1e-5f);
        for (u32 j = 0; j < contact.point_count; ++j) {
            const HullContactPoint& point = contact.points[j];
            const Vec3 between = rotate(rotation, point.on_b) + position - point.on_a;
            REQUIRE_LE(std::abs(dot(contact.normal, between) - point.separation), 1e-4f);
            // The chosen axis is the shallowest one, no point is deeper than it.
            REQUIRE_GE(point.separation, contact.separation - 1e-4f);
            // The points do not stick out of the boxes by much more than the clip margin.
            for (u32 face = 0; face < 6; ++face) {
                REQUIRE_LE(dot(get_lane(b.normals, face), point.on_b) - b.offsets[face], 0.001f);
                REQUIRE_LE(dot(get_lane(a.normals, face), point.on_a) - a.offsets[face], 0.001f);
            }
        }
    }
    REQUIRE_GT(touching, 100u);
    REQUIRE_LE(empty * 100, touching);
}
