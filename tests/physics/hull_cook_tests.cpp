#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/math/mat3.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/collide_round.h"
#include "wimble/physics/cook/hull_cook.h"

#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

struct CookArena {
    CookArena() { REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib})); }
    Arena arena;
};

std::vector<Vec3> random_cloud(std::mt19937& random, u32 count, f32 size) {
    std::vector<Vec3> points;
    for (u32 i = 0; i < count; ++i) {
        points.push_back(test::random_vec3(random) * size);
    }
    return points;
}

const Hull* cook(Arena& arena, const std::vector<Vec3>& points) {
    return cook_hull(arena, points.data(), static_cast<u32>(points.size()));
}

// The range of all corners along direction.
struct Extent {
    f32 lower = 1e30f;
    f32 upper = -1e30f;
};
Extent extent_along(const Hull& hull, const Mat3& rotation, const Vec3& position, const Vec3& direction) {
    Extent extent;
    for (u32 i = 0; i < hull.vertex_count; ++i) {
        const f32 at = dot(direction, rotation * get_lane(hull.vertices, i) + position);
        extent.lower = at < extent.lower ? at : extent.lower;
        extent.upper = at > extent.upper ? at : extent.upper;
    }
    return extent;
}

constexpr Mat3 identity{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};

f32 separation_along(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position, const Vec3& direction) {
    return extent_along(b, rotation, position, direction).lower - extent_along(a, identity, {}, direction).upper;
}

struct ExactSeparation {
    f32 best; // all faces and all edge pairs, none of them left out
    // Of the edge pairs only those where both are at the extreme of their body. For overlapping bodies it is the same
    // as best. For separated bodies best can come from an axis facing corner to corner that the engine does not search.
    f32 facet;
};
ExactSeparation exact_separations(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position) {
    constexpr f32 support_tolerance = 1e-4f;
    ExactSeparation exact{-1e30f, -1e30f};
    const auto try_face = [&](const Vec3& axis) {
        const f32 separation = separation_along(a, b, rotation, position, axis);
        exact.best = separation > exact.best ? separation : exact.best;
        exact.facet = separation > exact.facet ? separation : exact.facet;
    };
    const auto try_edges = [&](const Vec3& axis, const Vec3& point_a, const Vec3& point_b) {
        const f32 end_a = extent_along(a, identity, {}, axis).upper;
        const f32 end_b = extent_along(b, rotation, position, axis).lower;
        const f32 separation = end_b - end_a;
        exact.best = separation > exact.best ? separation : exact.best;
        if (end_a - dot(axis, point_a) < support_tolerance && dot(axis, point_b) - end_b < support_tolerance) {
            exact.facet = separation > exact.facet ? separation : exact.facet;
        }
    };
    for (u32 i = 0; i < a.face_count; ++i) {
        try_face(get_lane(a.normals, i));
    }
    for (u32 i = 0; i < b.face_count; ++i) {
        try_face(-(rotation * get_lane(b.normals, i)));
    }
    for (u32 i = 0; i < a.edge_count; ++i) {
        for (u32 j = 0; j < b.edge_count; ++j) {
            const Vec3 axis = cross(get_lane(a.edge_directions, i), rotation * get_lane(b.edge_directions, j));
            if (length(axis) > 0.01f) {
                const Vec3 point_a = get_lane(a.edge_points, i);
                const Vec3 point_b = rotation * get_lane(b.edge_points, j) + position;
                try_edges(normalize(axis), point_a, point_b);
                try_edges(-normalize(axis), point_a, point_b);
            }
        }
    }
    return exact;
}

} // namespace

TEST_CASE(hull_cook_contains_points) {
    CookArena scope;
    std::mt19937 random(7);
    const u32 rounds = 1000 / test::slow_divisor;
    u32 cooked = 0;
    for (u32 round = 0; round < rounds; ++round) {
        const f32 size = test::random_between(random, 0.05f, 3.0f);
        const std::vector<Vec3> points = random_cloud(random, 4 + random() % 29, size);
        scope.arena.reset();
        const Hull* hull = cook(scope.arena, points);
        if (hull == nullptr) {
            continue; // four or five points can come out almost flat
        }
        ++cooked;
        REQUIRE_EQ(hull->vertex_count + hull->face_count, hull->edge_count + 2);
        for (u32 face = 0; face < hull->face_count; ++face) {
            const Vec3 normal = get_lane(hull->normals, face);
            REQUIRE_LT(std::abs(length(normal) - 1.0f), 1e-5f);
            f32 highest = -1e30f;
            for (const Vec3& point : points) {
                const f32 height = dot(normal, point) - hull->offsets[face];
                REQUIRE_LT(height, 1e-5f);
                highest = height > highest ? height : highest;
            }
            REQUIRE_GT(highest, -1e-5f);
        }
        for (u32 edge = 0; edge < hull->edge_count; ++edge) {
            // An edge is in two faces, its ends are the starts of the half-edges.
            const Vec3 from = get_lane(hull->vertices, hull->half_edge_origin[2 * edge]);
            const Vec3 to = get_lane(hull->vertices, hull->half_edge_origin[2 * edge + 1]);
            REQUIRE_LT(length(from + get_lane(hull->edge_directions, edge) * hull->edge_lengths[edge] - to), 1e-4f);
            REQUIRE_GT(length(get_lane(hull->edge_right, edge)), 0.9f);
        }
        test::progress();
    }
    REQUIRE_GT(cooked, rounds * 8 / 10);
}

TEST_CASE(hull_cook_box_cloud_is_a_box) {
    CookArena scope;
    const Vec3 half{0.5f, 0.3f, 0.8f};
    const Vec3 middle{2.0f, -1.0f, 0.5f};
    // Corners, the middles of edges and faces, and the inside: only the corners must stay.
    std::vector<Vec3> points;
    for (i32 x = -1; x <= 1; ++x) {
        for (i32 y = -1; y <= 1; ++y) {
            for (i32 z = -1; z <= 1; ++z) {
                points.push_back(middle + Vec3{half.x * static_cast<f32>(x), half.y * static_cast<f32>(y),
                                               half.z * static_cast<f32>(z)});
                points.push_back(points.back());
            }
        }
    }
    const Hull* hull = cook(scope.arena, points);
    REQUIRE(hull != nullptr);
    REQUIRE_EQ(hull->vertex_count, 8u);
    REQUIRE_EQ(hull->face_count, 6u);
    REQUIRE_EQ(hull->edge_count, 12u);
    const Hull box = make_box(half);
    REQUIRE_LT(std::abs(hull->volume - box.volume), 1e-5f);
    REQUIRE_LT(length(hull->center - middle), 1e-5f);
    REQUIRE_LT(length(hull->bounds_center - middle), 1e-5f);
    REQUIRE_LT(length(hull->bounds_extent - half), 1e-5f);
    REQUIRE_LT(std::abs(hull->inner_radius - 0.3f), 1e-5f);
    REQUIRE_LT(length(hull->inertia.cx - box.inertia.cx), 1e-5f);
    REQUIRE_LT(length(hull->inertia.cy - box.inertia.cy), 1e-5f);
    REQUIRE_LT(length(hull->inertia.cz - box.inertia.cz), 1e-5f);
}

TEST_CASE(hull_cook_mass_matches_samples) {
    CookArena scope;
    std::mt19937 random(8);
    const Hull* hull = cook(scope.arena, random_cloud(random, 20, 1.0f));
    REQUIRE(hull != nullptr);
    const u32 samples = 1'000'000 / test::slow_divisor;
    const f64 tolerance = test::slow_divisor == 1 ? 0.01 : 0.03;
    u32 inside = 0;
    f64 moment[3] = {};
    for (u32 i = 0; i < samples; ++i) {
        const Vec3 p = test::random_vec3(random);
        bool in = true;
        for (u32 face = 0; in && face < hull->face_count; ++face) {
            in = dot(get_lane(hull->normals, face), p) <= hull->offsets[face];
        }
        if (in) {
            ++inside;
            const Vec3 d = p - hull->center;
            moment[0] += static_cast<f64>(d.y * d.y + d.z * d.z);
            moment[1] += static_cast<f64>(d.x * d.x + d.z * d.z);
            moment[2] += static_cast<f64>(d.x * d.x + d.y * d.y);
        }
    }
    const f64 cell = 8.0 / samples;
    const f64 volume = static_cast<f64>(hull->volume);
    REQUIRE_LT(std::abs(inside * cell - volume), tolerance * volume);
    const f32 diagonal[3] = {hull->inertia.cx.x, hull->inertia.cy.y, hull->inertia.cz.z};
    for (u32 axis = 0; axis < 3; ++axis) {
        const f64 expected = static_cast<f64>(diagonal[axis]);
        REQUIRE_LT(std::abs(moment[axis] * cell - expected), 2.0 * tolerance * expected);
    }
}

// The inertia of a tilted box is R I R^T: the product terms must have the right sign too.
TEST_CASE(hull_cook_tilted_box_has_products_of_inertia) {
    CookArena scope;
    const Vec3 half{0.9f, 0.3f, 0.5f};
    const Mat3 turn = mat3_from_quat(normalize(Quat{0.3f, 0.5f, -0.2f, 0.8f}));
    std::vector<Vec3> points;
    for (u32 i = 0; i < 8; ++i) {
        points.push_back(turn * Vec3{(i & 1) != 0 ? half.x : -half.x, (i & 2) != 0 ? half.y : -half.y,
                                     (i & 4) != 0 ? half.z : -half.z});
    }
    const Hull* hull = cook(scope.arena, points);
    REQUIRE(hull != nullptr);
    const Hull box = make_box(half);
    const Mat3 expected = turn * box.inertia * transpose(turn);
    REQUIRE_GT(std::abs(expected.cy.x), 0.005f);
    REQUIRE_GT(std::abs(expected.cz.x), 0.005f);
    REQUIRE_GT(std::abs(expected.cz.y), 0.005f);
    REQUIRE_LT(length(hull->inertia.cx - expected.cx), 1e-4f);
    REQUIRE_LT(length(hull->inertia.cy - expected.cy), 1e-4f);
    REQUIRE_LT(length(hull->inertia.cz - expected.cz), 1e-4f);
}

TEST_CASE(hull_cook_rejects_bad_input) {
    CookArena scope;
    Arena& arena = scope.arena;
    std::mt19937 random(9);
    REQUIRE(cook_hull(arena, nullptr, 8) == nullptr);
    REQUIRE(cook(arena, random_cloud(random, 3, 1.0f)) == nullptr);
    REQUIRE(cook(arena, std::vector<Vec3>(10, Vec3{1.0f, 2.0f, 3.0f})) == nullptr);

    std::vector<Vec3> points = random_cloud(random, 20, 1.0f);
    for (const f32 bad : {std::numeric_limits<f32>::quiet_NaN(), std::numeric_limits<f32>::infinity()}) {
        std::vector<Vec3> broken = points;
        broken[13].y = bad;
        REQUIRE(cook(arena, broken) == nullptr);
    }
    std::vector<Vec3> flat = points;
    std::vector<Vec3> line = points;
    std::vector<Vec3> huge = points;
    std::vector<Vec3> tiny = points;
    for (u32 i = 0; i < 20; ++i) {
        flat[i] = {points[i].x, points[i].x + 2.0f * points[i].z, points[i].z};
        line[i] = Vec3{1.0f, 2.0f, 3.0f} * points[i].x;
        huge[i] = points[i] * 1e30f;
        tiny[i] = points[i] * 1e-5f;
    }
    REQUIRE(cook(arena, flat) == nullptr);
    REQUIRE(cook(arena, line) == nullptr);
    REQUIRE(cook(arena, huge) == nullptr);
    REQUIRE(cook(arena, tiny) == nullptr);

    // 200 points on a sphere do not fit in 32 corners.
    std::vector<Vec3> ball = random_cloud(random, 200, 1.0f);
    for (Vec3& point : ball) {
        point = normalize(point);
    }
    REQUIRE(cook(arena, ball) == nullptr);
    REQUIRE_EQ(arena.used(), usize{0});
}

TEST_CASE(hull_cook_same_bits) {
    CookArena scope;
    std::mt19937 random(10);
    for (u32 round = 0; round < 20; ++round) {
        const std::vector<Vec3> points = random_cloud(random, 24, 0.5f);
        const Hull* first = cook(scope.arena, points);
        const Hull* second = cook(scope.arena, points);
        REQUIRE(first != nullptr && second != nullptr);
        // There is padding between the 25 numbers in the header and the arrays.
        REQUIRE(std::memcmp(first, second, 25 * sizeof(f32)) == 0);
        REQUIRE(std::memcmp(first->vertices, second->vertices,
                            sizeof(Hull) - static_cast<usize>(reinterpret_cast<const u8*>(first->vertices) -
                                                              reinterpret_cast<const u8*>(first))) == 0);
    }
}

TEST_CASE(cooked_hull_pairs_match_brute_force) {
    CookArena scope;
    std::mt19937 random(11);
    u32 touching = 0;
    for (u32 round = 0; round < 400 / test::slow_divisor; ++round) {
        scope.arena.reset();
        const Hull* a = cook(scope.arena, random_cloud(random, 20, 0.5f));
        const Hull* b = cook(scope.arena, random_cloud(random, 16, 0.5f));
        REQUIRE(a != nullptr && b != nullptr);
        const Quat rotation = test::random_rotation(random);
        const Mat3 turn = mat3_from_quat(rotation);
        const Vec3 position = normalize(test::random_vec3(random)) * test::random_between(random, 0.6f, 1.1f);
        SatCache cache;
        const HullContact contact = collide_hulls(*a, *b, rotation, position, cache);
        const f32 exact = exact_separations(*a, *b, turn, position).best;
        if (contact.point_count == 0) {
            REQUIRE_GT(exact, 0.0f);
            REQUIRE_LT(contact.separation, exact + 1e-4f);
            continue;
        }
        ++touching;
        REQUIRE_LT(std::abs(separation_along(*a, *b, turn, position, contact.normal) - contact.separation), 1e-4f);
        REQUIRE_LT(contact.separation, exact + 1e-4f);
        if (exact < 0.0f) {
            // A face is preferred to an edge by up to 2.5 mm and to the other face by up to 0.5 mm.
            REQUIRE_GT(contact.separation, exact - 0.0032f);
        }
        test::progress();
    }
    REQUIRE_GT(touching, 100u / test::slow_divisor);
}

TEST_CASE(cached_axis_follows_small_motion) {
    CookArena scope;
    std::mt19937 random(12);
    // exact_separations takes 20 ms per call in a slow build: there it is skipped for most of the poses that do not
    // touch.
    constexpr u32 rounds = test::slow_divisor == 1 ? 60 : 3;
    constexpr u32 apart_interval = test::slow_divisor == 1 ? 1 : 16;
    u32 touching = 0;
    for (u32 round = 0; round < rounds; ++round) {
        scope.arena.reset();
        const Hull* a = cook(scope.arena, random_cloud(random, 20, 0.5f));
        const Hull* b = cook(scope.arena, random_cloud(random, 20, 0.5f));
        REQUIRE(a != nullptr && b != nullptr);
        Quat rotation = test::random_rotation(random);
        const Vec3 direction = normalize(test::random_vec3(random));
        const Vec3 spin = normalize(test::random_vec3(random));
        SatCache cache;
        // Coming from afar until it is 1 cm deep, while turning.
        u32 place = 0;
        for (f32 distance = 1.6f; distance > 0.2f; distance -= 0.005f) {
            const Vec3 position = direction * distance;
            const HullContact contact = collide_hulls(*a, *b, rotation, position, cache);
            if (contact.point_count != 0 || place % apart_interval == 0) {
                const Mat3 turn = mat3_from_quat(rotation);
                const ExactSeparation exact = exact_separations(*a, *b, turn, position);
                REQUIRE_LT(contact.separation, exact.best + 1e-4f);
                if (contact.point_count == 0) {
                    REQUIRE_GT(exact.best, 0.0f);
                } else {
                    ++touching;
                    REQUIRE_LT(std::abs(separation_along(*a, *b, turn, position, contact.normal) - contact.separation),
                               1e-4f);
                    // The stored axis is not used deeper than 5 mm, its depth is off by at most 1 cm.
                    REQUIRE_GT(contact.separation, exact.facet - 0.0105f);
                }
                if (exact.best < -0.01f) {
                    break;
                }
            }
            ++place;
            rotation = normalize(test::rotation_about(spin, 0.01f) * rotation);
        }
        test::progress();
    }
    REQUIRE_GT(touching, 60u / test::slow_divisor);
}

TEST_CASE(contact_includes_corners_beside_the_lowest_face) {
    // A stone standing on its narrow base. Its corners 25 cm beside the base and 10 mm up are points of the surface
    // too: without them the stone would tip to that side and go in until the surface was computed again.
    CookArena scope;
    std::vector<Vec3> points;
    for (const f32 x : {-1.0f, 1.0f}) {
        for (const f32 z : {-0.2f, 0.2f}) {
            points.push_back({0.1f * x, -0.2f, z});
            points.push_back({0.35f * x, -0.19f, z});
            points.push_back({0.35f * x, 0.2f, z});
        }
    }
    const Hull* stone = cook(scope.arena, points);
    REQUIRE(stone != nullptr);
    const Hull ground = make_box({5.0f, 0.5f, 5.0f});
    SatCache cache;
    const HullContact contact = collide_hulls(ground, *stone, test::no_rotation, {0.0f, 0.7f, 0.0f}, cache);
    REQUIRE_EQ(contact.point_count, 4u);
    f32 farthest = 0.0f;
    for (u32 i = 0; i < contact.point_count; ++i) {
        farthest = std::fmax(farthest, std::abs(contact.points[i].on_b.x));
    }
    REQUIRE_GT(farthest, 0.3f);
}

TEST_CASE(cooked_hull_touches_round_shapes) {
    CookArena scope;
    std::mt19937 random(13);
    u32 touching = 0;
    for (u32 round = 0; round < 1000 / test::slow_divisor; ++round) {
        scope.arena.reset();
        const Hull* hull = cook(scope.arena, random_cloud(random, 16, 0.5f));
        REQUIRE(hull != nullptr);
        Shape a{};
        a.type = ShapeType::hull;
        a.hull = hull;
        Shape b{};
        b.type = round % 2 == 0 ? ShapeType::sphere : ShapeType::capsule;
        b.round = {0.2f, round % 2 == 0 ? 0.0f : 0.3f};
        const Quat rotation = test::random_rotation(random);
        const Vec3 position = normalize(test::random_vec3(random)) * test::random_between(random, 0.3f, 1.2f);
        const Vec3 half = rotate(rotation, Vec3{0.0f, b.round.half_height, 0.0f});
        const auto along = [&](const Vec3& direction) {
            return dot(direction, position) - std::abs(dot(direction, half)) - b.round.radius -
                   extent_along(*hull, identity, {}, direction).upper;
        };
        f32 sampled = -1e30f;
        for (u32 i = 0; i < 500; ++i) {
            const f32 separation = along(normalize(test::random_vec3(random) + Vec3{0.0f, 1e-6f, 0.0f}));
            sampled = separation > sampled ? separation : sampled;
        }
        const HullContact contact = collide_round_shapes(a, b, rotation, position);
        if (contact.point_count != 0) {
            ++touching;
            REQUIRE_LT(std::abs(along(contact.normal) - contact.separation), 1e-3f);
            if (contact.separation > -0.05f) {
                // A face contact is slightly preferred to an edge.
                REQUIRE_LT(sampled, contact.separation + 0.005f);
            }
        } else {
            // Sampled directions only get close to the nearest axis.
            REQUIRE_GT(contact.separation, contact_margin - 1e-4f);
            REQUIRE_GT(sampled, contact.separation - 0.15f);
        }
        test::progress();
    }
    REQUIRE_GT(touching, 100u / test::slow_divisor);
}
