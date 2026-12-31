#include "memory/no_heap.h"
#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/cook/mesh_cook.h"
#include "wimble/physics/cook/tile_cook.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <limits>
#include <random>
#include <thread>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr f64 nothing = std::numeric_limits<f64>::infinity();

// --- Brute force: does not use the engine's query code at all ---

struct Solid {
    ShapeType type;
    DVec3 position;
    Quat rotation;
    Vec3 size; // half sizes for a box; for a round one x is the radius, y the half height
};
struct Triangle {
    DVec3 corners[3];
};

f64 clamp(f64 value, f64 limit) {
    return value > limit ? limit : (value < -limit ? -limit : value);
}

DVec3 turn_back(const Quat& q, const DVec3& v) {
    // v' = v - 2w (u x v) + 2 u x (u x v)
    const DVec3 u{static_cast<f64>(q.x), static_cast<f64>(q.y), static_cast<f64>(q.z)};
    const DVec3 once = cross(u, v);
    return v + once * (-2.0 * static_cast<f64>(q.w)) + cross(u, once) * 2.0;
}

// With the radius subtracted for a round one, 0 inside for a box.
f64 distance_to(const Solid& solid, const DVec3& point) {
    const DVec3 p = turn_back(solid.rotation, point - solid.position);
    const DVec3 size = to_dvec3(solid.size);
    if (solid.type == ShapeType::hull) {
        return length(p - DVec3{clamp(p.x, size.x), clamp(p.y, size.y), clamp(p.z, size.z)});
    }
    return length(p - DVec3{0.0, clamp(p.y, size.y), 0.0}) - size.x;
}

DVec3 normal_of(const Triangle& triangle) {
    return cross(triangle.corners[1] - triangle.corners[0], triangle.corners[2] - triangle.corners[0]);
}

f64 distance_to(const Triangle& triangle, const DVec3& point) {
    const DVec3 normal = normal_of(triangle);
    bool inside = true;
    f64 nearest = nothing;
    for (u32 k = 0; k < 3; ++k) {
        const DVec3& a = triangle.corners[k];
        const DVec3 edge = triangle.corners[(k + 1) % 3] - a;
        inside = inside && dot(cross(edge, point - a), normal) >= 0.0;
        const f64 along = 0.5 + clamp(dot(point - a, edge) / dot(edge, edge) - 0.5, 0.5);
        nearest = std::fmin(nearest, length(point - a - edge * along));
    }
    return inside ? std::abs(dot(point - triangle.corners[0], normal)) / length(normal) : nearest;
}

struct Expected {
    f64 distance = nothing;
    bool is_grazing = false; // it passes tangent to the surface, a millimeter depends on rounding
};

// The distance to a convex body is convex along the path: first its minimum is searched, then where it first drops to
// reach.
template <class T>
void cast_by_search(const T& shape, const DVec3& from, const DVec3& direction, f64 length_limit, f64 reach,
                    Expected& best) {
    const auto gap = [&](f64 t) { return distance_to(shape, from + direction * t) - reach; };
    if (gap(0.0) <= 0.0) {
        best.distance = 0.0;
        return;
    }
    f64 low = 0.0;
    f64 high = length_limit;
    for (u32 i = 0; i < 80; ++i) {
        const f64 a = low + (high - low) * 0.4;
        const f64 b = low + (high - low) * 0.6;
        // Inside the body the distance is flat: the range goes down to the start of where it touches.
        if (gap(a) <= 0.0 || gap(a) < gap(b)) {
            high = b;
        } else {
            low = a;
        }
    }
    const f64 least = gap(high);
    if (least > 1e-9) {
        best.is_grazing = best.is_grazing || least < 1e-5;
        return;
    }
    low = 0.0;
    for (u32 i = 0; i < 60; ++i) {
        const f64 middle = 0.5 * (low + high);
        (gap(middle) > 1e-9 ? low : high) = middle;
    }
    if (high < best.distance) {
        best.distance = high;
    }
    best.is_grazing = best.is_grazing || gap(high - 1e-3) < 1e-5;
}

// Möller-Trumbore, front face only.
void cast_ray(const Triangle& triangle, const DVec3& from, const DVec3& direction, f64 length_limit, Expected& best) {
    const DVec3 e1 = triangle.corners[1] - triangle.corners[0];
    const DVec3 e2 = triangle.corners[2] - triangle.corners[0];
    const DVec3 p = cross(direction, e2);
    const f64 scale = dot(e1, p);
    if (scale <= 0.0) {
        return;
    }
    const DVec3 s = from - triangle.corners[0];
    const f64 u = dot(s, p) / scale;
    const DVec3 q = cross(s, e1);
    const f64 v = dot(direction, q) / scale;
    const f64 t = dot(e2, q) / scale;
    if (u < 0.0 || v < 0.0 || u + v > 1.0 || t < 0.0 || t > length_limit) {
        return;
    }
    best.distance = std::fmin(best.distance, t);
}

struct Scene {
    Scene() {
        REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib}));
        std::mt19937 random(61);
        WorldDesc desc = test::small_world();
        desc.has_tiles = true;
        desc.gravity = 0.0f;
        world.init(desc);

        std::vector<f32> heights;
        for (u32 i = 0; i < static_cast<u32>(tile_samples * tile_samples); ++i) {
            heights.push_back(test::random_between(random, 0.0f, 1.0f));
        }
        TileDesc tile_desc;
        tile_desc.heights = heights.data();
        tile = cook_tile(arena, tile_desc);
        REQUIRE(tile != nullptr);
        REQUIRE(world.set_tile(0, 0, tile));

        // A rough ceiling 12 m above the terrain, facing down.
        constexpr u32 side = 20;
        std::vector<Vec3> vertices;
        std::vector<u32> indices;
        for (u32 z = 0; z <= side; ++z) {
            for (u32 x = 0; x <= side; ++x) {
                vertices.push_back({static_cast<f32>(x) * 2.0f, test::random_between(random, 0.0f, 1.0f),
                                    static_cast<f32>(z) * 2.0f});
            }
        }
        for (u32 z = 0; z < side; ++z) {
            for (u32 x = 0; x < side; ++x) {
                const u32 a = z * (side + 1) + x;
                const u32 b = a + side + 1;
                for (const u32 index : {a, a + 1, b + 1, a, b + 1, b}) {
                    indices.push_back(index);
                }
            }
        }
        ShapeDesc shape;
        shape.type = ShapeType::mesh;
        shape.mesh = cook_mesh(arena, vertices.data(), static_cast<u32>(vertices.size()), indices.data(),
                               static_cast<u32>(indices.size() / 3));
        REQUIRE(shape.mesh != nullptr);
        BodyDesc body;
        body.type = BodyType::fixed;
        body.position = {100.0, 12.0, 100.0};
        body.shapes = &shape;
        body.shape_count = 1;
        world.create_body(body);
        for (usize i = 0; i < indices.size(); i += 3) {
            Triangle triangle{};
            for (usize k = 0; k < 3; ++k) {
                triangle.corners[k] = body.position + vertices[indices[i + k]];
            }
            ceiling.push_back(triangle);
        }

        for (Hull& hull : boxes) {
            const Vec3 half = test::random_vec3(random) * 0.5f + Vec3{0.7f, 0.7f, 0.7f};
            box_sizes.push_back(half);
            hull = make_box(half);
        }
        for (u32 i = 0; i < 150; ++i) {
            Solid solid{};
            solid.type = i % 3 == 0 ? ShapeType::hull : (i % 3 == 1 ? ShapeType::sphere : ShapeType::capsule);
            solid.position = {static_cast<f64>(test::random_between(random, 100.0f, 140.0f)),
                              static_cast<f64>(test::random_between(random, 2.0f, 10.0f)),
                              static_cast<f64>(test::random_between(random, 100.0f, 140.0f))};
            solid.rotation = test::random_rotation(random);
            const BodyType type = i % 2 == 0 ? BodyType::fixed : BodyType::kinematic;
            if (solid.type == ShapeType::hull) {
                solid.size = box_sizes[i % 8];
                test::add_body(world, boxes[i % 8], type, solid.position, solid.rotation);
            } else {
                solid.size = {test::random_between(random, 0.1f, 0.8f), solid.type == ShapeType::capsule ? 0.7f : 0.0f,
                              0.0f};
                test::add_round(world, solid.size.x, solid.size.y, type, solid.position, solid.rotation);
            }
            solids.push_back(solid);
        }
        test::JobScope jobs(JobSystemDesc{.worker_count = 1});
        world.step(*jobs);
    }

    // A ray if radius is 0, otherwise a sphere.
    [[nodiscard]] Expected find(const DVec3& from, const DVec3& direction, f64 limit, f64 radius) const {
        Expected best;
        const auto passes = [&](const DVec3& center, f64 around) {
            const DVec3 apart = center - from;
            const f64 along = std::fmin(std::fmax(dot(apart, direction), 0.0), limit);
            return length(apart - direction * along) <= around + radius + 1e-3;
        };
        for (const Solid& solid : solids) {
            if (passes(solid.position, 2.1)) {
                cast_by_search(solid, from, direction, limit, radius, best);
            }
        }
        const auto try_triangle = [&](const Triangle& triangle) {
            const DVec3 center = (triangle.corners[0] + triangle.corners[1] + triangle.corners[2]) * (1.0 / 3.0);
            const DVec3 normal = normal_of(triangle);
            if (!passes(center, 2.5) || dot(normal, direction) >= 0.0) {
                return;
            }
            if (radius == 0.0) {
                cast_ray(triangle, from, direction, limit, best);
            } else if (dot(normal, from - triangle.corners[0]) > 0.0) {
                cast_by_search(triangle, from, direction, limit, radius, best);
            }
        };
        for (const Triangle& triangle : ceiling) {
            try_triangle(triangle);
        }
        const DVec3 to = from + direction * limit;
        const i32 end_x = static_cast<i32>(std::fmax(from.x, to.x) + radius) + 1;
        const i32 end_z = static_cast<i32>(std::fmax(from.z, to.z) + radius) + 1;
        for (i32 z = static_cast<i32>(std::fmin(from.z, to.z) - radius) - 1; z <= end_z; ++z) {
            for (i32 x = static_cast<i32>(std::fmin(from.x, to.x) - radius) - 1; x <= end_x; ++x) {
                const auto corner = [&](i32 cx, i32 cz) {
                    return DVec3{static_cast<f64>(cx), static_cast<f64>(tile->terrain.height(cx, cz)),
                                 static_cast<f64>(cz)};
                };
                try_triangle({{corner(x, z), corner(x, z + 1), corner(x + 1, z + 1)}});
                try_triangle({{corner(x, z), corner(x + 1, z + 1), corner(x + 1, z)}});
            }
        }
        return best;
    }

    Arena arena;
    World world;
    const Tile* tile = nullptr;
    Hull boxes[8];
    std::vector<Vec3> box_sizes;
    std::vector<Solid> solids;
    std::vector<Triangle> ceiling;
};

DVec3 random_place(std::mt19937& random) {
    const f32 x = test::random_between(random, 102.0f, 138.0f);
    const f32 y = test::random_between(random, 1.5f, 11.0f);
    const f32 z = test::random_between(random, 102.0f, 138.0f);
    return DVec3{} + Vec3{x, y, z};
}

Vec3 random_direction(std::mt19937& random) {
    for (;;) {
        const Vec3 v = test::random_vec3(random);
        if (length(v) > 0.1f) {
            return normalize(v);
        }
    }
}

DVec3 unit(const Vec3& v) {
    const DVec3 wide = to_dvec3(v);
    return wide * (1.0 / length(wide));
}

std::vector<Ray> random_rays(u32 count, u32 seed) {
    std::mt19937 random(seed);
    std::vector<Ray> rays(count);
    for (Ray& ray : rays) {
        ray.origin = random_place(random);
        ray.direction = random_direction(random);
        ray.max_distance = test::random_between(random, 1.0f, 25.0f);
    }
    return rays;
}

bool same(const Hit& a, const Hit& b) {
    return a.hit == b.hit && a.body.index == b.body.index && a.body.generation == b.body.generation &&
           a.position.x == b.position.x && a.position.y == b.position.y && a.position.z == b.position.z &&
           a.normal.x == b.normal.x && a.normal.y == b.normal.y && a.normal.z == b.normal.z &&
           a.distance == b.distance && a.material == b.material;
}

void require_close(const Hit& hit, const Expected& expected, u32& compared, u32& touched) {
    if (expected.is_grazing) {
        return;
    }
    ++compared;
    REQUIRE_EQ(hit.hit, expected.distance != nothing);
    if (hit.hit) {
        ++touched;
        REQUIRE_LE(std::abs(static_cast<f64>(hit.distance) - expected.distance), 0.001);
    }
}

constexpr u32 query_count = test::slow_divisor == 1 ? 10'000 : 200;

Hit cast_one(const World& world, const Ray& ray) {
    Hit hit;
    world.raycast(&ray, &hit, 1);
    return hit;
}

Ray make_ray(const DVec3& origin, const Vec3& direction, f32 distance = 100.0f) {
    Ray ray;
    ray.origin = origin;
    ray.direction = direction;
    ray.max_distance = distance;
    return ray;
}

} // namespace

TEST_CASE(rays_match_brute_force) {
    const Scene scene;
    const std::vector<Ray> rays = random_rays(query_count, 62);
    std::vector<Hit> hits(rays.size());
    scene.world.raycast(rays.data(), hits.data(), query_count);
    u32 compared = 0;
    u32 touched = 0;
    for (u32 i = 0; i < query_count; ++i) {
        const Expected expected =
            scene.find(rays[i].origin, unit(rays[i].direction), static_cast<f64>(rays[i].max_distance), 0.0);
        require_close(hits[i], expected, compared, touched);
        // A ray asked alone gets the same answer as one that walks in a group of eight.
        REQUIRE(same(hits[i], cast_one(scene.world, rays[i])));
        if (i % 1000 == 0) {
            test::progress();
        }
    }
    REQUIRE_GT(compared, query_count * 9 / 10);
    REQUIRE_GT(touched, query_count / 5);
}

TEST_CASE(sweeps_match_brute_force) {
    const Scene scene;
    std::mt19937 random(63);
    std::vector<SweepQuery> sweeps(query_count);
    for (SweepQuery& sweep : sweeps) {
        sweep.shape.radius = test::random_between(random, 0.05f, 0.5f);
        sweep.position = random_place(random);
        sweep.direction = random_direction(random);
        sweep.max_distance = test::random_between(random, 1.0f, 10.0f);
    }
    std::vector<Hit> hits(sweeps.size());
    scene.world.sweep(sweeps.data(), hits.data(), query_count);
    u32 compared = 0;
    u32 touched = 0;
    for (u32 i = 0; i < query_count; ++i) {
        const SweepQuery& sweep = sweeps[i];
        const Expected expected = scene.find(sweep.position, unit(sweep.direction),
                                             static_cast<f64>(sweep.max_distance), static_cast<f64>(sweep.shape.radius));
        require_close(hits[i], expected, compared, touched);
        if (i % 1000 == 0) {
            test::progress();
        }
    }
    REQUIRE_GT(compared, query_count * 9 / 10);
    REQUIRE_GT(touched, query_count / 5);
}

// A capsule or box going to a sphere is the same as the sphere coming to it in the opposite direction.
TEST_CASE(swept_capsules_and_hulls_match_brute_force) {
    std::mt19937 random(64);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_round(world, 0.4f, 0.0f, BodyType::fixed, {5.0, 6.0, 7.0});
    world.step(*jobs);
    const Vec3 half{0.3f, 0.5f, 0.9f};
    const Hull box = make_box(half);
    u32 compared = 0;
    u32 touched = 0;
    for (u32 i = 0; i < query_count; ++i) {
        SweepQuery sweep;
        sweep.shape.type = i % 2 == 0 ? ShapeType::capsule : ShapeType::hull;
        sweep.shape.radius = 0.2f;
        sweep.shape.half_height = 0.6f;
        sweep.shape.hull = &box;
        sweep.shape.rotation = test::random_rotation(random);
        sweep.position = DVec3{5.0, 6.0, 7.0} + test::random_vec3(random) * 6.0f;
        sweep.direction = to_vec3(DVec3{5.0, 6.0, 7.0} - sweep.position) + test::random_vec3(random);
        sweep.max_distance = 12.0f;
        const Solid solid{sweep.shape.type, sweep.position, sweep.shape.rotation,
                          i % 2 == 0 ? Vec3{0.2f, 0.6f, 0.0f} : half};
        Expected expected;
        cast_by_search(solid, {5.0, 6.0, 7.0}, unit(sweep.direction) * -1.0, 12.0, static_cast<f64>(0.4f), expected);
        Hit hit;
        world.sweep(&sweep, &hit, 1);
        require_close(hit, expected, compared, touched);
    }
    REQUIRE_GT(compared, query_count * 9 / 10);
    REQUIRE_GT(touched, query_count / 4);
}

TEST_CASE(queries_are_the_same_from_32_threads) {
    const Scene scene;
    const std::vector<Ray> rays = random_rays(query_count, 65);
    std::vector<Hit> expected(rays.size());
    scene.world.raycast(rays.data(), expected.data(), query_count);
    std::vector<u32> wrong(32, 0);
    std::vector<std::thread> threads;
    for (u32 i = 0; i < 32; ++i) {
        threads.emplace_back([&, i] {
            std::vector<Hit> hits(rays.size());
            // Each thread splits the groups of eight in a different place.
            const u32 first = i % 8;
            scene.world.raycast(rays.data(), hits.data(), first);
            scene.world.raycast(rays.data() + first, hits.data() + first, query_count - first);
            for (u32 k = 0; k < query_count; ++k) {
                wrong[i] += same(hits[k], expected[k]) ? 0u : 1u;
            }
        });
    }
    for (std::thread& thread : threads) {
        thread.join();
    }
    for (const u32 count : wrong) {
        REQUIRE_EQ(count, 0u);
    }
}

TEST_CASE(query_edge_cases) {
    const Hull box = make_box({1.0f, 1.0f, 1.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    const BodyId first = test::add_body(world, box, BodyType::fixed, {0.0, 0.0, 0.0});
    // At equal distance, two boxes in the same place: the one with the smaller number.
    const BodyId second = test::add_body(world, box, BodyType::kinematic, {0.0, 0.0, 0.0});
    const Vec3 right{1.0f, 0.0f, 0.0f};
    for (u32 round = 0; round < 2; ++round) {
        // In the first round the trees have not been refreshed yet.
        Hit hit = cast_one(world, make_ray({-5.0, 0.0, 0.0}, {3.0f, 0.0f, 0.0f}));
        REQUIRE(hit.hit);
        REQUIRE_EQ(hit.body.index, first.index);
        REQUIRE_LT(std::abs(hit.distance - 4.0f), 1e-5f);
        REQUIRE_EQ(hit.normal.x, -1.0f);
        Ray masked = make_ray({-5.0, 0.0, 0.0}, right);
        masked.mask = query_kinematic;
        REQUIRE_EQ(cast_one(world, masked).body.index, second.index);
        masked.mask = query_dynamic;
        REQUIRE(!cast_one(world, masked).hit);

        hit = cast_one(world, make_ray({0.5, 0.0, 0.0}, right));
        REQUIRE(hit.hit);
        REQUIRE_EQ(hit.distance, 0.0f);
        REQUIRE_EQ(hit.normal.x, -1.0f);
        REQUIRE(cast_one(world, make_ray({0.5, 0.0, 0.0}, right, 0.0f)).hit);
        REQUIRE(!cast_one(world, make_ray({-5.0, 0.0, 0.0}, right, 0.0f)).hit);
        REQUIRE(!cast_one(world, make_ray({-5.0, 0.0, 0.0}, right, 3.9f)).hit);
        REQUIRE(cast_one(world, make_ray({-5.0, 0.0, 0.0}, right, std::numeric_limits<f32>::infinity())).hit);

        const f32 bad = test::opaque(std::numeric_limits<f32>::quiet_NaN());
        REQUIRE(!cast_one(world, make_ray({0.0, 0.0, 0.0}, {bad, 0.0f, 0.0f})).hit);
        REQUIRE(!cast_one(world, make_ray({0.0, 0.0, 0.0}, {})).hit);
        REQUIRE(!cast_one(world, make_ray({0.0, 0.0, 0.0}, right, bad)).hit);
        REQUIRE(!cast_one(world, make_ray({0.0, 0.0, 0.0}, right, -1.0f)).hit);
        REQUIRE(!cast_one(world, make_ray({static_cast<f64>(bad), 0.0, 0.0}, right)).hit);
        world.step(*jobs);
    }
}

// Rays at the tile border, at the corner and in the hole, at the origin and 100 km away.
TEST_CASE(rays_on_tile_borders_and_holes) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 16 * mib}));
    std::vector<f32> heights;
    for (i32 z = -1; z <= tile_size + 1; ++z) {
        for (i32 x = -1; x <= tile_size + 1; ++x) {
            // The same border as the neighboring tile: it repeats every 256 m.
            heights.push_back(static_cast<f32>(((x + tile_size) % 2) + ((z + tile_size) % 2)) * 0.5f);
        }
    }
    std::vector<u8> materials(static_cast<usize>(tile_cells) * tile_cells, 7);
    materials[static_cast<usize>(11 * tile_cells + 11)] = terrain_hole; // (10, 10)
    TileDesc desc;
    desc.heights = heights.data();
    desc.materials = materials.data();
    const Tile* tile = cook_tile(arena, desc);
    REQUIRE(tile != nullptr);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (const i32 place : {0, 400}) {
        WorldDesc world_desc = test::small_world();
        world_desc.has_tiles = true;
        World world;
        world.init(world_desc);
        REQUIRE(world.set_tile(place, -place, tile));
        REQUIRE(world.set_tile(place + 1, -place, tile));
        world.step(*jobs);
        const f64 x = static_cast<f64>(place) * tile_size;
        const f64 z = -x;
        for (u32 i = 0; i < 64; ++i) {
            const f64 along = 20.0 + 0.25 * static_cast<f64>(i);
            // Vertical and slanted at the border between two tiles, vertical at the border where the world ends.
            const f64 height = static_cast<f64>(world.terrain_height(x + tile_size, z + along));
            Hit hit = cast_one(world, make_ray({x + tile_size, 5.0, z + along}, {0.0f, -1.0f, 0.0f}));
            REQUIRE(hit.hit);
            REQUIRE_EQ(hit.body.generation, 0u);
            REQUIRE_EQ(hit.material, u8{7});
            REQUIRE_LE(std::abs(hit.position.y - height), 0.001);
            REQUIRE(cast_one(world, make_ray({x + tile_size - 5.0, 5.0 + height, z + along}, {1.0f, -1.0f, 0.0f})).hit);
            REQUIRE(cast_one(world, make_ray({x, 5.0, z + along}, {0.0f, -1.0f, 0.0f})).hit);
            REQUIRE(!cast_one(world, make_ray({x - 0.01, 5.0, z + along}, {0.0f, -1.0f, 0.0f})).hit);
        }
        REQUIRE(!cast_one(world, make_ray({x + 10.5, 5.0, z + 10.25}, {0.0f, -1.0f, 0.0f})).hit);
        REQUIRE(cast_one(world, make_ray({x + 11.5, 5.0, z + 10.25}, {0.0f, -1.0f, 0.0f})).hit);
        // One that comes from below passes.
        REQUIRE(!cast_one(world, make_ray({x + 30.5, -5.0, z + 30.25}, {0.0f, 1.0f, 0.0f})).hit);
    }
}

// The material of each cell differs from its neighbors', its two triangles have the same.
TEST_CASE(ray_finds_the_material_of_its_cell) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 16 * mib}));
    const std::vector<f32> heights(static_cast<usize>(tile_samples) * tile_samples, 0.0f);
    const auto material_at = [](i32 x, i32 z) { return static_cast<u8>((x * 7 + z * 13 + 20) % 200); };
    std::vector<u8> materials;
    for (i32 z = -1; z <= tile_size; ++z) {
        for (i32 x = -1; x <= tile_size; ++x) {
            materials.push_back(material_at(x, z));
        }
    }
    TileDesc desc;
    desc.heights = heights.data();
    desc.materials = materials.data();
    const Tile* tile = cook_tile(arena, desc);
    REQUIRE(tile != nullptr);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    WorldDesc world_desc = test::small_world();
    world_desc.has_tiles = true;
    World world;
    world.init(world_desc);
    REQUIRE(world.set_tile(0, 0, tile));
    world.step(*jobs);
    for (i32 z = 0; z < tile_size; z += 17) {
        for (i32 x = 0; x < tile_size; x += 17) {
            for (const f64 along : {0.25, 0.75}) {
                const Hit hit = cast_one(world, make_ray({x + along, 5.0, z + 1.0 - along}, {0.0f, -1.0f, 0.0f}));
                REQUIRE(hit.hit);
                REQUIRE_EQ(hit.material, material_at(x, z));
            }
        }
    }
}

TEST_CASE(overlap_counts_bodies_once) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    ShapeDesc shapes[2];
    shapes[0].hull = &box;
    shapes[1].hull = &box;
    shapes[1].offset = {1.0f, 0.0f, 0.0f};
    BodyDesc desc;
    desc.type = BodyType::fixed;
    desc.shapes = shapes;
    desc.shape_count = 2;
    std::vector<BodyId> bodies;
    for (u32 i = 0; i < 5; ++i) {
        desc.position = {0.0, static_cast<f64>(i) * 1.5, 0.0};
        bodies.push_back(world.create_body(desc));
    }
    OverlapQuery query;
    query.shape.radius = 0.6f;
    query.position = {0.5, 2.25, 0.0}; // between bodies 1 and 2, in the 25 cm gap
    BodyId out[4];
    for (u32 round = 0; round < 2; ++round) {
        REQUIRE_EQ(world.overlap(query, out, 4), 2u);
        REQUIRE_EQ(out[0].index, bodies[1].index);
        REQUIRE_EQ(out[1].index, bodies[2].index);
        REQUIRE_EQ(world.overlap(query, out, 0), 2u);
        world.step(*jobs);
    }
    query.shape.type = ShapeType::capsule;
    query.shape.half_height = 10.0f;
    out[2] = {};
    REQUIRE_EQ(world.overlap(query, out, 2), 5u);
    REQUIRE_EQ(out[0].index, bodies[0].index);
    REQUIRE_EQ(out[1].index, bodies[1].index);
    REQUIRE_EQ(out[2].generation, 0u);
    query.mask = query_dynamic;
    REQUIRE_EQ(world.overlap(query, out, 4), 0u);
}

TEST_CASE(overlap_sees_terrain_and_parts) {
    const Scene scene;
    OverlapQuery query;
    query.shape.radius = 0.5f;
    query.position = {30.5, static_cast<f64>(scene.world.terrain_height(30.5, 30.25)) + 0.2, 30.25};
    BodyId out[2];
    REQUIRE_EQ(scene.world.overlap(query, out, 2), 1u);
    REQUIRE_EQ(out[0].generation, 0u);
    query.position.y = 5.0;
    REQUIRE_EQ(scene.world.overlap(query, out, 2), 0u);
}

TEST_CASE(queries_allocate_nothing) {
    const Scene scene;
    const std::vector<Ray> rays = random_rays(100, 66);
    std::vector<Hit> hits(rays.size());
    test::require_no_heap([&] {
        scene.world.raycast(rays.data(), hits.data(), 100);
        SweepQuery sweep;
        sweep.shape.radius = 0.3f;
        sweep.position = rays[0].origin;
        sweep.direction = rays[0].direction;
        scene.world.sweep(&sweep, hits.data(), 1);
        OverlapQuery overlap;
        overlap.shape.radius = 12.0f; // always touches the terrain
        overlap.position = rays[0].origin;
        BodyId out[8];
        return scene.world.overlap(overlap, out, 8) != 0;
    });
}
