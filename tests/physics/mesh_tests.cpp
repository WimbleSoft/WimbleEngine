#include "memory/no_heap.h"
#include "physics/physics_support.h"
#include "physics/ragdoll.h"
#include "physics/rubble.h"
#include "physics/scenes.h"
#include "physics/terrain.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/platform.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/cook/hull_cook.h"
#include "wimble/physics/cook/mesh_cook.h"
#include "wimble/physics/cook/tile_cook.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <limits>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

struct CookArena {
    CookArena() { REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib})); }
    Arena arena;
};

BodyId add_mesh(World& world, const TriangleMesh& mesh, BodyType type = BodyType::fixed) {
    ShapeDesc shape;
    shape.type = ShapeType::mesh;
    shape.mesh = &mesh;
    BodyDesc body;
    body.type = type;
    body.shapes = &shape;
    body.shape_count = 1;
    return world.create_body(body);
}

const TriangleMesh* cook(Arena& arena, const std::vector<Vec3>& vertices, const std::vector<u32>& indices) {
    return cook_mesh(arena, vertices.data(), static_cast<u32>(vertices.size()), indices.data(),
                     static_cast<u32>(indices.size() / 3));
}

// Flat ground at x < 0, and after the edge at x = 0 a second rectangle that rises with slope (falls if negative).
const TriangleMesh* cook_bend(Arena& arena, f32 run, f32 rise) {
    const std::vector<Vec3> vertices = {{-4.0f, 0.0f, -4.0f}, {-4.0f, 0.0f, 4.0f}, {0.0f, 0.0f, -4.0f},
                                        {0.0f, 0.0f, 4.0f},   {run, rise, -4.0f},  {run, rise, 4.0f}};
    return cook(arena, vertices, {0, 1, 3, 0, 3, 2, 2, 3, 5, 2, 5, 4});
}

u32 count_edges(const TriangleMesh& mesh, MeshEdge kind) {
    u32 count = 0;
    for (u32 i = 0; i < mesh.triangle_count; ++i) {
        for (const MeshEdge edge : mesh.triangles[i].edges) {
            count += edge == kind ? 1u : 0u;
        }
    }
    return count;
}

} // namespace

TEST_CASE(mesh_cook_finds_edges) {
    CookArena scope;
    struct Case {
        f32 run;
        f32 rise;
        MeshEdge kind;
    };
    for (const Case& bend : {Case{4.0f, 0.0f, MeshEdge::flat}, Case{4.0f, 4.0f, MeshEdge::concave},
                             Case{4.0f, -4.0f, MeshEdge::convex}, Case{0.0f, 4.0f, MeshEdge::concave}}) {
        const TriangleMesh* mesh = cook_bend(scope.arena, bend.run, bend.rise);
        REQUIRE(mesh != nullptr);
        REQUIRE_EQ(mesh->triangle_count, 4u);
        REQUIRE_EQ(count_edges(*mesh, MeshEdge::open), 6u);
        // Both sides of the two diagonals are flat.
        REQUIRE_EQ(count_edges(*mesh, bend.kind), bend.kind == MeshEdge::flat ? 6u : 2u);
        for (u32 i = 0; i < 4; ++i) {
            for (u32 k = 0; k < 3; ++k) {
                const u32 other = mesh->triangles[i].neighbors[k];
                REQUIRE((other == no_index) == (mesh->triangles[i].edges[k] == MeshEdge::open));
            }
        }
    }
}

TEST_CASE(mesh_cook_rejects_bad_input) {
    CookArena scope;
    Arena& arena = scope.arena;
    const std::vector<Vec3> square = {{0, 0, 0}, {0, 0, 1}, {1, 0, 1}, {1, 0, 0}, {2, 0, 0}, {0, 0, 0}};
    REQUIRE(cook_mesh(arena, nullptr, 3, nullptr, 1) == nullptr);
    REQUIRE(cook(arena, square, {}) == nullptr);
    REQUIRE(cook(arena, square, {0, 1, 6}) == nullptr);
    REQUIRE(cook(arena, square, {0, 1, 0xFFFFFFFF}) == nullptr);
    REQUIRE(cook(arena, square, {0, 3, 4}) == nullptr); // on a single line
    REQUIRE(cook(arena, square, {0, 1, 5}) == nullptr); // two of its corners coincide
    std::vector<Vec3> broken = square;
    broken[2].x = std::numeric_limits<f32>::quiet_NaN();
    REQUIRE(cook(arena, broken, {0, 1, 3}) == nullptr);
    const u32 index = 0;
    REQUIRE(cook_mesh(arena, square.data(), 6, &index, (1u << 24) + 1) == nullptr);
    REQUIRE_EQ(arena.used(), usize{0});

    // A triangle without area is dropped, coinciding corners (0 and 5) do not break the adjacency.
    const TriangleMesh* mesh = cook(arena, square, {0, 1, 2, 0, 3, 4, 5, 2, 3});
    REQUIRE(mesh != nullptr);
    REQUIRE_EQ(mesh->triangle_count, 2u);
    REQUIRE_EQ(count_edges(*mesh, MeshEdge::flat), 2u);
}

// The border of two triangles must not disturb sliding, nor that of two tiles: the body crosses x = 0 and z = 0.
TEST_CASE(flat_mesh_slide) {
    CookArena scope;
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    const Hull box = make_box({0.4f, 0.4f, 0.4f});
    std::vector<Vec3> corners;
    for (u32 i = 0; i < 6; ++i) {
        const f32 angle = static_cast<f32>(i) * 1.04719755f;
        corners.push_back({0.4f * std::cos(angle), -0.4f, 0.4f * std::sin(angle)});
        corners.push_back({0.4f * std::cos(angle), 0.4f, 0.4f * std::sin(angle)});
    }
    const Hull* prism = cook_hull(scope.arena, corners.data(), 12);
    REQUIRE(prism != nullptr);

    const std::vector<f32> heights(static_cast<usize>(tile_samples) * tile_samples, 0.0f);
    TileDesc tile_desc;
    tile_desc.heights = heights.data();
    const Tile* tile = cook_tile(scope.arena, tile_desc);
    REQUIRE(tile != nullptr);

    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (u32 run = 0; run < 8; ++run) {
        const u32 kind = run % 4;
        WorldDesc desc = test::small_world();
        desc.has_tiles = run >= 4;
        World world;
        world.init(desc);
        if (desc.has_tiles) {
            samples::physics::place_around_origin(world, tile);
        } else {
            add_mesh(world, *geometry.floor);
        }
        ShapeDesc shape;
        shape.type = kind == 0 ? ShapeType::sphere : kind == 1 ? ShapeType::capsule : ShapeType::hull;
        shape.radius = 0.4f;
        shape.half_height = 0.5f;
        shape.hull = kind == 2 ? &box : prism;
        shape.material = 1;
        world.set_material(1, {.friction = 0.0f});
        if (kind == 1) {
            shape.rotation = test::rotation_about({1.0f, 0.0f, 0.0f}, 1.57079633f); // lying
        }
        BodyDesc body;
        body.position = {-12.0, 0.4, -3.3};
        body.velocity = {9.8f, 0.0f, 2.0f};
        body.shapes = &shape;
        body.shape_count = 1;
        const BodyId id = world.create_body(body);
        const f32 speed = length(body.velocity);
        for (u32 i = 0; i < 120; ++i) {
            world.step(*jobs);
            const BodyState state = world.state(id);
            REQUIRE_LT(std::abs(state.velocity.y), 0.05f);
            REQUIRE_GT(length(state.velocity), 0.99f * speed);
            REQUIRE_LT(std::abs(state.position.y - 0.4), 0.01);
        }
        REQUIRE_GT(world.state(id).position.x, 1.0);
        REQUIRE_GT(world.state(id).position.z, 0.5);
        test::progress();
    }
}

TEST_CASE(mesh_corner_has_two_surfaces) {
    CookArena scope;
    const TriangleMesh* mesh = cook_bend(scope.arena, 0.0f, 4.0f);
    REQUIRE(mesh != nullptr);
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    for (const bool is_box : {false, true}) {
        World world;
        world.init(test::small_world());
        add_mesh(world, *mesh);
        const Hull box = make_box({0.5f, 0.5f, 0.5f});
        const DVec3 place{-0.5, 0.5, 0.2};
        const BodyId id = is_box ? test::add_body(world, box, BodyType::dynamic, place)
                                 : test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, place);
        for (u32 i = 0; i < 60; ++i) {
            world.step(*jobs);
            REQUIRE_EQ(world.stats().manifolds, 2u);
            REQUIRE_EQ(world.stats().points, is_box ? 8u : 2u);
            REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
        }
        REQUIRE_LT(std::abs(world.state(id).position.y - 0.5), 0.01);
        world.destroy_body(id);
        world.step(*jobs);
        REQUIRE_EQ(world.stats().pairs, 0u);
    }
}

TEST_CASE(mesh_surfaces_wait_for_room) {
    CookArena scope;
    const TriangleMesh* mesh = cook_bend(scope.arena, 0.0f, 4.0f);
    REQUIRE(mesh != nullptr);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    WorldDesc desc = test::small_world();
    desc.max_manifolds = 1;
    World world;
    world.init(desc);
    add_mesh(world, *mesh);
    test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {-0.5, 0.5, 0.2});
    for (u32 i = 0; i < 5; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.stats().manifolds, 1u);
        REQUIRE_EQ(world.stats().dropped_manifolds, 1u);
    }
}

TEST_CASE(mesh_is_single_sided) {
    CookArena scope;
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    add_mesh(world, *geometry.floor);
    const BodyId rising =
        test::add_round(world, 0.3f, 0.0f, BodyType::dynamic, {0.3, -1.0, 0.2}, test::no_rotation, {0.0f, 8.0f, 0.0f});
    f64 highest = -1.0;
    for (u32 i = 0; i < 120; ++i) {
        world.step(*jobs);
        const f64 height = world.state(rising).position.y;
        highest = height > highest ? height : highest;
    }
    REQUIRE_GT(highest, 1.0); // it passed from below
    REQUIRE_LT(std::abs(world.state(rising).position.y - 0.3), 0.02); // it stopped when it fell from above
}

TEST_CASE(stack_sleeps_on_mesh) {
    CookArena scope;
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    WorldDesc desc = test::small_world();
    desc.allow_sleep = true;
    World world;
    world.init(desc);
    add_mesh(world, *geometry.floor);
    BodyId ids[6];
    for (u32 i = 0; i < 6; ++i) {
        ids[i] = test::add_body(world, box, BodyType::dynamic, {0.3, 0.5 + i, 0.2});
    }
    samples::physics::run_until_asleep(world, *jobs, 300);
    REQUIRE_EQ(world.awake_count(), 0u);
    for (u32 i = 0; i < 6; ++i) {
        const DVec3 place = world.state(ids[i]).position;
        REQUIRE_LT(std::abs(place.y - 0.5 - i), 0.01);
        REQUIRE_LT(std::abs(place.x - 0.3), 0.01);
    }
    world.wake(ids[0]);
    world.step(*jobs);
    REQUIRE_EQ(world.awake_count(), 6u);
    for (u32 i = 0; i < 30; ++i) {
        world.step(*jobs);
    }
    REQUIRE_LT(std::abs(world.state(ids[5]).position.y - 5.5), 0.01);
}

TEST_CASE(ragdoll_sleeps_on_mesh) {
    CookArena scope;
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    WorldDesc desc = test::small_world();
    desc.allow_sleep = true;
    World world;
    world.init(desc);
    add_mesh(world, *geometry.floor);
    BodyId parts[samples::physics::ragdoll_parts];
    samples::physics::spawn_ragdoll(world, {0.0, 1.2, 0.0}, test::rotation_about({1.0f, 0.0f, 0.0f}, 0.4f),
                                    {1.0f, 0.0f, 0.0f}, parts);
    samples::physics::run_until_asleep(world, *jobs, 1200);
    REQUIRE_EQ(world.awake_count(), 0u);
    for (const BodyId part : parts) {
        const f64 height = world.state(part).position.y;
        REQUIRE_GT(height, 0.0);
        REQUIRE_LT(height, 0.8);
    }
}

namespace {

// The numbers, all surfaces and their points.
u64 surface_hash(const ContactSet& contacts) {
    u64 hash = 0xCBF29CE484222325;
    const auto mix = [&hash](const void* data, usize bytes) {
        for (usize i = 0; i < bytes; ++i) {
            hash = (hash ^ static_cast<const u8*>(data)[i]) * 0x100000001B3;
        }
    };
    for (u32 i = 0; i < contacts.end(); ++i) {
        const ContactPair& pair = contacts.pair(i);
        if (pair.shape_a == no_index) {
            continue;
        }
        mix(&pair, sizeof(pair));
        contacts.for_each_manifold(pair, [&](u32 index) {
            const Manifold& manifold = contacts.manifold(index);
            mix(&index, sizeof(index));
            mix(&manifold.slot, sizeof(manifold.slot));
            mix(manifold.points, manifold.point_count * sizeof(ManifoldPoint));
        });
    }
    return hash;
}

} // namespace

TEST_CASE(rubble_same_hash_any_workers) {
    CookArena scope;
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    const u32 stones = test::slow_divisor == 1 ? 400 : 60;
    const u32 steps = test::slow_divisor == 1 ? 150 : 45;
    u64 expected_state = 0;
    u64 expected_surfaces = 0;
    for (const u32 worker_count : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        World world;
        world.init(samples::physics::rubble_world());
        samples::physics::build_rubble(world, geometry, stones);
        u64 surfaces = 0;
        for (u32 i = 0; i < steps; ++i) {
            world.step(*jobs);
            surfaces = (surfaces ^ surface_hash(world.contacts())) * 0x100000001B3;
        }
        REQUIRE_GT(world.stats().manifolds, 20u);
        REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
        if (worker_count == 1) {
            expected_state = world.state_hash();
            expected_surfaces = surfaces;
            for (u32 stone = 1; stone <= stones; ++stone) {
                REQUIRE_GT(world.state({stone, 1}).position.y, 0.0); // none of them fell through the ground
            }
        }
        REQUIRE_EQ(world.state_hash(), expected_state);
        REQUIRE_EQ(surfaces, expected_surfaces);
        test::progress();
    }
}

// A smaller S4.
TEST_CASE(rubble_settles_without_sinking) {
    CookArena scope;
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    const u32 stones = test::slow_divisor == 1 ? 600 : 100;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(samples::physics::rubble_world());
    samples::physics::build_rubble(world, geometry, stones);
    for (u32 i = 0; i < 300; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.stats().dropped_pairs, 0u);
        REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
        if (i % 10 == 0) {
            test::progress();
        }
    }

    std::vector<BodyState> states;
    u32 buried = 0;
    f32 speed = 0.0f;
    for (u32 i = 0; i < stones; ++i) {
        const BodyState state = world.state({i + 1, 1});
        const Hull& hull = *geometry.stones[i % samples::physics::stone_kinds];
        buried += (state.position + rotate(state.rotation, hull.center)).y < 0.05 ? 1u : 0u;
        speed += length(state.velocity);
        states.push_back(state);
    }
    REQUIRE_LE(buried * 100, stones);
    REQUIRE_LT(speed / static_cast<f32>(stones), 0.05f);

    // The world's pairs are not looked at: a missed pair must show up here too.
    for (u32 i = 0; i < stones; ++i) {
        const Hull& a = *geometry.stones[i % samples::physics::stone_kinds];
        const Quat to_a = conjugate(states[i].rotation);
        for (u32 j = i + 1; j < stones; ++j) {
            const Hull& b = *geometry.stones[j % samples::physics::stone_kinds];
            const Vec3 offset = to_vec3(states[j].position - states[i].position);
            if (length(offset) > a.radius + b.radius) {
                continue;
            }
            const HullSeparation found =
                find_separation(a, b, to_a * states[j].rotation, rotate(to_a, offset), contact_margin);
            REQUIRE(found.face_a.separation > -0.03f || found.face_b.separation > -0.03f ||
                    found.edge.separation > -0.03f);
        }
    }
}

TEST_CASE(rubble_step_allocates_nothing) {
    CookArena scope;
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(samples::physics::rubble_world());
    samples::physics::build_rubble(world, geometry, 100);
    world.step(*jobs);
    const u64 commits = platform::vm_commit_call_count();
    test::require_no_heap([&] {
        for (u32 i = 0; i < 60; ++i) {
            world.step(*jobs);
        }
        return world.stats().manifolds != 0;
    });
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
}

CHILD_CASE(child_physics_moving_mesh) {
    CookArena scope;
    const TriangleMesh* mesh = cook_bend(scope.arena, 4.0f, 0.0f);
    World world;
    world.init(test::small_world());
    add_mesh(world, *mesh, BodyType::dynamic);
}

TEST_CASE(mesh_needs_a_fixed_body) {
    test::require_child_stops("child_physics_moving_mesh", "a triangle mesh needs a fixed body");
}
