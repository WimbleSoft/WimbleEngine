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
#include "wimble/physics/cook/tile_cook.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <limits>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr usize sample_count = static_cast<usize>(tile_samples) * tile_samples;
constexpr usize cell_count = static_cast<usize>(tile_cells) * tile_cells;

struct CookArena {
    CookArena() { REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib})); }
    Arena arena;
};

WorldDesc tile_world() {
    WorldDesc desc = test::small_world();
    desc.has_tiles = true;
    return desc;
}

const Tile* cook_flat(Arena& arena, const u8* materials = nullptr) {
    const std::vector<f32> heights(sample_count, 0.0f);
    TileDesc desc;
    desc.heights = heights.data();
    desc.materials = materials;
    const Tile* tile = cook_tile(arena, desc);
    REQUIRE(tile != nullptr);
    return tile;
}

// height is at the integer points of the world.
template <class F>
const Tile* cook_at(Arena& arena, i32 tile_x, i32 tile_z, const F& height) {
    std::vector<f32> heights;
    for (i32 z = -1; z <= tile_size + 1; ++z) {
        for (i32 x = -1; x <= tile_size + 1; ++x) {
            heights.push_back(height(tile_x * tile_size + x, tile_z * tile_size + z));
        }
    }
    TileDesc desc;
    desc.heights = heights.data();
    const Tile* tile = cook_tile(arena, desc);
    REQUIRE(tile != nullptr);
    return tile;
}

void run(World& world, JobSystem& jobs, u32 steps) {
    for (u32 i = 0; i < steps; ++i) {
        world.step(jobs);
    }
}

bool same(const Vec3& a, const Vec3& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

} // namespace

TEST_CASE(tile_cook_rejects_bad_input) {
    CookArena scope;
    Arena& arena = scope.arena;
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    std::vector<f32> heights(sample_count, 0.0f);
    TileDesc desc;
    desc.heights = heights.data();
    heights[5] = std::numeric_limits<f32>::quiet_NaN();
    REQUIRE(cook_tile(arena, desc) == nullptr);
    heights[5] = 600.0f; // does not fit in u16
    REQUIRE(cook_tile(arena, desc) == nullptr);
    heights[5] = 0.0f;

    ShapeDesc part;
    desc.part_count = 1;
    REQUIRE(cook_tile(arena, desc) == nullptr);
    desc.parts = &part;
    REQUIRE(cook_tile(arena, desc) == nullptr); // no hull
    part.hull = &box;
    part.offset.x = 600.0f;
    REQUIRE(cook_tile(arena, desc) == nullptr);
    part.offset.x = 10.0f;
    part.rotation.w = 0.5f;
    REQUIRE(cook_tile(arena, desc) == nullptr);
    part.rotation.w = 1.0f;
    part.type = ShapeType::sphere;
    REQUIRE(cook_tile(arena, desc) == nullptr);
    REQUIRE_EQ(arena.used(), usize{0});

    part.type = ShapeType::hull;
    const Tile* tile = cook_tile(arena, desc);
    REQUIRE(tile != nullptr);
    REQUIRE_EQ(tile->part_count, 1u);
}

// Even if the bases of neighboring tiles differ, the same height, triangle and edge type on the shared border.
TEST_CASE(tile_edges_match) {
    CookArena scope;
    const auto height = [](i32 x, i32 z) {
        const f32 waves = std::sin(static_cast<f32>(x) * 0.37f) * 3.0f + std::cos(static_cast<f32>(z) * 0.53f) * 2.0f;
        return x == 100 && z == 100 ? -200.3f : waves;
    };
    const Tile* left = cook_at(scope.arena, 0, 0, height);
    const Tile* right = cook_at(scope.arena, 1, 0, height);
    REQUIRE(left->terrain.base != right->terrain.base);
    for (i32 z = -1; z <= tile_size; ++z) {
        for (i32 x = -1; x <= 1; ++x) {
            REQUIRE_EQ(left->terrain.height(tile_size + x, z), right->terrain.height(x, z));
        }
        for (i32 x = -1; x <= 0; ++x) {
            for (u32 second = 0; second < 2; ++second) {
                const u32 row = static_cast<u32>((z + 1) * tile_cells + x + 1);
                const TriangleView a = left->terrain.view((row + static_cast<u32>(tile_size)) * 2 + second);
                const TriangleView b = right->terrain.view(row * 2 + second);
                REQUIRE(same(a.normal, b.normal));
                for (u32 k = 0; k < 3; ++k) {
                    // What is outside the last cell of the map is known in one tile and not in the other.
                    if (a.edges[k] != MeshEdge::open && b.edges[k] != MeshEdge::open) {
                        REQUIRE(a.edges[k] == b.edges[k]);
                        REQUIRE(same(a.across[k], b.across[k]));
                    }
                }
            }
        }
    }
}

TEST_CASE(tile_slots_and_terrain_height) {
    CookArena scope;
    const Tile* slope = cook_at(scope.arena, 0, 0, [](i32 x, i32 z) { return 0.5f * static_cast<f32>(x + 2 * z); });
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(tile_world());
    constexpr f32 nothing = -std::numeric_limits<f32>::infinity();
    REQUIRE(world.set_tile(0, 0, slope));
    REQUIRE_EQ(world.terrain_height(1.0, 1.0), nothing); // in the next step
    REQUIRE(!world.set_tile(16, 0, slope));
    REQUIRE(!world.set_tile(0, -16, slope));
    REQUIRE(world.set_tile(16, 0, nullptr)); // it is not there anyway
    world.step(*jobs);
    REQUIRE_LT(std::abs(world.terrain_height(10.25, 20.75) - 25.875f), 0.001f);
    REQUIRE_LT(std::abs(world.terrain_height(10.75, 20.25) - 25.625f), 0.001f);
    REQUIRE_EQ(world.terrain_height(-0.5, 1.0), nothing);
    REQUIRE_EQ(world.terrain_height(16.0 * tile_size + 1.0, 1.0), nothing);

    // A removal and its replacement in the same step.
    REQUIRE(world.set_tile(0, 0, nullptr));
    REQUIRE(world.set_tile(16, 0, slope));
    world.step(*jobs);
    REQUIRE_EQ(world.terrain_height(1.0, 1.0), nothing);
    REQUIRE_LT(std::abs(world.terrain_height(16.0 * tile_size + 2.0, 0.0) - 1.0f), 0.001f);

    // At most two tiles per step.
    for (i32 x = 1; x <= 3; ++x) {
        REQUIRE(world.set_tile(x, 0, slope));
    }
    world.step(*jobs);
    REQUIRE_GT(world.terrain_height(2.0 * tile_size + 1.0, 1.0), 0.0f);
    REQUIRE_EQ(world.terrain_height(3.0 * tile_size + 1.0, 1.0), nothing);
    world.step(*jobs);
    REQUIRE_GT(world.terrain_height(3.0 * tile_size + 1.0, 1.0), 0.0f);
}

TEST_CASE(missing_tile_suspends_body) {
    CookArena scope;
    const Tile* flat = cook_flat(scope.arena);
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    WorldDesc desc = tile_world();
    desc.allow_sleep = true;
    World world;
    world.init(desc);
    const BodyId moving = test::add_body(world, box, BodyType::dynamic, {20.0, 3.0, 20.0}, test::no_rotation,
                                         {2.0f, -1.0f, 0.0f}, {0.0f, 1.0f, 0.0f});
    const BodyId still = test::add_body(world, box, BodyType::dynamic, {40.0, 0.5, 40.0});
    BodyId parts[samples::physics::ragdoll_parts];
    samples::physics::spawn_ragdoll(world, {60.0, 1.5, 60.0}, test::no_rotation, {1.0f, 0.0f, 0.0f}, parts);
    run(world, *jobs, 60);
    const BodyState held = world.state(moving);
    REQUIRE_EQ(held.position.x, 20.0);
    REQUIRE_EQ(held.position.y, 3.0);
    REQUIRE_EQ(held.velocity.x, 2.0f);
    REQUIRE_EQ(held.velocity.y, -1.0f);
    REQUIRE_EQ(held.angular_velocity.y, 1.0f);
    REQUIRE_EQ(world.state(parts[0]).velocity.x, 1.0f);
    REQUIRE(world.is_awake(moving));
    REQUIRE(!world.is_awake(still));

    REQUIRE(world.set_tile(0, 0, flat));
    world.step(*jobs);
    REQUIRE(world.is_awake(still));
    REQUIRE_LT(world.state(moving).position.y, 3.0);
    for (u32 i = 0; i < 90; ++i) {
        world.step(*jobs);
        // It did not fall while the tile arrived: a fall of one step is 2.7 mm.
        REQUIRE_GT(world.state(still).position.y, 0.498);
    }
    REQUIRE_LT(std::abs(world.state(moving).position.y - 0.5), 0.02);
    REQUIRE_LT(world.state(parts[0]).position.y, 1.4);
    REQUIRE_GT(world.state(parts[0]).position.y, 0.0);

    // When the tile goes again they stay where they are.
    REQUIRE(world.set_tile(0, 0, nullptr));
    world.step(*jobs);
    const f64 height = world.state(parts[0]).position.y;
    run(world, *jobs, 30);
    REQUIRE_EQ(world.state(parts[0]).position.y, height);
}

// A force lasts one step: it does not build up in a body waiting for its tile and fling it later.
TEST_CASE(force_does_not_pile_up_while_suspended) {
    CookArena scope;
    const Tile* empty = cook_tile(scope.arena, TileDesc{});
    REQUIRE(empty != nullptr);
    const Hull box = make_box({0.5f, 0.5f, 0.5f}); // 1,000 kg
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(tile_world());
    const BodyId body = test::add_body(world, box, BodyType::dynamic, {20.0, 50.0, 20.0});
    for (u32 i = 0; i < 30; ++i) {
        world.requests(0, 0).force(body, {60000.0f, 0.0f, 0.0f});
        world.step(*jobs);
    }
    REQUIRE(world.set_tile(0, 0, empty));
    world.step(*jobs);
    REQUIRE_LT(world.state(body).position.y, 50.0);
    REQUIRE_EQ(world.state(body).velocity.x, 0.0f);
    world.requests(0, 0).force(body, {60000.0f, 0.0f, 0.0f});
    world.step(*jobs);
    REQUIRE_LT(std::abs(world.state(body).velocity.x - 1.0f), 1e-3f);
}

// A suspended body stands still, its stored velocity does not enter the events of a body sliding on it.
TEST_CASE(suspended_body_is_still_in_events) {
    CookArena scope;
    const Tile* empty = cook_tile(scope.arena, TileDesc{});
    REQUIRE(empty != nullptr);
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(tile_world());
    REQUIRE(world.set_tile(0, 0, empty));
    world.step(*jobs);
    // The center of the lower one is on a tile that is not loaded, that of the upper one on a loaded one.
    const BodyId held = test::add_body(world, box, BodyType::dynamic, {-0.2, 5.0, 20.0}, test::no_rotation,
                                       {20.0f, 2.0f, 0.0f});
    test::add_body(world, box, BodyType::dynamic, {0.1, 6.0, 20.0}, test::no_rotation, {5.0f, 0.0f, 0.0f});
    for (u32 i = 0; i < 2; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.state(held).velocity.x, 20.0f);
        REQUIRE_EQ(world.events().impact_count, 0u);
        REQUIRE_EQ(world.events().friction_count, 1u);
        const FrictionEvent& friction = world.events().frictions[0];
        REQUIRE_GT(friction.slide_speed, 4.0f);
        REQUIRE_LT(friction.slide_speed, 5.1f);
        REQUIRE_LT(friction.rolling_speed, 5.1f);
    }
}

// The stored velocity of the suspended body is 5 m/s upward, but it stands still itself: the bouncing box on it must
// not shoot off at 2.5 m/s.
TEST_CASE(body_does_not_bounce_off_a_suspended_speed) {
    CookArena scope;
    const Tile* empty = cook_tile(scope.arena, TileDesc{});
    REQUIRE(empty != nullptr);
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(tile_world());
    world.set_material(0, {.friction = 0.6f, .restitution = 0.5f});
    REQUIRE(world.set_tile(0, 0, empty));
    world.step(*jobs);
    // The center of the lower one is on a tile that is not loaded, that of the upper one on a loaded one.
    const BodyId held = test::add_body(world, box, BodyType::dynamic, {-0.2, 5.0, 20.0}, test::no_rotation,
                                       {0.0f, 5.0f, 0.0f});
    const BodyId resting = test::add_body(world, box, BodyType::dynamic, {0.1, 6.0, 20.0});
    for (u32 i = 0; i < 20; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.stats().manifolds, 1u);
        REQUIRE_LT(std::abs(world.state(resting).velocity.y), 0.1f);
    }
    REQUIRE_EQ(world.state(held).position.y, 5.0);
    REQUIRE_EQ(world.state(held).velocity.y, 5.0f);
}

// With its stored velocity the suspended body would go 50 cm per step, but it does not: it must not count as having
// touched the sleeper 40 cm away.
TEST_CASE(suspended_body_lets_its_neighbour_sleep) {
    CookArena scope;
    const Tile* flat = cook_flat(scope.arena);
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    WorldDesc desc = tile_world();
    desc.allow_sleep = true;
    World world;
    world.init(desc);
    REQUIRE(world.set_tile(0, 0, flat));
    const BodyId sleeper = test::add_body(world, box, BodyType::dynamic, {1.1, 0.5, 20.0});
    samples::physics::run_until_asleep(world, *jobs, 200);
    REQUIRE(!world.is_awake(sleeper));
    const BodyId held = test::add_body(world, box, BodyType::dynamic, {-0.3, 0.6, 20.0}, test::no_rotation,
                                       {30.0f, 0.0f, 0.0f});
    for (u32 i = 0; i < 200; ++i) {
        world.step(*jobs);
        REQUIRE(!world.is_awake(sleeper));
    }
    REQUIRE(world.is_awake(held));
    REQUIRE_EQ(world.state(held).velocity.x, 30.0f);
    REQUIRE_EQ(world.state(held).position.x, -0.3);

    // When its tile arrives it goes with its velocity and wakes the sleeper.
    REQUIRE(world.set_tile(-1, 0, flat));
    run(world, *jobs, 2);
    REQUIRE(world.is_awake(sleeper));
}

// A tile that is replaced wakes only the ones on it.
TEST_CASE(tile_swap_keeps_far_bodies) {
    CookArena scope;
    const Tile* first = cook_flat(scope.arena);
    const Tile* second = cook_flat(scope.arena);
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    WorldDesc desc = tile_world();
    desc.allow_sleep = true;
    World world;
    world.init(desc);
    REQUIRE(world.set_tile(0, 0, first));
    REQUIRE(world.set_tile(1, 0, first));
    const BodyId near_body = test::add_body(world, box, BodyType::dynamic, {50.0, 0.5, 50.0});
    const BodyId far_body = test::add_body(world, box, BodyType::dynamic, {tile_size + 50.0, 0.5, 50.0});
    samples::physics::run_until_asleep(world, *jobs, 200);
    REQUIRE_EQ(world.awake_count(), 0u);
    const BodyState before = world.state(far_body);

    REQUIRE(world.set_tile(0, 0, second));
    world.step(*jobs);
    REQUIRE(world.is_awake(near_body));
    REQUIRE(!world.is_awake(far_body));
    samples::physics::run_until_asleep(world, *jobs, 200);
    REQUIRE_LT(std::abs(world.state(near_body).position.y - 0.5), 0.01);
    REQUIRE_EQ(world.state(far_body).position.y, before.position.y);

    // The one on the tile that leaves goes on sleeping.
    REQUIRE(world.set_tile(0, 0, nullptr));
    run(world, *jobs, 10);
    REQUIRE_EQ(world.awake_count(), 0u);
    REQUIRE_LT(std::abs(world.state(near_body).position.y - 0.5), 0.01);
}

TEST_CASE(terrain_hole_is_open) {
    CookArena scope;
    std::vector<u8> materials(cell_count, 0);
    for (i32 z = 10; z < 14; ++z) {
        for (i32 x = 10; x < 14; ++x) {
            materials[static_cast<usize>((z + 1) * tile_cells + x + 1)] = terrain_hole;
        }
    }
    const Tile* tile = cook_flat(scope.arena, materials.data());
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(tile_world());
    REQUIRE(world.set_tile(0, 0, tile));
    const BodyId falling = test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {12.0, 1.0, 12.7});
    // One that enters through the hole and passes below the terrain is not put back on the surface.
    const BodyId entering = test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {12.0, 1.0, 11.3}, test::no_rotation,
                                            {2.0f, 0.0f, 0.0f});
    const BodyId resting = test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {16.0, 1.0, 12.0});
    run(world, *jobs, 90);
    REQUIRE_LT(world.state(falling).position.y, -5.0);
    REQUIRE_GT(world.state(entering).position.x, 14.5);
    REQUIRE_LT(world.state(entering).position.y, -5.0);
    REQUIRE_LT(std::abs(world.state(resting).position.y - 0.5), 0.02);
    REQUIRE_EQ(world.terrain_height(12.0, 12.0), -std::numeric_limits<f32>::infinity());
    REQUIRE_EQ(world.terrain_height(16.0, 12.0), 0.0f);
}

// The center of the ring passes through the hill, but it has no body there: it comes down without being lifted and
// sleeps.
TEST_CASE(ring_falls_around_a_hill) {
    CookArena scope;
    const Tile* hill = cook_at(scope.arena, 0, 0, [](i32 x, i32 z) { return x == 20 && z == 20 ? 1.0f : 0.0f; });
    const Hull bar = make_box({0.2f, 0.2f, 0.75f});
    ShapeDesc bars[8];
    for (u32 i = 0; i < 8; ++i) {
        const f32 angle = static_cast<f32>(i) * 0.785398163f;
        bars[i].hull = &bar;
        bars[i].rotation = test::rotation_about({0.0f, 1.0f, 0.0f}, -angle);
        bars[i].offset = rotate(bars[i].rotation, {1.8f, 0.0f, 0.0f});
    }
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    WorldDesc desc = tile_world();
    desc.allow_sleep = true;
    World world;
    world.init(desc);
    REQUIRE(world.set_tile(0, 0, hill));
    BodyDesc body;
    body.shapes = bars;
    body.shape_count = 8;
    body.position = {20.0, 1.6, 20.0};
    const BodyId ring = world.create_body(body);
    for (u32 i = 0; i < 300 && world.awake_count() != 0; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.stats().lifted_bodies, 0u);
    }
    REQUIRE_EQ(world.awake_count(), 0u);
    REQUIRE_LT(std::abs(world.state(ring).position.y - 0.2), 0.02);
}

// The cells at the border are in the maps of both tiles, only their owner makes the contact.
TEST_CASE(tile_border_contact_is_made_once) {
    CookArena scope;
    const Tile* flat = cook_flat(scope.arena);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(tile_world());
    REQUIRE(world.set_tile(0, 0, flat));
    REQUIRE(world.set_tile(1, 0, flat));
    REQUIRE(world.set_tile(0, 1, flat));
    run(world, *jobs, 2);
    const f64 places[4][2] = {{256.5, 8.2}, {255.5, 20.2}, {8.2, 256.5}, {20.2, 255.5}};
    for (const f64(&place)[2] : places) {
        test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {place[0], 0.5, place[1]});
    }
    for (u32 i = 0; i < 5; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.stats().manifolds, 4u);
        REQUIRE_EQ(world.stats().points, 4u);
    }
}

// It is not off by more than half a step. The cells are not planar: the wrong triangle would give another height.
TEST_CASE(terrain_height_is_the_nearest_step) {
    CookArena scope;
    const auto height = [](i32 x, i32 z) {
        return 2.0f * std::sin(static_cast<f32>(x) * 0.9f + static_cast<f32>(z) * 1.7f);
    };
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(tile_world());
    REQUIRE(world.set_tile(0, 0, cook_at(scope.arena, 0, 0, height)));
    world.step(*jobs);
    const auto error_at = [&world](f64 x, f64 z, f64 expected) {
        return std::abs(static_cast<f64>(world.terrain_height(x, z)) - expected);
    };
    const f64 most = 0.5 * static_cast<f64>(terrain_step) + 1e-5;
    for (i32 z = 0; z < 40; ++z) {
        for (i32 x = 0; x < 40; ++x) {
            const f64 start = static_cast<f64>(height(x, z));
            const f64 along_x = static_cast<f64>(height(x + 1, z));
            const f64 along_z = static_cast<f64>(height(x, z + 1));
            const f64 end = static_cast<f64>(height(x + 1, z + 1));
            REQUIRE_LE(error_at(x, z, start), most);
            REQUIRE_LE(error_at(x + 0.25, z + 0.75, 0.25 * start + 0.5 * along_z + 0.25 * end), most);
            REQUIRE_LE(error_at(x + 0.75, z + 0.25, 0.25 * start + 0.5 * along_x + 0.25 * end), most);
        }
    }
}

// Two tiles are applied per step: the memory of the third is needed for one more step.
TEST_CASE(removed_tile_is_used_until_its_step) {
    CookArena scope;
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(tile_world());
    const Tile* tiles[3] = {};
    for (i32 x = 0; x < 3; ++x) {
        tiles[x] = cook_tile(scope.arena, TileDesc{});
        REQUIRE(tiles[x] != nullptr);
        REQUIRE(!world.is_tile_used(tiles[x]));
        REQUIRE(world.set_tile(x, 0, tiles[x]));
        REQUIRE(world.is_tile_used(tiles[x])); // not placed yet but waiting
    }
    run(world, *jobs, 2);
    for (i32 x = 0; x < 3; ++x) {
        REQUIRE(world.set_tile(x, 0, nullptr));
        REQUIRE(world.is_tile_used(tiles[x]));
    }
    world.step(*jobs);
    REQUIRE(!world.is_tile_used(tiles[0]));
    REQUIRE(!world.is_tile_used(tiles[1]));
    REQUIRE(world.is_tile_used(tiles[2]));
    world.step(*jobs);
    REQUIRE(!world.is_tile_used(tiles[2]));
}

// A static part carries load. One that sticks out of its tile is also found by a body on a neighboring tile without
// terrain.
TEST_CASE(tile_parts_hold_bodies) {
    CookArena scope;
    const Hull slab = make_box({4.0f, 0.5f, 4.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    ShapeDesc parts[2];
    parts[0].hull = &slab;
    parts[0].offset = {20.0f, 1.5f, 20.0f};
    parts[1].hull = &slab;
    parts[1].offset = {static_cast<f32>(tile_size), 1.5f, 20.0f};
    TileDesc desc;
    desc.parts = parts;
    desc.part_count = 2;
    const Tile* with_parts = cook_tile(scope.arena, desc);
    const Tile* empty = cook_tile(scope.arena, TileDesc{});
    REQUIRE(with_parts != nullptr);
    REQUIRE(empty != nullptr);
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(tile_world());
    REQUIRE(world.set_tile(0, 0, with_parts));
    REQUIRE(world.set_tile(1, 0, empty));
    const BodyId inside = test::add_body(world, box, BodyType::dynamic, {20.0, 3.0, 20.0});
    const BodyId across = test::add_body(world, box, BodyType::dynamic, {tile_size + 3.0, 3.0, 20.0});
    const BodyId beside = test::add_body(world, box, BodyType::dynamic, {30.0, 3.0, 20.0});
    run(world, *jobs, 90);
    REQUIRE_LT(std::abs(world.state(inside).position.y - 2.5), 0.01);
    REQUIRE_LT(std::abs(world.state(across).position.y - 2.5), 0.01);
    REQUIRE_LT(world.state(beside).position.y, 0.0);
}

// A pile 100 km from the origin behaves the same as one at the origin.
TEST_CASE(far_tile_behaves_the_same) {
    CookArena scope;
    const Tile* flat = cook_flat(scope.arena);
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World worlds[2];
    std::vector<BodyId> bodies[2];
    const i32 places[2][2] = {{0, 0}, {400, -400}};
    for (u32 i = 0; i < 2; ++i) {
        worlds[i].init(tile_world());
        REQUIRE(worlds[i].set_tile(places[i][0], places[i][1], flat));
        const DVec3 corner{static_cast<f64>(places[i][0]) * tile_size, 0.0, static_cast<f64>(places[i][1]) * tile_size};
        for (u32 row = 0; row < 4; ++row) {
            for (u32 k = 0; k + row < 4; ++k) {
                bodies[i].push_back(test::add_body(worlds[i], box, BodyType::dynamic,
                                                   {corner.x + 20.0 + k + 0.5 * row, 0.55 + 1.02 * row,
                                                    corner.z + 20.0}));
            }
        }
        run(worlds[i], *jobs, 150);
    }
    const f64 shift_x = 400.0 * tile_size;
    for (usize k = 0; k < bodies[0].size(); ++k) {
        const DVec3 a = worlds[0].state(bodies[0][k]).position;
        const DVec3 b = worlds[1].state(bodies[1][k]).position;
        REQUIRE_LE(std::abs(b.x - shift_x - a.x), 0.002);
        REQUIRE_LE(std::abs(b.y - a.y), 0.002);
        REQUIRE_LE(std::abs(b.z + shift_x - a.z), 0.002);
    }
}

// A ragdoll and rubble on terrain: the tile border passes through the middle of the scene.
TEST_CASE(terrain_same_hash_any_workers) {
    CookArena scope;
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    const Tile* valley = samples::physics::cook_valley(scope.arena);
    const u32 stones = test::slow_divisor == 1 ? 300 : 30;
    const u32 ragdolls = test::slow_divisor == 1 ? 30 : 3;
    const u32 steps = test::slow_divisor == 1 ? 150 : 45;
    u64 expected[2] = {};
    for (const u32 worker_count : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        for (u32 scene = 0; scene < 2; ++scene) {
            WorldDesc desc = scene == 0 ? samples::physics::rubble_world() : samples::physics::ragdoll_world();
            desc.has_tiles = true;
            World world;
            world.init(desc);
            if (scene == 0) {
                samples::physics::build_rubble(world, geometry, stones, valley);
            } else {
                samples::physics::build_ragdolls(world, ragdolls, valley);
            }
            u64 hash = 0;
            for (u32 i = 0; i < steps; ++i) {
                world.step(*jobs);
                hash = (hash ^ world.state_hash()) * 0x100000001B3;
            }
            REQUIRE_GT(world.stats().manifolds, 0u);
            REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
            const u32 body_count = scene == 0 ? stones : ragdolls * samples::physics::ragdoll_parts;
            for (u32 body = 0; body < body_count; ++body) {
                const DVec3 place = world.state({body, 1}).position;
                REQUIRE_GT(place.y, static_cast<f64>(world.terrain_height(place.x, place.z)) - 0.3);
            }
            expected[scene] = worker_count == 1 ? hash : expected[scene];
            REQUIRE_EQ(hash, expected[scene]);
        }
        test::progress();
    }
}

// Replacing a tile does not allocate memory in the step either.
TEST_CASE(tile_step_allocates_nothing) {
    CookArena scope;
    const samples::physics::RubbleGeometry geometry = samples::physics::cook_rubble(scope.arena);
    const Tile* valley = samples::physics::cook_valley(scope.arena);
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    WorldDesc desc = samples::physics::rubble_world();
    desc.has_tiles = true;
    World world;
    world.init(desc);
    samples::physics::build_rubble(world, geometry, 50, valley);
    run(world, *jobs, 3);
    const u64 commits = platform::vm_commit_call_count();
    test::require_no_heap([&] {
        for (u32 i = 0; i < 40; ++i) {
            if (i % 10 == 5) {
                (void)world.set_tile(0, 0, i % 20 == 5 ? nullptr : valley);
            }
            world.step(*jobs);
        }
        return world.stats().manifolds != 0;
    });
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
}

CHILD_CASE(child_physics_tile_without_tiles) {
    World world;
    world.init(test::small_world());
    (void)world.set_tile(0, 0, nullptr);
}

TEST_CASE(set_tile_needs_a_tile_world) {
    test::require_child_stops("child_physics_tile_without_tiles", "physics world is not set up for tiles");
}
