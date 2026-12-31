#include "memory/no_heap.h"
#include "physics/physics_support.h"
#include "physics/ragdoll.h"
#include "physics/terrain.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/platform.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/cook/mesh_cook.h"
#include "wimble/physics/cook/tile_cook.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <random>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr u32 shots_per_world = 500;
constexpr u32 shot_worlds = test::slow_divisor == 1 ? 20 : 1;
constexpr u32 shot_steps = 20;
constexpr f32 wall_reach = 150.0f; // one that slides sideways at 200 m/s for 0.33 seconds still stays on the wall

enum class Target { box, triangles, terrain };

struct Range {
    Range() {
        REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib}));
        // 10 m squares in the plane x = 0, facing minus x.
        constexpr u32 side = 30;
        std::vector<Vec3> vertices;
        std::vector<u32> indices;
        for (u32 z = 0; z <= side; ++z) {
            for (u32 y = 0; y <= side; ++y) {
                vertices.push_back({0.0f, static_cast<f32>(y) * 10.0f - wall_reach,
                                    static_cast<f32>(z) * 10.0f - wall_reach});
            }
        }
        for (u32 z = 0; z < side; ++z) {
            for (u32 y = 0; y < side; ++y) {
                const u32 corner = z * (side + 1) + y;
                const u32 across = corner + side + 1;
                for (const u32 index : {corner, across, across + 1, corner, across + 1, corner + 1}) {
                    indices.push_back(index);
                }
            }
        }
        mesh = cook_mesh(arena, vertices.data(), static_cast<u32>(vertices.size()), indices.data(),
                         static_cast<u32>(indices.size() / 3));
        REQUIRE(mesh != nullptr);
        valley = samples::physics::cook_valley(arena);
        for (u32 i = 0; i < 8; ++i) {
            const f32 size = 0.05f + 0.03f * static_cast<f32>(i);
            boxes[i] = make_box({size, 0.05f + 0.25f * size, 1.5f * size});
        }
    }

    // 500 bodies in front of the wall or the valley, moving toward it at 10-200 m/s.
    void fill(World& world, JobSystem& jobs, Target target, u32 seed) const {
        WorldDesc desc = test::small_world();
        desc.has_tiles = target == Target::terrain;
        desc.gravity = target == Target::terrain ? desc.gravity : 0.0f;
        world.init(desc);
        ShapeDesc shape;
        BodyDesc wall;
        wall.type = BodyType::fixed;
        wall.shapes = &shape;
        wall.shape_count = 1;
        if (target == Target::box) {
            shape.hull = &slab;
            world.create_body(wall);
        } else if (target == Target::triangles) {
            shape.type = ShapeType::mesh;
            shape.mesh = mesh;
            world.create_body(wall);
        } else {
            samples::physics::place_around_origin(world, valley);
            world.step(jobs);
            world.step(jobs);
        }

        std::mt19937 random(seed);
        for (u32 i = 0; i < shots_per_world; ++i) {
            const f32 across = static_cast<f32>(i % 25) * 1.5f - 18.0f;
            const f32 up = static_cast<f32>(i / 25) * 1.5f - 15.0f;
            const f32 away = test::random_between(random, 0.5f, 2.0f);
            const f32 speed = test::random_between(random, 10.0f, 200.0f);
            Vec3 aim = test::random_vec3(random) * 0.7f;
            DVec3 place{};
            if (target == Target::terrain) {
                aim.y = -1.0f;
                place = {static_cast<f64>(across), 0.0, static_cast<f64>(up)};
                place.y = static_cast<f64>(world.terrain_height(place.x, place.z) + 0.5f + away);
            } else {
                aim.x = 1.0f;
                place = {static_cast<f64>(-0.5f - away), static_cast<f64>(up), static_cast<f64>(across)};
            }
            const Vec3 velocity = normalize(aim) * speed;
            const Vec3 spin = test::random_vec3(random) * 20.0f;
            const Quat rotation = test::random_rotation(random);
            const f32 radius = test::random_between(random, 0.05f, 0.3f);
            const BodyId id =
                i % 3 == 0 ? test::add_body(world, boxes[i % 8], BodyType::dynamic, place, rotation, velocity, spin)
                           : test::add_round(world, radius, i % 3 == 1 ? 0.0f : 0.3f, BodyType::dynamic, place,
                                             rotation, velocity, spin);
            REQUIRE(world.is_valid(id));
        }
    }

    Arena arena;
    Hull slab = make_box({0.02f, wall_reach, wall_reach});
    Hull boxes[8];
    const TriangleMesh* mesh = nullptr;
    const Tile* valley = nullptr;
};

void require_no_crossing(Target target) {
    const Range range;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    u32 swept = 0;
    for (u32 round = 0; round < shot_worlds; ++round) {
        World world;
        range.fill(world, *jobs, target, 100 + round);
        const u32 first = target == Target::terrain ? 0 : 1;
        for (u32 i = 0; i < shot_steps; ++i) {
            world.step(*jobs);
            swept += world.stats().swept_bodies;
            // The step would lift one that passes below: none of them may depend on that.
            REQUIRE_EQ(world.stats().lifted_bodies, 0u);
            for (u32 body = first; target != Target::terrain && body < first + shots_per_world; ++body) {
                REQUIRE_LT(world.state({body, 1}).position.x, 0.0);
            }
        }
        test::progress();
    }
    REQUIRE_GT(swept, shot_worlds * shots_per_world);
}

} // namespace

TEST_CASE(no_tunneling_through_a_box_wall) {
    require_no_crossing(Target::box);
}

TEST_CASE(no_tunneling_through_a_triangle_wall) {
    require_no_crossing(Target::triangles);
}

TEST_CASE(no_tunneling_through_terrain) {
    require_no_crossing(Target::terrain);
}

// A body that is not swept passes the surface in one step, the last resort puts it back. One created below is in a cave
// and goes its way.
TEST_CASE(only_crossing_the_terrain_is_undone) {
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 16 * mib}));
    const std::vector<f32> flat(static_cast<usize>(tile_samples) * tile_samples, 3.0f);
    TileDesc tile;
    tile.heights = flat.data();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    WorldDesc desc = test::small_world();
    desc.has_tiles = true;
    World world;
    world.init(desc);
    REQUIRE(world.set_tile(0, 0, cook_tile(arena, tile)));
    ShapeDesc shape;
    shape.type = ShapeType::sphere;
    shape.radius = 0.5f;
    BodyDesc body;
    body.shapes = &shape;
    body.shape_count = 1;
    body.sweeps = false;
    body.position = {20.0, 4.0, 20.0};
    body.velocity = {0.0f, -100.0f, 0.0f};
    const BodyId crossing = world.create_body(body);
    const BodyId below =
        test::add_round(world, 0.5f, 0.0f, BodyType::dynamic, {40.0, -2.0, 40.0}, test::no_rotation, {0.0f, -4.0f, 0.0f});
    world.step(*jobs);
    REQUIRE_EQ(world.stats().lifted_bodies, 1u);
    REQUIRE_LT(std::abs(world.state(crossing).position.y - 3.5), 0.001);
    REQUIRE_EQ(world.state(crossing).velocity.y, 0.0f);
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.stats().lifted_bodies, 0u);
    }
    REQUIRE_LT(std::abs(world.state(crossing).position.y - 3.5), 0.01);
    REQUIRE_LT(world.state(below).position.y, -6.0);
}

// The end of a dumbbell whose center stands still cannot pass to the other side of a 4 cm slab in its path. The fast
// one turns almost half a turn per step: the slab is on the arc, not on the straight line between the two ends.
TEST_CASE(spinning_arm_stops_at_a_plate) {
    const Hull plate = make_box({0.3f, 0.3f, 0.02f});
    const Quat turn = test::rotation_about({0.0f, 1.0f, 0.0f}, 0.5f);
    const DVec3 place = DVec3{} + rotate(turn, {2.0f, 0.0f, 0.0f});
    const Vec3 ahead = rotate(turn, {0.0f, 0.0f, -1.0f}); // the direction of the end that is at the slab
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (const f32 speed : {60.0f, 180.0f}) {
        World world;
        WorldDesc desc = test::small_world();
        desc.gravity = 0.0f;
        world.init(desc);
        test::add_body(world, plate, BodyType::fixed, place, turn);
        ShapeDesc ends[2];
        for (ShapeDesc& end : ends) {
            end.type = ShapeType::sphere;
            end.radius = 0.1f;
        }
        ends[0].offset = {2.0f, 0.0f, 0.0f};
        ends[1].offset = {-2.0f, 0.0f, 0.0f};
        BodyDesc body;
        body.shapes = ends;
        body.shape_count = 2;
        body.angular_velocity = {0.0f, speed, 0.0f};
        const BodyId id = world.create_body(body);
        for (u32 i = 0; i < 10; ++i) {
            world.step(*jobs);
            const BodyState state = world.state(id);
            const DVec3 end = state.position + rotate(state.rotation, ends[0].offset);
            REQUIRE_LT(dot(to_vec3(end - place), ahead), 0.0f);
            if (i == 0) {
                REQUIRE_EQ(world.stats().swept_bodies, 1u);
            }
        }
    }
}

TEST_CASE(only_fast_bodies_are_swept) {
    const Hull ground = make_box({100.0f, 0.5f, 100.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    ShapeDesc shape;
    shape.material = 1;
    world.set_material(1, {.friction = 0.0f});
    shape.hull = &ground;
    BodyDesc desc;
    desc.shapes = &shape;
    desc.shape_count = 1;
    desc.type = BodyType::fixed;
    desc.position = {0.0, -0.5, 0.0};
    world.create_body(desc);
    shape.hull = &box;
    desc.type = BodyType::dynamic;
    desc.position = {0.0, 0.5, 0.0};
    desc.velocity = {5.0f, 0.0f, 0.0f}; // 8.3 cm per step
    const BodyId slow = world.create_body(desc);
    desc.position = {0.0, 0.5, 5.0};
    desc.velocity = {40.0f, 0.0f, 0.0f};
    const BodyId fast = world.create_body(desc);
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
        REQUIRE_EQ(world.stats().swept_bodies, 1u);
    }
    // A fast body sliding on the ground does not get stuck.
    REQUIRE_LT(std::abs(world.state(slow).position.x - 5.0), 0.01);
    REQUIRE_LT(std::abs(world.state(fast).position.x - 40.0), 0.01);
    REQUIRE_LT(std::abs(world.state(fast).position.y - 0.5), 0.01);
}

TEST_CASE(ragdoll_sweeps_hip_chest_and_head) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    BodyId parts[samples::physics::ragdoll_parts];
    samples::physics::spawn_ragdoll(world, {0.0, 50.0, 0.0}, test::no_rotation, {30.0f, 0.0f, 0.0f}, parts);
    world.step(*jobs);
    REQUIRE_EQ(world.stats().swept_bodies, 3u);
}

TEST_CASE(fast_bodies_same_hash_any_workers) {
    const Range range;
    for (const Target target : {Target::box, Target::triangles, Target::terrain}) {
        u64 expected = 0;
        for (const u32 worker_count : {1u, 2u, 7u, 32u}) {
            test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
            World world;
            range.fill(world, *jobs, target, 7);
            u32 swept = 0;
            for (u32 i = 0; i < (test::slow_divisor == 1 ? shot_steps : 5u); ++i) {
                world.step(*jobs);
                swept += world.stats().swept_bodies;
            }
            REQUIRE_GT(swept, shots_per_world);
            expected = worker_count == 1 ? world.state_hash() : expected;
            REQUIRE_EQ(world.state_hash(), expected);
            test::progress();
        }
    }
}

TEST_CASE(sweeping_step_allocates_nothing) {
    const Range range;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    range.fill(world, *jobs, Target::terrain, 9);
    world.step(*jobs);
    const u64 commits = platform::vm_commit_call_count();
    test::require_no_heap([&] {
        u32 swept = 0;
        for (u32 i = 0; i < 5; ++i) {
            world.step(*jobs);
            swept += world.stats().swept_bodies;
        }
        return swept != 0;
    });
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
}
