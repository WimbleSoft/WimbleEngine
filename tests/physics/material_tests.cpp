#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/cook/mesh_cook.h"
#include "wimble/physics/cook/tile_cook.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/material.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <random>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr u8 asphalt = 1;
constexpr u8 ice = 2;
constexpr f32 asphalt_friction = 0.5f;
constexpr f32 ice_friction = 0.1f;
constexpr f32 slide_speed = 5.0f; // 8.3 cm per step, below the sweep limit

struct MaterialArena {
    MaterialArena() { REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib})); }
    Arena arena;
};

// The box's own material is number 0: with the minimum rule the coefficient of the contact is that of the ground.
void set_grounds(World& world) {
    world.set_material(asphalt, {.friction = asphalt_friction, .friction_combine = MaterialCombine::minimum});
    world.set_material(ice, {.friction = ice_friction, .friction_combine = MaterialCombine::minimum});
}

// material_at(x, z) is the material of the cell.
template <class F>
const Tile* cook_flat_tile(Arena& arena, const F& material_at) {
    const std::vector<f32> heights(static_cast<usize>(tile_samples) * tile_samples, 0.0f);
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
    return tile;
}

void init_on_tile(World& world, JobSystem& jobs, const Tile* tile) {
    WorldDesc desc = test::small_world();
    desc.has_tiles = true;
    world.init(desc);
    set_grounds(world);
    REQUIRE(world.set_tile(0, 0, tile));
    world.step(jobs); // the tile arrives at the start of the step
}

// The path a flat box sliding on the surface in the +z direction travels until it stops.
f64 slide(World& world, JobSystem& jobs, const Hull& box, f64 x, f64 z) {
    const BodyId id = test::add_body(world, box, BodyType::dynamic, {x, static_cast<f64>(box.bounds_extent.y), z},
                                     test::no_rotation, {0.0f, 0.0f, slide_speed});
    for (u32 i = 0; i < 600 && length(world.state(id).velocity) > 0.01f; ++i) {
        world.step(jobs);
    }
    const BodyState end = world.state(id);
    REQUIRE_LE(length(end.velocity), 0.01f);
    REQUIRE_LT(std::abs(end.position.x - x), 0.3);
    return end.position.z - z;
}

f64 expected_slide(f32 friction) {
    return static_cast<f64>(slide_speed * slide_speed / (2.0f * friction * WorldDesc{}.gravity));
}

void require_near(f64 value, f64 expected, f64 tolerance) {
    REQUIRE_LT(std::abs(value - expected), tolerance * expected);
}

} // namespace

TEST_CASE(material_table_combines) {
    struct Case {
        MaterialCombine rule;
        f32 friction;
        f32 restitution;
    };
    // 0.4 with 0.9 and 0.2 with 0.8. The order is the precedence of the rules.
    constexpr Case cases[] = {{MaterialCombine::geometric_mean, 0.6f, 0.4f},
                              {MaterialCombine::average, 0.65f, 0.5f},
                              {MaterialCombine::minimum, 0.4f, 0.2f},
                              {MaterialCombine::multiply, 0.36f, 0.16f},
                              {MaterialCombine::maximum, 0.9f, 0.8f}};
    for (u32 i = 0; i < 5; ++i) {
        for (u32 j = 0; j < 5; ++j) {
            const Material a{0.4f, 0.2f, cases[i].rule, cases[j].rule};
            const Material b{0.9f, 0.8f, cases[j].rule, cases[i].rule};
            const Case& winner = cases[i > j ? i : j];
            const SurfaceMaterial mixed = combine(a, b);
            REQUIRE_LT(std::abs(mixed.friction - winner.friction), 1e-6f);
            REQUIRE_LT(std::abs(mixed.restitution - winner.restitution), 1e-6f);
        }
    }
    const SurfaceMaterial plain = combine(Material{}, Material{.friction = 0.6f, .restitution = 0.3f});
    REQUIRE_LT(std::abs(plain.friction - 0.6f), 1e-6f);
    REQUIRE_EQ(plain.restitution, 0.3f);
}

TEST_CASE(slide_distance_changes_with_the_cell) {
    MaterialArena scope;
    const Hull box = make_box({0.5f, 0.25f, 0.5f});
    const Tile* tile = cook_flat_tile(scope.arena, [](i32 x, i32) { return x < 100 ? asphalt : ice; });
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    init_on_tile(world, *jobs, tile);
    require_near(slide(world, *jobs, box, 50.3, 20.3), expected_slide(asphalt_friction), 0.03);
    require_near(slide(world, *jobs, box, 150.3, 20.3), expected_slide(ice_friction), 0.03);
}

TEST_CASE(box_on_a_material_border) {
    MaterialArena scope;
    const Hull box = make_box({0.5f, 0.25f, 0.5f});
    const Tile* tile = cook_flat_tile(scope.arena, [](i32 x, i32) { return x < 100 ? asphalt : ice; });
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    init_on_tile(world, *jobs, tile);
    // Which side the four points are on can change from step to step, the value is still between the two.
    const f64 distance = slide(world, *jobs, box, 100.0, 20.3);
    REQUIRE_GT(distance, 1.15 * expected_slide(asphalt_friction));
    REQUIRE_LT(distance, 0.85 * expected_slide(ice_friction));
}

TEST_CASE(triangle_materials_change_friction) {
    MaterialArena scope;
    const Vec3 vertices[6] = {{-20.0f, 0.0f, -10.0f}, {0.0f, 0.0f, -10.0f}, {20.0f, 0.0f, -10.0f},
                              {-20.0f, 0.0f, 40.0f},  {0.0f, 0.0f, 40.0f},  {20.0f, 0.0f, 40.0f}};
    const u32 indices[12] = {0, 3, 1, 1, 3, 4, 1, 4, 2, 2, 4, 5};
    const u8 materials[4] = {asphalt, asphalt, ice, ice};
    ShapeDesc ground;
    ground.type = ShapeType::mesh;
    ground.mesh = cook_mesh(scope.arena, vertices, 6, indices, 4, materials);
    REQUIRE(ground.mesh != nullptr);

    const Hull box = make_box({0.5f, 0.25f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    set_grounds(world);
    BodyDesc body;
    body.type = BodyType::fixed;
    body.shapes = &ground;
    body.shape_count = 1;
    world.create_body(body);
    world.step(*jobs);

    for (const u8 material : {asphalt, ice}) {
        const f64 x = material == asphalt ? -10.0 : 10.0;
        Ray ray;
        ray.origin = {x, 1.0, 0.0};
        ray.direction = {0.0f, -1.0f, 0.0f};
        Hit hit;
        world.raycast(&ray, &hit, 1);
        REQUIRE(hit.hit);
        REQUIRE_EQ(hit.material, material);

        const BodyId id = test::add_body(world, box, BodyType::dynamic, {x, 0.25, 0.0}, test::no_rotation,
                                         {0.0f, 0.0f, slide_speed});
        world.step(*jobs);
        world.step(*jobs);
        REQUIRE_EQ(world.events().friction_count, 1u);
        REQUIRE_EQ(world.events().frictions[0].material_a, material);
        REQUIRE_EQ(world.events().frictions[0].material_b, u8{0});
        world.destroy_body(id);

        require_near(slide(world, *jobs, box, x, 0.0),
                     expected_slide(material == asphalt ? asphalt_friction : ice_friction), 0.03);
    }
}

TEST_CASE(material_change_applies_next_step) {
    constexpr u8 changing = 1;
    constexpr u8 smooth = 2;
    const Hull ground = make_box({50.0f, 0.5f, 50.0f});
    const Hull box = make_box({0.5f, 0.25f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    WorldDesc desc = test::small_world();
    desc.allow_sleep = true;
    World world;
    world.init(desc);
    world.set_material(changing, {.friction = 0.0f});
    world.set_material(smooth, {.friction = 0.0f});
    const BodyId base = test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    // 5 mm per step: a speed at which the surface is not recomputed in most steps.
    const BodyId id =
        test::add_body(world, box, BodyType::dynamic, {0.0, 0.25, 0.0}, test::no_rotation, {0.0f, 0.0f, 0.3f});
    world.set_body_material(id, changing);
    for (u32 i = 0; i < 10; ++i) {
        world.step(*jobs);
    }
    REQUIRE_LT(std::abs(world.state(id).velocity.z - 0.3f), 1e-3f);

    world.set_material(changing, {.friction = 0.5f, .friction_combine = MaterialCombine::minimum});
    world.step(*jobs);
    const f32 slowed = world.state(id).velocity.z;
    const f32 loss = 0.5f * WorldDesc{}.gravity * step_dt;
    REQUIRE_LT(std::abs(0.3f - slowed - loss), 0.05f * loss);

    world.set_body_material(id, smooth);
    world.step(*jobs);
    REQUIRE_LT(std::abs(world.state(id).velocity.z - slowed), 1e-3f);

    // The table does not wake a sleeper, changing the ground's number wakes the one on it.
    world.set_velocity(id, {}, {});
    for (u32 i = 0; i < 200 && world.is_awake(id); ++i) {
        world.step(*jobs);
    }
    REQUIRE(!world.is_awake(id));
    world.set_material(smooth, {.friction = 0.2f});
    world.step(*jobs);
    REQUIRE(!world.is_awake(id));
    world.set_body_material(base, changing);
    world.step(*jobs);
    REQUIRE(world.is_awake(id));
}

TEST_CASE(material_same_hash_any_workers) {
    // Smaller in the slow preset: the boxes still touch, and both materials change while the scene runs.
    constexpr bool is_slow = test::slow_divisor != 1;
    constexpr u32 side = is_slow ? 6 : 12;
    constexpr u32 steps = is_slow ? 30 : 150;
    constexpr u32 table_change = is_slow ? 10 : 50;
    constexpr u32 body_change = is_slow ? 16 : 80;
    MaterialArena scope;
    const Hull box = make_box({0.5f, 0.25f, 0.4f});
    const Tile* tile = cook_flat_tile(scope.arena, [](i32 x, i32 z) { return (x + z) % 2 == 0 ? asphalt : ice; });
    u64 expected = 0;
    for (const u32 workers : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers});
        World world;
        init_on_tile(world, *jobs, tile);
        std::mt19937 random(7);
        std::vector<BodyId> bodies;
        for (u32 i = 0; i < side * side; ++i) {
            const Vec3 push = test::random_vec3(random) * 4.0f;
            bodies.push_back(test::add_body(world, box, BodyType::dynamic,
                                            {20.0 + 1.3 * (i % side), 0.3 + 0.6 * (i % 3), 20.0 + 1.3 * (i / side)},
                                            test::no_rotation, {push.x, 0.0f, push.z}));
        }
        for (u32 step = 0; step < steps; ++step) {
            if (step == table_change) {
                world.set_material(ice, {.friction = 0.9f, .restitution = 0.4f});
            }
            if (step == body_change) {
                world.set_body_material(bodies[5], ice);
            }
            world.step(*jobs);
        }
        const u64 hash = world.state_hash();
        expected = workers == 1 ? hash : expected;
        REQUIRE_EQ(hash, expected);
    }
}

CHILD_CASE(child_material_shape_outside) {
    const Hull box = make_box({1.0f, 1.0f, 1.0f});
    World world;
    world.init(test::small_world());
    ShapeDesc shape;
    shape.hull = &box;
    shape.material = test::opaque(u8{255});
    BodyDesc body;
    body.shapes = &shape;
    body.shape_count = 1;
    world.create_body(body);
}

CHILD_CASE(child_material_table_outside) {
    World world;
    world.init(test::small_world());
    world.set_material(test::opaque(u8{255}), {});
}

CHILD_CASE(child_material_body_outside) {
    const Hull box = make_box({1.0f, 1.0f, 1.0f});
    World world;
    world.init(test::small_world());
    world.set_body_material(test::add_body(world, box, BodyType::dynamic, {}), test::opaque(u8{255}));
}

CHILD_CASE(child_material_triangle_outside) {
    MaterialArena scope;
    const Vec3 vertices[3] = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}};
    const u32 indices[3] = {0, 1, 2};
    const u8 material = test::opaque(u8{255});
    (void)cook_mesh(scope.arena, vertices, 3, indices, 1, &material);
}

TEST_CASE(bad_material_checks) {
    test::require_child_stops("child_material_shape_outside", "material 255 is outside the table");
    test::require_child_stops("child_material_table_outside", "material 255 is outside the table");
    test::require_child_stops("child_material_body_outside", "material 255 is outside the table");
    test::require_child_stops("child_material_triangle_outside", "material 255 of triangle 0 is outside the table");
}
