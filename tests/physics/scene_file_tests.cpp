#include "physics/drum.h"
#include "physics/ragdoll.h"
#include "physics/rubble.h"
#include "physics/scene_file.h"
#include "physics/scene_world.h"
#include "physics/scenes.h"
#include "physics/terrain.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/file.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

using namespace wimble;
using namespace wimble::physics;
using samples::physics::SceneData;
using samples::physics::SceneWorld;

namespace {

std::string temporary_path() {
    char path[L_tmpnam];
    REQUIRE(std::tmpnam(path) != nullptr);
    return path;
}

SceneData write_and_read(const SceneData& scene) {
    const std::string path = temporary_path();
    REQUIRE(samples::physics::write_scene(path.c_str(), scene));
    SceneData result;
    const bool read = samples::physics::read_scene(path.c_str(), result);
    std::remove(path.c_str());
    REQUIRE(read);
    return result;
}

// Builds the scene without passing it through the file.
void build_directly(std::string_view name, World& world, JobSystem& jobs, Arena& arena) {
    if (name == "S1") {
        world.init(samples::physics::pyramid_world());
        samples::physics::build_pyramids(world, 36, 10);
        return;
    }
    if (name == "S2") {
        world.init(samples::physics::drum_world());
        samples::physics::build_drum(world, samples::physics::cook_rubble(arena), 2000);
        return;
    }
    WorldDesc desc = name == "S3" ? samples::physics::ragdoll_world() : samples::physics::rubble_world();
    desc.has_tiles = true;
    world.init(desc);
    samples::physics::place_around_origin(world, samples::physics::cook_valley(arena));
    // The world built from the file also waits for its tiles before the bodies come.
    world.step(jobs);
    world.step(jobs);
    if (name == "S3") {
        samples::physics::drop_ragdolls(world, 160, true);
    } else {
        samples::physics::drop_stones(world, samples::physics::cook_rubble(arena), 2000, true);
    }
}

std::vector<u64> run(World& world, JobSystem& jobs, u32 steps) {
    std::vector<u64> hashes = {world.state_hash()};
    for (u32 i = 0; i < steps; ++i) {
        world.step(jobs);
        REQUIRE_EQ(world.stats().dropped_pairs, 0u);
        REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
        hashes.push_back(world.state_hash());
    }
    return hashes;
}

// The scene that went through the file ends up with the same bits as the one built directly.
void require_round_trip(const char* name) {
    // In a slow preset a few steps are enough: a difference in the setup shows up in the first hash.
    const u32 steps = test::slow_divisor == 1 ? 150 : 5;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    SceneData made;
    REQUIRE(samples::physics::make_scene(name, made));
    const SceneData scene = write_and_read(made);
    REQUIRE_EQ(std::string_view(scene.header.name), std::string_view(name));
    REQUIRE_EQ(samples::physics::scene_content_id(scene), made.header.content_id);
    REQUIRE_EQ(scene.header.content_id, made.header.content_id);
    test::progress();

    std::vector<u64> from_file;
    {
        const auto world = std::make_unique<SceneWorld>();
        REQUIRE(world->init(scene, *jobs, 4));
        from_file = run(world->world(), *jobs, steps);
    }
    test::progress();

    Arena arena; // must be destroyed after the world
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 16 * mib}));
    const auto world = std::make_unique<World>();
    build_directly(name, *world, *jobs, arena);
    const std::vector<u64> directly = run(*world, *jobs, steps);
    for (usize i = 0; i < directly.size(); ++i) {
        REQUIRE_EQ(from_file[i], directly[i]);
    }
}

} // namespace

TEST_CASE(scene_file_round_trip_s1) {
    require_round_trip("S1");
}

TEST_CASE(scene_file_round_trip_s2) {
    require_round_trip("S2");
}

TEST_CASE(scene_file_round_trip_s3) {
    require_round_trip("S3");
}

TEST_CASE(scene_file_round_trip_s4) {
    require_round_trip("S4");
}

TEST_CASE(scene_variation_zero_changes_nothing) {
    SceneData made;
    REQUIRE(samples::physics::make_scene("S1", made));
    SceneData varied = made;
    samples::physics::vary_scene(varied, 0);
    REQUIRE_EQ(varied.header.content_id, made.header.content_id);
    REQUIRE_EQ(samples::physics::scene_content_id(varied), made.header.content_id);
}

TEST_CASE(scene_variations_move_dynamic_bodies_slightly) {
    for (const char* const name : {"S1", "S2", "S3"}) {
        SceneData made;
        REQUIRE(samples::physics::make_scene(name, made));
        u64 last_id = made.header.content_id;
        for (u32 variation = 1; variation < samples::physics::scene_variations; ++variation) {
            SceneData varied = made;
            samples::physics::vary_scene(varied, variation);
            SceneData again = made;
            samples::physics::vary_scene(again, variation);
            REQUIRE_EQ(varied.header.content_id, again.header.content_id);
            REQUIRE(varied.header.content_id != last_id);
            last_id = varied.header.content_id;

            f64 largest = 0.0;
            const auto offset = [&](u32 body, u32 axis) {
                return varied.bodies[body].position[axis] - made.bodies[body].position[axis];
            };
            for (u32 i = 0; i < made.bodies.size(); ++i) {
                for (u32 axis = 0; axis < 3; ++axis) {
                    const f64 distance = std::abs(offset(i, axis));
                    REQUIRE(distance == 0.0 || made.bodies[i].type == physics_scene::body_dynamic);
                    REQUIRE(distance <= 0.000100001);
                    largest = distance > largest ? distance : largest;
                }
            }
            REQUIRE(largest > 0.00009);
            // The parts of a ragdoll keep their places relative to each other.
            for (const physics_scene::Joint& joint : made.joints) {
                for (u32 axis = 0; axis < 3; ++axis) {
                    REQUIRE(std::abs(offset(joint.body_a, axis) - offset(joint.body_b, axis)) < 1e-12);
                }
            }
        }
    }
}

// A triangle mesh, which S1-S4 do not have: a sphere resting on a floor of two triangles.
TEST_CASE(scene_file_mesh_floor) {
    SceneData scene;
    scene.header.step_seconds = 1.0 / 60.0;
    scene.header.step_count = 60;
    scene.header.gravity = 9.81f;
    scene.materials.push_back({0.6f, 0.0f});
    scene.vertices = {-2.0f, 0.0f, -2.0f, -2.0f, 0.0f, 2.0f, 2.0f, 0.0f, 2.0f, 2.0f, 0.0f, -2.0f};
    scene.indices = {0, 1, 2, 0, 2, 3};
    physics_scene::Geometry floor{};
    floor.kind = physics_scene::geometry_mesh;
    floor.vertex_count = 4;
    floor.index_count = 6;
    physics_scene::Geometry ball{};
    ball.kind = physics_scene::geometry_sphere;
    ball.radius = 0.25f;
    scene.geometries = {floor, ball};
    for (u32 i = 0; i < 2; ++i) {
        physics_scene::Shape shape{};
        shape.geometry = i;
        shape.density = 1000.0f;
        shape.rotation[3] = 1.0f;
        scene.shapes.push_back(shape);
        physics_scene::Body body{};
        body.type = i == 0 ? physics_scene::body_fixed : physics_scene::body_dynamic;
        body.position[1] = i == 0 ? 0.0 : 0.3;
        body.rotation[3] = 1.0f;
        body.first_shape = i;
        body.shape_count = 1;
        scene.bodies.push_back(body);
    }

    const SceneData read = write_and_read(scene);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    const auto world = std::make_unique<SceneWorld>();
    REQUIRE(world->init(read, *jobs, 4));
    (void)run(world->world(), *jobs, 60);
    samples::physics::RecordData record;
    world->append_frame(60, record);
    REQUIRE_EQ(record.poses.size(), usize{2});
    REQUIRE_LT(std::abs(record.poses[1].position[1] - 0.25), 0.003);

    // A broken number does not get through the file.
    scene.indices[5] = 4;
    const std::string path = temporary_path();
    REQUIRE(samples::physics::write_scene(path.c_str(), scene));
    SceneData broken;
    const bool accepted = samples::physics::read_scene(path.c_str(), broken);
    std::remove(path.c_str());
    REQUIRE(!accepted);
}
