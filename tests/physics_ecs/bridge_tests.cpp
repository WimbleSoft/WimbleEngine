#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/ecs/world.h"
#include "wimble/physics/hull.h"
#include "wimble/physics_ecs/bridge.h"

#include <cstring>
#include <vector>

using namespace wimble;
using physics_ecs::BodyRef;

namespace {

struct Scene {
    explicit Scene(const physics::WorldDesc& desc) {
        entities.init({.max_entities = 4096, .max_chunks = 256, .max_archetypes = 32});
        bodies.init(desc);
        bridge.init(entities, bodies);
        shape.hull = &box;
        ground_shape.hull = &ground;
    }

    Entity add(const DVec3& position, physics::BodyType type = physics::BodyType::dynamic) {
        physics::BodyDesc desc;
        desc.type = type;
        desc.position = position;
        desc.shapes = type == physics::BodyType::fixed ? &ground_shape : &shape;
        desc.shape_count = 1;
        return entities.create_entity(Pose{}, BodyRef{}, desc);
    }

    void step(JobSystem& jobs) {
        bridge.before_step(jobs);
        bodies.step(jobs);
        bridge.after_step(jobs);
    }

    void require_exact(Entity entity) {
        const physics::BodyState state = bodies.state(entities.get<BodyRef>(entity).id());
        const Pose& pose = entities.get<Pose>(entity);
        REQUIRE(std::memcmp(pose.position, &state.position, sizeof(pose.position)) == 0);
        REQUIRE(std::memcmp(pose.rotation, &state.rotation, sizeof(pose.rotation)) == 0);
    }

    physics::Hull box = physics::make_box({0.5f, 0.5f, 0.5f});
    physics::Hull ground = physics::make_box({50.0f, 0.5f, 50.0f});
    physics::ShapeDesc shape;
    physics::ShapeDesc ground_shape;
    World entities;
    physics::World bodies;
    physics_ecs::Bridge bridge;
};

} // namespace

TEST_CASE(bridge_pose_is_exact) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    physics::WorldDesc desc = test::small_world();
    desc.allow_sleep = true;
    Scene scene(desc);
    std::vector<Entity> all;
    all.push_back(scene.add({0.0, -0.5, 0.0}, physics::BodyType::fixed));
    for (u32 i = 0; i < 100; ++i) {
        all.push_back(scene.add({(i % 10) * 1.5 - 7.0, 0.6 + 0.01 * i, (i / 10) * 1.5 - 7.0}));
    }
    // They fall, come to rest and sleep: the position of the step in which they fell asleep must have been written too.
    for (u32 i = 0; i < 150; ++i) {
        if (i == 100) {
            const physics::BodyId ground = scene.entities.get<BodyRef>(all[0]).id();
            scene.bodies.requests(0, 0).move(ground, {0.0, -0.75, 0.0}, test::no_rotation);
        }
        scene.step(*jobs);
        for (const Entity entity : all) {
            scene.require_exact(entity);
        }
        if (i == 99) {
            REQUIRE_GT(scene.bodies.stats().sleeping_bodies, 0u);
        }
    }
}

TEST_CASE(dead_entity_removes_body) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    Scene scene(test::small_world());
    std::vector<Entity> all;
    std::vector<physics::BodyId> ids;
    for (u32 i = 0; i < 20; ++i) {
        all.push_back(scene.add({i * 2.0, 0.0, 0.0}));
    }
    scene.step(*jobs);
    for (const Entity entity : all) {
        ids.push_back(scene.entities.get<BodyRef>(entity).id());
    }
    scene.entities.destroy_entity(all[3]);
    scene.entities.destroy_entity(all[11]);
    scene.entities.remove<BodyRef>(all[5]);
    // One created in the same step must not hide the place of the one that died.
    const Entity born = scene.add({0.0, 50.0, 0.0});
    scene.step(*jobs);
    for (u32 i = 0; i < 20; ++i) {
        REQUIRE_EQ(scene.bodies.is_valid(ids[i]), i != 3 && i != 11 && i != 5);
    }
    REQUIRE(scene.bodies.is_valid(scene.entities.get<BodyRef>(born).id()));
    REQUIRE_EQ(scene.bodies.awake_count(), 18u);

    // Adding BodyDesc again creates the body anew.
    physics::BodyDesc desc;
    desc.position = {0.0, 80.0, 0.0};
    desc.shapes = &scene.shape;
    desc.shape_count = 1;
    scene.entities.add(all[0], desc);
    scene.step(*jobs);
    REQUIRE(!scene.bodies.is_valid(ids[0]));
    REQUIRE_GT(scene.entities.get<Pose>(all[0]).position[1], 79.0);
    REQUIRE_EQ(scene.bodies.awake_count(), 18u);
}

// Entities whose body was never created must not make up for the missing bodies in the count.
TEST_CASE(empty_body_refs_do_not_hide_missing_bodies) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    Scene scene(test::small_world());
    for (u32 i = 0; i < 5; ++i) {
        (void)scene.entities.create_entity(Pose{}, BodyRef{});
    }
    const Entity dies = scene.add({0.0, 0.0, 0.0});
    const Entity rebuilt = scene.add({5.0, 0.0, 0.0});
    scene.step(*jobs);
    const physics::BodyId dead_body = scene.entities.get<BodyRef>(dies).id();
    const physics::BodyId old_body = scene.entities.get<BodyRef>(rebuilt).id();
    REQUIRE_EQ(scene.bodies.awake_count(), 2u);

    scene.entities.destroy_entity(dies);
    scene.step(*jobs);
    REQUIRE(!scene.bodies.is_valid(dead_body));
    REQUIRE_EQ(scene.bodies.awake_count(), 1u);

    physics::BodyDesc desc;
    desc.position = {0.0, 80.0, 0.0};
    desc.shapes = &scene.shape;
    desc.shape_count = 1;
    scene.entities.add(rebuilt, desc);
    scene.step(*jobs);
    REQUIRE(!scene.bodies.is_valid(old_body));
    REQUIRE(scene.bodies.is_valid(scene.entities.get<BodyRef>(rebuilt).id()));
    REQUIRE_EQ(scene.bodies.awake_count(), 1u);
}

TEST_CASE(body_desc_creates_in_row_order) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    physics::WorldDesc desc = test::small_world();
    desc.max_bodies = 30;
    Scene scene(desc);
    std::vector<Entity> all;
    for (u32 i = 0; i < 40; ++i) {
        all.push_back(scene.add({i * 2.0, 0.0, 0.0}));
    }
    scene.step(*jobs);
    for (u32 i = 0; i < 40; ++i) {
        const BodyRef ref = scene.entities.get<BodyRef>(all[i]);
        REQUIRE_EQ(ref.generation, i < 30 ? 1u : 0u);
        REQUIRE_EQ(ref.index, i < 30 ? i : 0u);
        REQUIRE_EQ(scene.entities.has<physics::BodyDesc>(all[i]), i >= 30);
    }
    REQUIRE(physics_ecs::entity_of(scene.bodies.user({7, 1})) == all[7]);

    // When there is space one of those waiting gets in.
    scene.entities.destroy_entity(all[4]);
    scene.step(*jobs);
    u32 placed = 0;
    for (u32 i = 30; i < 40; ++i) {
        placed += scene.entities.get<BodyRef>(all[i]).generation != 0 ? 1u : 0u;
    }
    REQUIRE_EQ(placed, 1u);
}
