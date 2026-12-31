#pragma once

#include "wimble/ecs/entity.h"
#include "wimble/ecs/query.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/math/pose.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

namespace wimble::physics_ecs {

// The entity's body. If generation is 0 there is none yet.
struct BodyRef {
    u32 index = 0;
    u32 generation = 0;

    [[nodiscard]] physics::BodyId id() const { return {index, generation}; }
};

// Only the bridge adds and removes it: an entity with an empty BodyRef must not hide that one is missing because it
// died.
struct HasBody {};

// The user field in the events. 0 (a tile) gives an invalid entity.
[[nodiscard]] inline u64 user_of(Entity entity) {
    return (static_cast<u64>(entity.generation) << 32) | entity.index;
}
[[nodiscard]] inline Entity entity_of(u64 user) {
    return {static_cast<u32>(user), static_cast<u32>(user >> 32)};
}

// An entity is created with Pose, BodyRef and physics::BodyDesc. When the bridge creates the body it fills BodyRef and
// removes BodyDesc; if there is no space in the physics world BodyDesc stays and it is tried again every step. Adding
// BodyDesc again creates the body anew, removing BodyRef removes it. The shapes BodyDesc points to must live until the
// body is created.
//
// In the bridge's world all bodies are created and removed by the bridge, and only the bridge writes the Pose of an
// entity with a body. Both calls are made outside the systems, right before and right after the step.
class Bridge {
public:
    // Both worlds must be initialized and must outlive the bridge.
    void init(World& entities, physics::World& bodies);
    // The dead are in body number order, the new ones in row order. If there are neither, the cost does not depend on
    // the number of sleeping bodies.
    void before_step(JobSystem& jobs);
    // Touches only bodies whose position may have changed.
    void after_step(JobSystem& jobs);

private:
    void remove_bodies();
    void create_bodies();
    void write_pose(u32 body);

    World* entities_ = nullptr;
    physics::World* bodies_ = nullptr;
    Arena memory_;
    Entity* born_ = nullptr;
    u32 born_capacity_ = 0;
    usize body_count_ = 0;
    Query<const physics::BodyDesc, With<Pose, BodyRef>> pending_;
    Query<const BodyRef, With<HasBody>, Without<physics::BodyDesc>> linked_;
};

} // namespace wimble::physics_ecs
