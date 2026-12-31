#include "wimble/physics_ecs/bridge.h"

#include "wimble/core/assert.h"
#include "wimble/ecs/component.h"
#include "wimble/memory/budget.h"

namespace wimble::physics_ecs {

namespace {

constexpr usize write_grain = 64;

} // namespace

void Bridge::init(World& entities, physics::World& bodies) {
    WIMBLE_CHECK(entities_ == nullptr, "physics bridge is already initialized");
    entities_ = &entities;
    bodies_ = &bodies;
    register_component<Pose>("pose");
    register_component<BodyRef>("physics.body_ref");
    register_component<HasBody>("physics.has_body");
    register_component<physics::BodyDesc>("physics.body_desc");
    pending_ = entities.query<const physics::BodyDesc, With<Pose, BodyRef>>();
    linked_ = entities.query<const BodyRef, With<HasBody>, Without<physics::BodyDesc>>();

    // The physics budget is full, this list is from that of the ECS.
    born_capacity_ = bodies.desc().max_bodies;
    const usize bytes = born_capacity_ * sizeof(Entity);
    check_memory(memory_.init({.tag = MemoryTag::ecs, .reserve_bytes = bytes}), MemoryTag::ecs, bytes);
    born_ = memory_.alloc_array<Entity>(born_capacity_);
    check_memory(born_ != nullptr, MemoryTag::ecs, bytes);
}

void Bridge::before_step(JobSystem&) {
    remove_bodies();
    create_bodies();
}

// Looking at all bodies to find the dead ones is needed only when the counts do not match.
void Bridge::remove_bodies() {
    const usize linked = linked_.entity_count();
    usize missing = body_count_ > linked ? body_count_ - linked : 0;
    body_count_ -= missing;
    const u32 end = bodies_->body_end();
    for (u32 index = 0; index < end && missing != 0; ++index) {
        const physics::BodyId id = bodies_->body_at(index);
        if (id.generation != 0 && !entities_->is_alive(entity_of(bodies_->user(id)))) {
            bodies_->destroy_body(id);
            --missing;
        }
    }
    // The entities of the rest are alive: their BodyRef was removed or their BodyDesc was added again.
    for (u32 index = 0; index < end && missing != 0; ++index) {
        const physics::BodyId id = bodies_->body_at(index);
        if (id.generation == 0) {
            continue;
        }
        const Entity entity = entity_of(bodies_->user(id));
        const bool has_ref = entities_->has<BodyRef>(entity);
        if (has_ref && !entities_->has<physics::BodyDesc>(entity)) {
            continue;
        }
        bodies_->destroy_body(id);
        --missing;
        if (has_ref) {
            entities_->get<BodyRef>(entity) = {};
        }
        entities_->remove<HasBody>(entity);
    }
}

void Bridge::create_bodies() {
    if (pending_.entity_count() == 0) {
        return;
    }
    // An entity whose body is created moves, so the list is taken beforehand. What does not fit is left for the next
    // step.
    u32 count = 0;
    entities_->for_each(pending_, [&](Entity entity, const physics::BodyDesc&) {
        if (count < born_capacity_) {
            born_[count++] = entity;
        }
    });
    for (u32 i = 0; i < count; ++i) {
        physics::BodyDesc desc = entities_->get<physics::BodyDesc>(born_[i]);
        desc.user = user_of(born_[i]);
        const physics::BodyId id = bodies_->create_body(desc);
        if (id.generation == 0) {
            continue;
        }
        entities_->get<BodyRef>(born_[i]) = {id.index, id.generation};
        write_pose(id.index);
        entities_->add<HasBody>(born_[i]);
        entities_->remove<physics::BodyDesc>(born_[i]);
        ++body_count_;
    }
}

void Bridge::write_pose(u32 body) {
    const physics::BodyId id = bodies_->body_at(body);
    if (id.generation == 0) {
        return;
    }
    const Entity entity = entity_of(bodies_->user(id));
    if (!entities_->is_alive(entity)) {
        return; // died after before_step
    }
    const physics::BodyState state = bodies_->state(id);
    Pose& pose = entities_->get<Pose>(entity);
    pose.position[0] = state.position.x;
    pose.position[1] = state.position.y;
    pose.position[2] = state.position.z;
    pose.rotation[0] = state.rotation.x;
    pose.rotation[1] = state.rotation.y;
    pose.rotation[2] = state.rotation.z;
    pose.rotation[3] = state.rotation.w;
}

void Bridge::after_step(JobSystem& jobs) {
    const usize awake = bodies_->awake_count();
    const usize count = awake + bodies_->new_sleeper_count();
    jobs.parallel_for(count, write_grain, [this, awake](usize begin, usize end, u32) {
        for (usize i = begin; i < end; ++i) {
            write_pose(i < awake ? bodies_->awake_bodies()[i] : bodies_->new_sleepers()[i - awake]);
        }
    });
    bodies_->for_each_placed([this](u32 body) { write_pose(body); });
}

} // namespace wimble::physics_ecs
