#include "crowd_nodes.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/memory.hpp>
#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

namespace crowd_bench {

namespace {

// After the start node of the measurement (-1000), before the agents (0).
constexpr int32_t manager_priority = -500;

} // namespace

void CrowdAgent::setup(const Grid& grid, u32 agent, f32 side) {
    grid_ = &grid;
    agent_ = agent;
    side_ = side;
    preferred_speed_ = preferred_speed_of(agent);
    goal_ = goal_of(agent, 0, side);
    const Vec2 start = start_of(agent, side);
    set_position(godot::Vector3(start.x, 0.0f, start.z));
}

void CrowdAgent::_physics_process(double) {
    const Vec2 position = ground_position();
    velocity_ = steered(*grid_, position, goal_, preferred_speed_, velocity_);
    const Vec2 next = moved(position, velocity_, side_);
    if (reached(next, goal_)) {
        ++goal_count_;
        goal_ = goal_of(agent_, goal_count_, side_);
    }

    const godot::Vector3 origin(next.x, 0.0f, next.z);
    const f32 speed = length(velocity_);
    if (speed >= min_turning_speed) {
        const f32 forward_x = velocity_.x / speed;
        const f32 forward_z = velocity_.z / speed;
        const godot::Basis basis(forward_z, 0.0f, forward_x, //
                                 0.0f, 1.0f, 0.0f,           //
                                 -forward_x, 0.0f, forward_z);
        set_transform(godot::Transform3D(basis, origin));
    } else {
        set_position(origin);
    }
}

Vec2 CrowdAgent::ground_position() const {
    const godot::Vector3 position = get_position();
    return {position.x, position.z};
}

StateRecord CrowdAgent::record() const {
    const Vec2 position = ground_position();
    return {position.x, position.z, goal_.x, goal_.z, goal_count_};
}

void CrowdNodes::setup(int64_t agent_count) {
    const u32 count = static_cast<u32>(agent_count);
    const f32 side = side_of(count);
    set_physics_process_priority(manager_priority);
    grid_.init(count, side, 1);
    positions_.resize(count);
    agents_.reserve(count);
    for (u32 i = 0; i < count; ++i) {
        CrowdAgent* const agent = memnew(CrowdAgent);
        agent->setup(grid_, i, side);
        add_child(agent);
        agents_.push_back(agent);
    }
}

void CrowdNodes::_physics_process(double) {
    for (usize i = 0; i < agents_.size(); ++i) {
        positions_[i] = agents_[i]->ground_position();
    }
    grid_.build(positions_.data());
}

bool CrowdNodes::write_state(const godot::String& path) const {
    std::vector<StateRecord> records;
    records.reserve(agents_.size());
    for (const CrowdAgent* const agent : agents_) {
        records.push_back(agent->record());
    }
    return write_records(path, records);
}

void CrowdNodes::_bind_methods() {
    using godot::ClassDB;
    using godot::D_METHOD;
    ClassDB::bind_method(D_METHOD("setup", "agent_count"), &CrowdNodes::setup);
    ClassDB::bind_method(D_METHOD("write_state", "path"), &CrowdNodes::write_state);
}

} // namespace crowd_bench
