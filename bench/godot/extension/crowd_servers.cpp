#include "crowd_servers.h"

#include "process_meter.h"
#include "state_file.h"

#include <godot_cpp/core/class_db.hpp>

#include <algorithm>

namespace crowd_bench {

namespace {

constexpr u32 block_agents = 256;
// The grid's work per agent is tiny, smaller parts are not worth the cost of distributing them.
constexpr u32 min_part_blocks = 4;

constexpr u32 divide_up(u32 value, u32 divisor) {
    return (value + divisor - 1) / divisor;
}

} // namespace

void CrowdServers::setup(int64_t agent_count, int64_t thread_count) {
    agent_count_ = static_cast<u32>(agent_count);
    side_ = side_of(agent_count_);
    block_count_ = divide_up(agent_count_, block_agents);
    if (thread_count > 1) {
        pool_ = godot::WorkerThreadPool::get_singleton();
        const u32 part_blocks = std::max(min_part_blocks, divide_up(block_count_, Grid::max_parts));
        part_agents_ = part_blocks * block_agents;
        part_count_ = divide_up(block_count_, part_blocks);
    } else {
        part_agents_ = agent_count_;
        part_count_ = 1;
    }
    grid_.init(agent_count_, side_, part_count_);

    positions_.reserve(agent_count_);
    goals_.reserve(agent_count_);
    preferred_speeds_.reserve(agent_count_);
    for (u32 i = 0; i < agent_count_; ++i) {
        positions_.push_back(start_of(i, side_));
        goals_.push_back(goal_of(i, 0, side_));
        preferred_speeds_.push_back(preferred_speed_of(i));
    }
    velocities_.assign(agent_count_, Vec2{0.0f, 0.0f});
    goal_counts_.assign(agent_count_, 0);
    matrices_.assign(agent_count_, Matrix{{1.0f, 0.0f, 0.0f, 0.0f,   //
                                           0.0f, 1.0f, 0.0f, 0.0f,   //
                                           0.0f, 0.0f, 1.0f, 0.0f}});
}

template <void (CrowdServers::*Phase)(u32)>
void CrowdServers::run(u32 count) {
    if (pool_ == nullptr || count == 1) {
        for (u32 i = 0; i < count; ++i) {
            (this->*Phase)(i);
        }
        return;
    }
    const u64 start = process_meter::now_ns();
    const auto call = [](void* self, uint32_t index) { (static_cast<CrowdServers*>(self)->*Phase)(index); };
    const godot::WorkerThreadPool::GroupID group =
        pool_->add_native_group_task(call, this, static_cast<int>(count), -1, true);
    pool_->wait_for_group_task_completion(group);
    pooled_ns_ += process_meter::now_ns() - start;
}

void CrowdServers::_physics_process(double) {
    const u64 start = process_meter::now_ns();
    pooled_ns_ = 0;
    if (part_count_ == 1) {
        grid_.build(positions_.data());
    } else {
        run<&CrowdServers::count_part>(part_count_);
        grid_.place();
        run<&CrowdServers::scatter_part>(part_count_);
        run<&CrowdServers::sort_band>(grid_.band_count());
    }
    run<&CrowdServers::update_block>(block_count_);
    serial_ns_ = static_cast<int64_t>(process_meter::now_ns() - start - pooled_ns_);
}

u32 CrowdServers::part_size(u32 part) const {
    return std::min(part_agents_, agent_count_ - part * part_agents_);
}

void CrowdServers::count_part(u32 part) {
    grid_.count(part, positions_.data() + usize{part} * part_agents_, part_size(part));
}

void CrowdServers::scatter_part(u32 part) {
    grid_.scatter(part, positions_.data() + usize{part} * part_agents_, part_size(part));
}

void CrowdServers::sort_band(u32 band) {
    grid_.sort_band(band);
}

// Steps 2-7 in one pass: neighbors are read from the copy in the grid, so positions can change in place.
void CrowdServers::update_block(u32 block) {
    const u32 begin = block * block_agents;
    const u32 end = std::min(begin + block_agents, agent_count_);
    for (u32 i = begin; i < end; ++i) {
        const Vec2 velocity = steered(grid_, positions_[i], goals_[i], preferred_speeds_[i], velocities_[i]);
        const Vec2 position = moved(positions_[i], velocity, side_);
        velocities_[i] = velocity;
        positions_[i] = position;
        if (reached(position, goals_[i])) {
            const u32 goal_count = goal_counts_[i] + 1;
            goal_counts_[i] = goal_count;
            goals_[i] = goal_of(i, goal_count, side_);
        }

        const f32 speed = length(velocity);
        if (speed >= min_turning_speed) {
            const f32 forward_x = velocity.x / speed;
            const f32 forward_z = velocity.z / speed;
            matrices_[i] = {{forward_z, 0.0f, forward_x, position.x, //
                             0.0f, 1.0f, 0.0f, 0.0f,                 //
                             -forward_x, 0.0f, forward_z, position.z}};
        } else {
            matrices_[i].values[3] = position.x;
            matrices_[i].values[11] = position.z;
        }
    }
}

bool CrowdServers::write_state(const godot::String& path) const {
    std::vector<StateRecord> records;
    records.reserve(agent_count_);
    for (u32 i = 0; i < agent_count_; ++i) {
        records.push_back({positions_[i].x, positions_[i].z, goals_[i].x, goals_[i].z, goal_counts_[i]});
    }
    return write_records(path, records);
}

void CrowdServers::_bind_methods() {
    using godot::ClassDB;
    using godot::D_METHOD;
    ClassDB::bind_method(D_METHOD("setup", "agent_count", "thread_count"), &CrowdServers::setup);
    ClassDB::bind_method(D_METHOD("write_state", "path"), &CrowdServers::write_state);
    ClassDB::bind_method(D_METHOD("serial_ns"), &CrowdServers::serial_ns);
}

} // namespace crowd_bench
