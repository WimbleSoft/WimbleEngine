#pragma once

#include "crowd/components.h"
#include "crowd/grid.h"
#include "wimble/core/types.h"
#include "wimble/ecs/schedule.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"

namespace wimble::crowd {

// The crowd scene in docs/stage-1.md. The result is the same bit for bit whatever the number of workers.
class Simulation {
public:
    static constexpr u32 system_count = 3;
    static constexpr const char* system_names[system_count] = {"grid", "steer", "move"};
    // Up to this number 2 * N is not rounded in float32.
    static constexpr u32 max_agents = 1u << 23;

    // Everything that depends on the agent count is set up in spawn: the benchmark reads the memory baseline between
    // the two.
    // jobs must outlive this.
    void init(JobSystem& jobs);
    // Once.
    void spawn(u32 agent_count);

    // From a worker of jobs.
    void step();

    // The side of the area, meters. After spawn.
    [[nodiscard]] f32 side() const { return side_; }

    // The times of the last step, system < system_count.
    [[nodiscard]] SystemTimes system_times(u32 system) const;

    // The bits of the position, velocity, goal and goal counter, in agent number order.
    [[nodiscard]] u64 digest();
    // An array of StateRecord, in agent number order. False if the file cannot be written.
    [[nodiscard]] bool write_state(const char* path);

    // Between steps. Agents cannot be added or removed.
    [[nodiscard]] World& world() { return world_; }

private:
    Arena storage_;
    Grid grid_;
    World world_;
    Schedule schedule_;
    SystemId systems_[system_count] = {};
    u32 agent_count_ = 0;
    f32 side_ = 0.0f;
};

} // namespace wimble::crowd
