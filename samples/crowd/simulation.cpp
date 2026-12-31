#include "crowd/simulation.h"

#include "crowd/random.h"
#include "crowd/state.h"
#include "wimble/core/assert.h"
#include "wimble/core/file.h"
#include "wimble/memory/budget.h"

#include <bit>
#include <cmath>

namespace wimble::crowd {

namespace {

constexpr usize storage_reserve_bytes = 256 * mib;

constexpr f32 time_step = 1.0f / 60.0f;
constexpr f32 interaction_radius = Grid::cell_size;
constexpr f32 push_strength = 4.0f;
constexpr f32 max_speed = 2.5f;
constexpr f32 goal_radius = 1.0f;
constexpr f32 min_turning_speed = 1e-6f;
constexpr f32 response = 8.0f * time_step < 1.0f ? 8.0f * time_step : 1.0f;

// Chunks per job. A chunk is about 180 agents, steering costs much more per agent than the others.
constexpr usize min_grid_part_chunks = 4;
constexpr usize steer_grain = 1;
constexpr usize move_grain = 4;

Goal goal_of(u32 agent, u32 goal_count, f32 side) {
    return {random_unit(agent, 3 + 2 * goal_count) * side, random_unit(agent, 4 + 2 * goal_count) * side};
}

f32 clamp_to_field(f32 value, f32 side) {
    return value < 0.0f ? 0.0f : value > side ? side : value;
}

// The order of operations is the same as in the formulas of the contract. Another order rounds differently and departs
// from the reference bit by bit.

Velocity push_on(const Grid& grid, const Position& self) {
    f32 push_x = 0.0f;
    f32 push_z = 0.0f;
    const Grid::CellRect cells = grid.around(self);
    for (u32 z = cells.first_z; z <= cells.last_z; ++z) {
        for (const Position& other : grid.row(z, cells.first_x, cells.last_x)) {
            const f32 dx = self.x - other.x;
            const f32 dz = self.z - other.z;
            const f32 r = std::sqrt(dx * dx + dz * dz);
            // The agent itself is in the list too and is dropped because its distance is 0. A third of the candidates
            // are inside the radius and the branch cannot be predicted, so a select is used. If && is written the
            // compiler generates a branch again and the gain is lost.
            const bool inside = (0.0f < r) & (r < interaction_radius);
            const f32 divisor = r > 1e-30f ? r : 1e-30f; // a nonzero r is at least 3.7e-23
            const f32 away_x = dx / divisor * (1.0f - r / interaction_radius);
            const f32 away_z = dz / divisor * (1.0f - r / interaction_radius);
            push_x += inside ? away_x : 0.0f;
            push_z += inside ? away_z : 0.0f;
        }
    }
    return {push_x, push_z};
}

void steer_agents(const Grid& grid, usize count, const Position* positions, const Goal* goals,
                  const PreferredSpeed* speeds, Velocity* velocities) {
    for (usize i = 0; i < count; ++i) {
        const Position position = positions[i];
        const f32 goal_x = goals[i].x - position.x;
        const f32 goal_z = goals[i].z - position.z;
        const f32 distance = std::sqrt(goal_x * goal_x + goal_z * goal_z);
        f32 wanted_x = 0.0f;
        f32 wanted_z = 0.0f;
        if (distance > 0.0f) {
            wanted_x = goal_x / distance * speeds[i].value;
            wanted_z = goal_z / distance * speeds[i].value;
        }

        const Velocity push = push_on(grid, position);
        f32 x = velocities[i].x;
        f32 z = velocities[i].z;
        x += (wanted_x + push.x * push_strength - x) * response;
        z += (wanted_z + push.z * push_strength - z) * response;
        const f32 speed = std::sqrt(x * x + z * z);
        if (speed > max_speed) {
            x = x / speed * max_speed;
            z = z / speed * max_speed;
        }
        velocities[i] = {x, z};
    }
}

void move_agents(f32 side, usize count, const AgentId* ids, const Velocity* velocities, Position* positions,
                 Goal* goals, GoalCount* goal_counts, Transform* transforms) {
    for (usize i = 0; i < count; ++i) {
        const Velocity velocity = velocities[i];
        const f32 x = clamp_to_field(positions[i].x + velocity.x * time_step, side);
        const f32 z = clamp_to_field(positions[i].z + velocity.z * time_step, side);
        positions[i] = {x, z};

        const f32 goal_x = goals[i].x - x;
        const f32 goal_z = goals[i].z - z;
        if (std::sqrt(goal_x * goal_x + goal_z * goal_z) < goal_radius) {
            const u32 reached = goal_counts[i].value + 1;
            goal_counts[i].value = reached;
            goals[i] = goal_of(ids[i].value, reached, side);
        }

        f32* const rows = transforms[i].values;
        const f32 speed = std::sqrt(velocity.x * velocity.x + velocity.z * velocity.z);
        if (speed >= min_turning_speed) {
            const f32 forward_x = velocity.x / speed;
            const f32 forward_z = velocity.z / speed;
            transforms[i] = {{forward_z, 0.0f, forward_x, x,   //
                              0.0f, 1.0f, 0.0f, 0.0f,          //
                              -forward_x, 0.0f, forward_z, z}};
        } else {
            rows[3] = x;
            rows[11] = z;
        }
    }
}

} // namespace

void Simulation::init(JobSystem& jobs) {
    register_component<AgentId>("crowd.agent_id");
    register_component<Position>("crowd.position");
    register_component<Velocity>("crowd.velocity");
    register_component<Goal>("crowd.goal");
    register_component<GoalCount>("crowd.goal_count");
    register_component<PreferredSpeed>("crowd.preferred_speed");
    register_component<Transform>("crowd.transform");
    world_.init();
    schedule_.init(world_, jobs);
}

void Simulation::spawn(u32 agent_count) {
    WIMBLE_CHECK(agent_count_ == 0, "agents are already spawned");
    WIMBLE_CHECK(agent_count != 0 && agent_count <= max_agents, "%u agents requested, limit is %u", agent_count,
                 max_agents);
    agent_count_ = agent_count;
    const f32 side = std::sqrt(static_cast<f32>(2 * agent_count));
    side_ = side;

    // The row order is the agent number order and stays that way: the grid and the state hash rely on it.
    for (u32 i = 0; i < agent_count; ++i) {
        world_.create_entity(AgentId{i}, Position{random_unit(i, 0) * side, random_unit(i, 1) * side},
                             Velocity{0.0f, 0.0f}, goal_of(i, 0, side), GoalCount{0},
                             PreferredSpeed{1.0f + 0.8f * random_unit(i, 2)},
                             Transform{{1.0f, 0.0f, 0.0f, 0.0f,   //
                                        0.0f, 1.0f, 0.0f, 0.0f,   //
                                        0.0f, 0.0f, 1.0f, 0.0f}});
    }

    const auto placed = world_.query<const AgentId, const Position>();
    const usize chunk_count = placed.chunk_count();
    const usize even_part_chunks = (chunk_count + Grid::max_parts - 1) / Grid::max_parts;
    const usize part_chunks = even_part_chunks > min_grid_part_chunks ? even_part_chunks : min_grid_part_chunks;
    const usize part_count = (chunk_count + part_chunks - 1) / part_chunks;
    check_memory(storage_.init({.tag = MemoryTag::samples, .reserve_bytes = storage_reserve_bytes}),
                 MemoryTag::samples, storage_reserve_bytes);
    grid_.init(storage_, agent_count, side, static_cast<u32>(part_count));
    const Resource<Grid> grid = world_.add_resource("crowd.grid", grid_);

    systems_[0] = schedule_.add_system(
        system_names[0], SystemAccess().read<AgentId, Position>().write(grid),
        [grid, placed, part_chunks](SystemContext& context) {
            Grid& target = context.write(grid);
            target.clear();
            context.parallel_for_each_chunk(
                placed, part_chunks,
                [&target, part_chunks](const ChunkView& chunk, const AgentId* ids, const Position* positions,
                                       Commands&) {
                    WIMBLE_ASSERT(ids[0].value == chunk.first &&
                                      ids[chunk.count - 1].value == chunk.first + chunk.count - 1,
                                  "agents are not stored in the order of their numbers");
                    target.count(chunk.index / part_chunks, positions, chunk.count);
                });
            target.place();
            context.parallel_for_each_chunk(
                placed, part_chunks,
                [&target, part_chunks](const ChunkView& chunk, const AgentId*, const Position* positions, Commands&) {
                    target.scatter(chunk.index / part_chunks, positions, chunk.count);
                });
            context.parallel_for(target.band_count(), 1,
                                 [&target](usize band, usize, Commands&) { target.sort_band(band); });
        });

    // Neighbors are read only from the copy in the grid.
    const auto steered = world_.query<const Position, const Goal, const PreferredSpeed, Velocity>();
    systems_[1] = schedule_.add_system(
        system_names[1], SystemAccess().read(grid).read<Position, Goal, PreferredSpeed>().write<Velocity>(),
        [grid, steered](SystemContext& context) {
            const Grid& source = context.read(grid);
            context.parallel_for_each_chunk(
                steered, steer_grain,
                [&source](const ChunkView& chunk, const Position* positions, const Goal* goals,
                          const PreferredSpeed* speeds, Velocity* velocities, Commands&) {
                    steer_agents(source, chunk.count, positions, goals, speeds, velocities);
                });
        });

    const auto moved = world_.query<const AgentId, const Velocity, Position, Goal, GoalCount, Transform>();
    systems_[2] = schedule_.add_system(
        system_names[2], SystemAccess().read<AgentId, Velocity>().write<Position, Goal, GoalCount, Transform>(),
        [moved, side](SystemContext& context) {
            context.parallel_for_each_chunk(
                moved, move_grain,
                [side](const ChunkView& chunk, const AgentId* ids, const Velocity* velocities, Position* positions,
                       Goal* goals, GoalCount* goal_counts, Transform* transforms, Commands&) {
                    move_agents(side, chunk.count, ids, velocities, positions, goals, goal_counts, transforms);
                });
        });
    schedule_.build();
}

void Simulation::step() {
    schedule_.update();
}

SystemTimes Simulation::system_times(u32 system) const {
    WIMBLE_CHECK(system < system_count, "unknown system %u", system);
    return schedule_.times(systems_[system]);
}

u64 Simulation::digest() {
    u64 hash = 1;
    u32 next = 0;
    const auto agents = world_.query<const AgentId, const Position, const Velocity, const Goal, const GoalCount>();
    world_.for_each(agents, [&hash, &next](Entity, const AgentId& id, const Position& position,
                                           const Velocity& velocity, const Goal& goal, const GoalCount& goal_count) {
        WIMBLE_CHECK(id.value == next, "agent %u is stored at row %u", id.value, next);
        ++next;
        const u32 words[] = {std::bit_cast<u32>(position.x), std::bit_cast<u32>(position.z),
                             std::bit_cast<u32>(velocity.x), std::bit_cast<u32>(velocity.z),
                             std::bit_cast<u32>(goal.x),     std::bit_cast<u32>(goal.z),
                             goal_count.value};
        for (const u32 word : words) {
            hash = (hash ^ word) * 0x9E3779B97F4A7C15;
            hash ^= hash >> 32;
        }
    });
    return hash;
}

bool Simulation::write_state(const char* path) {
    const usize bytes = agent_count_ * sizeof(StateRecord);
    Arena scratch;
    check_memory(scratch.init({.tag = MemoryTag::samples, .reserve_bytes = bytes}), MemoryTag::samples, bytes);
    StateRecord* const records = scratch.alloc_array<StateRecord>(agent_count_);
    check_memory(records != nullptr, MemoryTag::samples, bytes);
    const auto agents = world_.query<const AgentId, const Position, const Goal, const GoalCount>();
    world_.for_each(agents, [records](Entity, const AgentId& id, const Position& position, const Goal& goal,
                                      const GoalCount& goal_count) {
        records[id.value] = {position.x, position.z, goal.x, goal.z, goal_count.value};
    });
    return write_file(path, records, bytes);
}

} // namespace wimble::crowd
