#include "crowd/reference.h"

#include "crowd/random.h"

#include <algorithm>
#include <cmath>

namespace wimble::test {

ReferenceCrowd::ReferenceCrowd(u32 count) : side(std::sqrt(2.0f * static_cast<f32>(count))), agents(count) {
    for (u32 i = 0; i < count; ++i) {
        agents[i].x = crowd::random_unit(i, 0) * side;
        agents[i].z = crowd::random_unit(i, 1) * side;
        agents[i].pref_speed = 1.0f + 0.8f * crowd::random_unit(i, 2);
        agents[i].goal_x = crowd::random_unit(i, 3) * side;
        agents[i].goal_z = crowd::random_unit(i, 4) * side;
    }
}

void ReferenceCrowd::step() {
    const f32 radius = 2.0f;
    const f32 dt = 1.0f / 60.0f;

    // 1. Grid: agent numbers per cell, in increasing order.
    const i32 cells = std::max(1, static_cast<i32>(std::ceil(side / radius)));
    const auto cell_of = [&](f32 position) { return std::min(static_cast<i32>(position / radius), cells - 1); };
    const std::vector<ReferenceAgent> before = agents;
    std::vector<std::vector<u32>> grid(static_cast<usize>(cells * cells));
    for (u32 i = 0; i < before.size(); ++i) {
        grid[static_cast<usize>(cell_of(before[i].z) * cells + cell_of(before[i].x))].push_back(i);
    }

    for (u32 i = 0; i < agents.size(); ++i) {
        ReferenceAgent& agent = agents[i];

        // 2. The desired velocity.
        const f32 to_goal_x = agent.goal_x - agent.x;
        const f32 to_goal_z = agent.goal_z - agent.z;
        const f32 goal_distance = std::sqrt(to_goal_x * to_goal_x + to_goal_z * to_goal_z);
        const f32 desired_x = goal_distance == 0.0f ? 0.0f : to_goal_x / goal_distance * agent.pref_speed;
        const f32 desired_z = goal_distance == 0.0f ? 0.0f : to_goal_z / goal_distance * agent.pref_speed;

        // 3. The push of the neighbors.
        f32 push_x = 0;
        f32 push_z = 0;
        for (i32 row = -1; row <= 1; ++row) {
            for (i32 column = -1; column <= 1; ++column) {
                const i32 cell_x = cell_of(before[i].x) + column;
                const i32 cell_z = cell_of(before[i].z) + row;
                if (cell_x < 0 || cell_x >= cells || cell_z < 0 || cell_z >= cells) {
                    continue;
                }
                for (const u32 j : grid[static_cast<usize>(cell_z * cells + cell_x)]) {
                    if (j == i) {
                        continue;
                    }
                    const f32 dx = before[i].x - before[j].x;
                    const f32 dz = before[i].z - before[j].z;
                    const f32 r = std::sqrt(dx * dx + dz * dz);
                    if (r > 0.0f && r < radius) {
                        push_x += dx / r * (1.0f - r / radius);
                        push_z += dz / r * (1.0f - r / radius);
                    }
                }
            }
        }

        // 4. Velocity.
        const f32 blend = std::min(1.0f, 8.0f * dt);
        agent.velocity_x += (desired_x + push_x * 4.0f - agent.velocity_x) * blend;
        agent.velocity_z += (desired_z + push_z * 4.0f - agent.velocity_z) * blend;
        const f32 speed = std::sqrt(agent.velocity_x * agent.velocity_x + agent.velocity_z * agent.velocity_z);
        if (speed > 2.5f) {
            agent.velocity_x = agent.velocity_x / speed * 2.5f;
            agent.velocity_z = agent.velocity_z / speed * 2.5f;
        }

        // 5. Position.
        agent.x = std::clamp(agent.x + agent.velocity_x * dt, 0.0f, side);
        agent.z = std::clamp(agent.z + agent.velocity_z * dt, 0.0f, side);

        // 6. Reaching the goal.
        const f32 left_x = agent.goal_x - agent.x;
        const f32 left_z = agent.goal_z - agent.z;
        if (std::sqrt(left_x * left_x + left_z * left_z) < 1.0f) {
            ++agent.goal_count;
            agent.goal_x = crowd::random_unit(i, 3 + 2 * agent.goal_count) * side;
            agent.goal_z = crowd::random_unit(i, 4 + 2 * agent.goal_count) * side;
        }

        // 7. Matrix.
        const f32 length = std::sqrt(agent.velocity_x * agent.velocity_x + agent.velocity_z * agent.velocity_z);
        if (!(length < 1e-6f)) {
            const f32 forward_x = agent.velocity_x / length;
            const f32 forward_z = agent.velocity_z / length;
            agent.matrix[0] = forward_z;
            agent.matrix[1] = 0;
            agent.matrix[2] = forward_x;
            agent.matrix[4] = 0;
            agent.matrix[5] = 1;
            agent.matrix[6] = 0;
            agent.matrix[7] = 0;
            agent.matrix[8] = -forward_x;
            agent.matrix[9] = 0;
            agent.matrix[10] = forward_z;
        }
        agent.matrix[3] = agent.x;
        agent.matrix[11] = agent.z;
    }
}

} // namespace wimble::test
