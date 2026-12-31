#pragma once

#include "wimble/physics/stages.h"
#include "wimble/physics/world.h"

namespace wimble::physics {

// For tests only.
struct WorldTesting {
    // The solver runs with a plain float[8]. The result must be the same bit for bit as AVX2's.
    static void use_reference_solver(World& world) { world.reference_solver_ = true; }
    // The colors taken by the body's contacts.
    [[nodiscard]] static u32 body_colors(const World& world, u32 body) { return world.contacts_.body_colors_[body]; }
    // The shapes whose pairs were searched in the last step.
    [[nodiscard]] static u32 searched_shapes(const World& world) { return world.searched_count_; }
    // The groups show the joints at the start of the last step.
    [[nodiscard]] static const JointSet& joints(const World& world) { return world.joints_; }
};

struct StageTesting {
    static constexpr u64 ticket_limit = StageRunner::ticket_limit;
    // The first ticket of the next run. Called between runs and the ticket is never reduced.
    static void set_next_ticket(StageRunner& runner, u64 ticket) { runner.first_ticket_ = ticket; }
};

} // namespace wimble::physics
