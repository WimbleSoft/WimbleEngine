#pragma once

#include "wimble/math/mat3.h"
#include "wimble/physics/mass.h"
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
    // Of a body that moves, relative to its position.
    [[nodiscard]] static MassProperties mass(const World& world, BodyId body) {
        const f32(&v)[6] = world.bodies_[body.index].inverse_inertia;
        return {1.0f / world.bodies_[body.index].inverse_mass,
                {},
                inverse_symmetric({{v[0], v[3], v[4]}, {v[3], v[1], v[5]}, {v[4], v[5], v[2]}})};
    }
    // The groups show the joints at the start of the last step.
    [[nodiscard]] static const JointSet& joints(const World& world) { return world.joints_; }
};

struct StageTesting {
    static constexpr u64 ticket_limit = StageRunner::ticket_limit;
    // The first ticket of the next run. Called between runs and the ticket is never reduced.
    static void set_next_ticket(StageRunner& runner, u64 ticket) { runner.first_ticket_ = ticket; }
};

} // namespace wimble::physics
