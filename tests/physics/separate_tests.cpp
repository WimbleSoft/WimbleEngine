#include "physics/physics_support.h"
#include "physics/ragdoll.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/mass.h"
#include "wimble/physics/testing.h"
#include "wimble/physics/tuning.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <random>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

WorldDesc weightless(u32 substeps = 4) {
    WorldDesc desc = test::small_world();
    desc.gravity = 0.0f;
    desc.substeps = substeps;
    return desc;
}

// Slow and independent of the cached axes of the engine.
f32 separation_between(const Hull& a, const BodyState& state_a, const Hull& b, const BodyState& state_b) {
    SatCache cache{};
    const Quat to_a = conjugate(state_a.rotation);
    const Vec3 position = rotate(to_a, to_vec3(state_b.position - state_a.position));
    return collide_hulls(a, b, to_a * state_b.rotation, position, cache).separation;
}

struct Stones {
    static constexpr u32 count = 96;
    const Hull boxes[2] = {make_box({0.20f, 0.14f, 0.24f}), make_box({0.12f, 0.26f, 0.16f})};
    World world;
    std::vector<BodyId> bodies;

    explicit Stones(bool reference = false) {
        world.init(weightless());
        if (reference) {
            WorldTesting::use_reference_solver(world);
        }
        // They fall to the middle from all sides and turn up to about 70 degrees per step.
        std::mt19937 random(77);
        for (u32 i = 0; i < count; ++i) {
            const Vec3 place{1.1f * static_cast<f32>(i % 5) - 2.2f, 1.1f * static_cast<f32>(i / 5 % 5) - 2.2f,
                             1.1f * static_cast<f32>(i / 25) - 2.2f};
            bodies.push_back(test::add_body(world, hull(i), BodyType::dynamic, DVec3{} + place,
                                            test::random_rotation(random), place * -2.0f,
                                            test::random_vec3(random) * 40.0f));
        }
    }
    [[nodiscard]] const Hull& hull(u32 i) const { return boxes[i % 2]; }

    [[nodiscard]] DVec3 center_of_mass() const {
        DVec3 sum{};
        f64 mass = 0.0;
        for (const BodyId body : bodies) {
            const f64 share = WorldTesting::mass(world, body).mass;
            sum = sum + (world.state(body).position - DVec3{}) * share;
            mass += share;
        }
        return sum * (1.0 / mass);
    }

    [[nodiscard]] f32 deepest() const {
        f32 result = 0.0f;
        for (u32 a = 0; a < count; ++a) {
            for (u32 b = a + 1; b < count; ++b) {
                const BodyState state_a = world.state(bodies[a]);
                const BodyState state_b = world.state(bodies[b]);
                if (length(to_vec3(state_b.position - state_a.position)) < 0.72f) {
                    const f32 separation = separation_between(hull(a), state_a, hull(b), state_b);
                    result = separation < -result ? -separation : result;
                }
            }
        }
        return result;
    }
};

f64 kinetic_energy(const World& world, const std::vector<BodyId>& bodies, const std::vector<MassProperties>& masses) {
    f64 energy = 0.0;
    for (usize i = 0; i < bodies.size(); ++i) {
        const BodyState state = world.state(bodies[i]);
        const Vec3 spin = rotate(conjugate(state.rotation), state.angular_velocity);
        energy += 0.5 * static_cast<f64>(masses[i].mass * dot(state.velocity, state.velocity) +
                                         dot(spin, masses[i].inertia * spin));
    }
    return energy;
}

} // namespace

TEST_CASE(tumbling_stones_do_not_stay_deep) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    Stones stones;
    u32 deep_pairs = 0;
    const DVec3 start = stones.center_of_mass();
    stones.world.step(*jobs);
    const DVec3 per_step = stones.center_of_mass() - start;
    const u32 steps = 180 / test::slow_divisor;
    for (u32 i = 0; i < steps; ++i) {
        stones.world.step(*jobs);
        deep_pairs += stones.world.stats().deep_pairs;
        REQUIRE_LE(stones.deepest(), tuning::separated_depth + 0.001f);
    }
    REQUIRE_GT(deep_pairs, 0u); // otherwise the scene does not test the separation
    // Pushing two apart moves neither their common center nor its speed.
    REQUIRE_LE(length(stones.center_of_mass() - start - per_step * static_cast<f64>(steps + 1)), 0.002);
}

TEST_CASE(separation_is_the_same_with_any_worker_count) {
    u64 hashes[3] = {};
    for (u32 run = 0; run < 3; ++run) {
        test::JobScope jobs(JobSystemDesc{.worker_count = run == 0 ? 1u : 7u});
        Stones stones(run == 2);
        for (u32 i = 0; i < 90 / test::slow_divisor; ++i) {
            stones.world.step(*jobs);
        }
        hashes[run] = stones.world.state_hash();
    }
    REQUIRE_EQ(hashes[0], hashes[1]);
    REQUIRE_EQ(hashes[0], hashes[2]);
}

// What is created inside each other comes apart at the speed of the contact solver.
TEST_CASE(created_overlap_does_not_jump) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless());
    const BodyId left = test::add_body(world, box, BodyType::dynamic, {-0.35, 0.0, 0.0});
    const BodyId right = test::add_body(world, box, BodyType::dynamic, {0.35, 0.0, 0.0});
    f64 before = 0.7;
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
        const f64 now = world.state(right).position.x - world.state(left).position.x;
        REQUIRE_LE(now - before, 0.06);
        REQUIRE_EQ(world.stats().deep_pairs, 0u);
        before = now;
    }
    REQUIRE_GE(before, 0.99);
}

// In empty space a ragdoll whose limbs whirl can only lose energy, whatever the number of substeps.
TEST_CASE(whirling_ragdolls_do_not_gain_energy) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (const u32 substeps : {4u, 8u}) {
        World world;
        world.init(weightless(substeps));
        std::mt19937 random(7);
        std::vector<BodyId> bodies;
        for (u32 i = 0; i < 12; ++i) {
            BodyId parts[samples::physics::ragdoll_parts];
            samples::physics::spawn_ragdoll(world, {4.0 * i, 0.0, 0.0}, test::no_rotation, {}, parts);
            for (const BodyId part : parts) {
                world.set_velocity(part, {}, test::random_vec3(random) * 100.0f);
                bodies.push_back(part);
            }
        }
        std::vector<MassProperties> masses;
        for (const BodyId body : bodies) {
            masses.push_back(WorldTesting::mass(world, body));
        }
        // The joints take the velocities that they do not allow in the first step.
        world.step(*jobs);
        f64 before = kinetic_energy(world, bodies, masses);
        const f64 start = before;
        for (u32 i = 0; i < 180 / test::slow_divisor; ++i) {
            world.step(*jobs);
            REQUIRE_EQ(world.stats().separated_bodies, 0u); // a jointed body is not moved
            const f64 now = kinetic_energy(world, bodies, masses);
            REQUIRE_LE(now, before * 1.05);
            before = now;
        }
        REQUIRE_LT(before, 0.5 * start);
    }
}
