#include "crowd/random.h"
#include "crowd/reference.h"
#include "support/test.h"

#include <bit>
#include <cmath>

using namespace wimble;
using test::ReferenceAgent;
using test::ReferenceCrowd;

// The expected values were computed by hand, not produced with the scene code. In each step the velocity changes by
// 8/60 of the difference.
#define REQUIRE_NEAR(actual, expected) REQUIRE_LT(std::fabs(static_cast<double>(actual) - (expected)), 1e-5)

TEST_CASE(crowd_random_matches_the_contract) {
    REQUIRE_EQ(crowd::random_bits(1, 0), 0x229DE055u);
    REQUIRE_EQ(crowd::random_bits(7, 1), 0x8B877B07u);
    REQUIRE_EQ(crowd::random_bits(999, 2), 0x8717D615u);
    REQUIRE_EQ(crowd::random_bits(99999, 3), 0x0CCAB32Fu);
    REQUIRE_EQ(crowd::random_bits(99999, 40), 0x83F25B25u);
    // The upper 24 bits, divided by 2^24.
    REQUIRE_EQ(crowd::random_unit(1, 0), static_cast<f32>(0x229DE0) / 16777216.0f);
}

TEST_CASE(crowd_reference_starts_from_the_contract_channels) {
    const ReferenceCrowd scene(8);
    REQUIRE_EQ(scene.side, 4.0f);
    const ReferenceAgent& agent = scene.agents[7];
    REQUIRE_EQ(agent.x, crowd::random_unit(7, 0) * 4.0f);
    REQUIRE_EQ(agent.z, crowd::random_unit(7, 1) * 4.0f);
    REQUIRE_EQ(agent.pref_speed, 1.0f + 0.8f * crowd::random_unit(7, 2));
    REQUIRE_EQ(agent.goal_x, crowd::random_unit(7, 3) * 4.0f);
    REQUIRE_EQ(agent.goal_z, crowd::random_unit(7, 4) * 4.0f);
    REQUIRE_EQ(agent.velocity_x, 0.0f);
    REQUIRE_EQ(agent.velocity_z, 0.0f);
    REQUIRE_EQ(agent.goal_count, 0);
}

TEST_CASE(crowd_reference_pushes_two_agents_apart) {
    // They are 1 m apart and in neighboring cells: each is pushed by 1 * (1 - 1/2) * 4 = 2 m/s.
    ReferenceCrowd scene(2);
    scene.side = 10.0f;
    scene.agents[0] = {.x = 3.5f, .z = 5.0f, .goal_x = 3.5f, .goal_z = 9.0f, .pref_speed = 1.0f};
    scene.agents[1] = {.x = 4.5f, .z = 5.0f, .goal_x = 4.5f, .goal_z = 9.0f, .pref_speed = 1.5f};
    scene.step();

    const ReferenceAgent& left = scene.agents[0];
    REQUIRE_NEAR(left.velocity_x, -0.2666667);
    REQUIRE_NEAR(left.velocity_z, 0.1333333);
    REQUIRE_NEAR(left.x, 3.4955556);
    REQUIRE_NEAR(left.z, 5.0022222);
    REQUIRE_EQ(left.goal_count, 0);
    const double matrix[12] = {0.4472136, 0, -0.8944272, 3.4955556, 0, 1, 0, 0, 0.8944272, 0, 0.4472136, 5.0022222};
    for (usize i = 0; i < 12; ++i) {
        REQUIRE_NEAR(left.matrix[i], matrix[i]);
    }

    // If the updated position of the neighbor were read, the push would be smaller than 2.
    const ReferenceAgent& right = scene.agents[1];
    REQUIRE_NEAR(right.velocity_x, 0.2666667);
    REQUIRE_NEAR(right.velocity_z, 0.2);
    REQUIRE_NEAR(right.x, 4.5044444);
    REQUIRE_NEAR(right.z, 5.0033333);
}

TEST_CASE(crowd_reference_ignores_agents_at_the_same_point) {
    ReferenceCrowd scene(2);
    scene.side = 10.0f;
    for (ReferenceAgent& agent : scene.agents) {
        agent = {.x = 5.0f, .z = 5.0f, .goal_x = 5.0f, .goal_z = 9.0f, .pref_speed = 1.0f};
    }
    scene.step();
    for (const ReferenceAgent& agent : scene.agents) {
        REQUIRE_EQ(agent.velocity_x, 0.0f);
        REQUIRE_NEAR(agent.velocity_z, 0.1333333);
    }
}

TEST_CASE(crowd_reference_stops_at_the_walls) {
    ReferenceCrowd scene(1);
    scene.side = 10.0f;
    scene.agents[0] = {.x = 0.01f,
                       .z = 9.99f,
                       .velocity_x = -1.0f,
                       .velocity_z = 1.0f,
                       .goal_x = -29.99f,
                       .goal_z = 39.99f,
                       .pref_speed = 1.0f};
    scene.step();
    const ReferenceAgent& agent = scene.agents[0];
    REQUIRE_EQ(agent.x, 0.0f);
    REQUIRE_EQ(agent.z, 10.0f);
    // The wall only cuts the position: -1 + (-0.7071068 + 1) * 8/60.
    REQUIRE_NEAR(agent.velocity_x, -0.9609476);
    REQUIRE_NEAR(agent.velocity_z, 0.9609476);
}

TEST_CASE(crowd_reference_limits_the_speed) {
    // The velocity and the desired direction are aligned: 5 m/s drops to about 4.47, then it is shortened to 2.5.
    ReferenceCrowd scene(1);
    scene.side = 100.0f;
    scene.agents[0] = {.x = 5.0f,
                       .z = 5.0f,
                       .velocity_x = 3.0f,
                       .velocity_z = 4.0f,
                       .goal_x = 35.0f,
                       .goal_z = 45.0f,
                       .pref_speed = 1.0f};
    scene.step();
    const ReferenceAgent& agent = scene.agents[0];
    REQUIRE_NEAR(agent.velocity_x, 1.5);
    REQUIRE_NEAR(agent.velocity_z, 2.0);
    REQUIRE_NEAR(agent.x, 5.025);
    REQUIRE_NEAR(agent.z, 5.0333333);
}

TEST_CASE(crowd_reference_picks_a_new_goal_on_arrival) {
    ReferenceCrowd scene(2);
    scene.side = 10.0f;
    scene.agents[0] = {.x = 9.0f, .z = 9.0f, .goal_x = 0.0f, .goal_z = 9.0f, .pref_speed = 1.0f};
    scene.agents[1] = {.x = 2.0f, .z = 2.0f, .goal_x = 2.5f, .goal_z = 2.0f, .goal_count = 4, .pref_speed = 1.0f};
    scene.step();
    REQUIRE_EQ(scene.agents[0].goal_count, 0);
    REQUIRE_EQ(scene.agents[0].goal_x, 0.0f);
    REQUIRE_EQ(scene.agents[0].goal_z, 9.0f);
    REQUIRE_EQ(scene.agents[1].goal_count, 5);
    REQUIRE_EQ(scene.agents[1].goal_x, crowd::random_unit(1, 13) * 10.0f);
    REQUIRE_EQ(scene.agents[1].goal_z, crowd::random_unit(1, 14) * 10.0f);
}

TEST_CASE(crowd_reference_counts_one_goal_per_step) {
    // The area is smaller than 1 m, each new goal is reached at once too.
    ReferenceCrowd scene(1);
    scene.side = 0.5f;
    scene.agents[0] = {.x = 0.25f, .z = 0.25f, .goal_x = 0.25f, .goal_z = 0.25f, .pref_speed = 1.0f};
    for (u32 step = 1; step <= 3; ++step) {
        scene.step();
        REQUIRE_EQ(scene.agents[0].goal_count, step);
    }
}

TEST_CASE(crowd_reference_keeps_the_rotation_without_speed) {
    ReferenceCrowd scene(1);
    scene.side = 10.0f;
    scene.agents[0] = {.x = 5.0f,
                       .z = 6.0f,
                       .goal_x = 5.0f,
                       .goal_z = 6.0f,
                       .pref_speed = 1.0f,
                       .matrix = {0, 0, 1, 0, 0, 1, 0, 0, -1, 0, 0, 0}};
    scene.step();
    const ReferenceAgent& agent = scene.agents[0];
    REQUIRE_EQ(agent.velocity_x, 0.0f);
    REQUIRE_EQ(agent.velocity_z, 0.0f);
    const f32 matrix[12] = {0, 0, 1, 5, 0, 1, 0, 0, -1, 0, 0, 6};
    for (usize i = 0; i < 12; ++i) {
        REQUIRE_EQ(agent.matrix[i], matrix[i]);
    }
}

// Both sides of the limits: goal radius, interaction radius and turning threshold. Agents that must not affect each
// other are more than 2 m apart.
TEST_CASE(crowd_reference_follows_the_limits_of_the_contract) {
    ReferenceCrowd scene(6);
    scene.side = 100.0f;
    // It walks 1/60 m toward its goal: 1.005 -> 0.98833 m, it counts as arrived only with its new position.
    scene.agents[0] = {
        .x = 5.0f, .z = 5.0f, .velocity_x = 1.0f, .goal_x = 6.005f, .goal_z = 5.0f, .pref_speed = 1.0f};
    // 1.02 -> 1.00333 m: it has not arrived yet.
    scene.agents[1] = {
        .x = 15.0f, .z = 5.0f, .velocity_x = 1.0f, .goal_x = 16.02f, .goal_z = 5.0f, .pref_speed = 1.0f};
    // They are 1.9 m apart: 1 * (1 - 0.95) * 4 = 0.2 m/s, 8/60 of it in this step.
    scene.agents[2] = {.x = 25.0f, .z = 5.0f, .goal_x = 25.0f, .goal_z = 5.0f, .pref_speed = 1.0f};
    scene.agents[3] = {.x = 26.9f, .z = 5.0f, .goal_x = 26.9f, .goal_z = 5.0f, .pref_speed = 1.0f};
    // They are on their goals, the velocity drops to 13/15: 1.3e-6 turns the agent, 0.87e-6 does not.
    scene.agents[4] = {
        .x = 35.0f, .z = 5.0f, .velocity_x = 1.5e-6f, .goal_x = 35.0f, .goal_z = 5.0f, .pref_speed = 1.0f};
    scene.agents[5] = {
        .x = 45.0f, .z = 5.0f, .velocity_x = 1.0e-6f, .goal_x = 45.0f, .goal_z = 5.0f, .pref_speed = 1.0f};
    scene.step();
    REQUIRE_EQ(scene.agents[0].goal_count, 1);
    REQUIRE_EQ(scene.agents[1].goal_count, 0);
    REQUIRE_NEAR(scene.agents[2].velocity_x, -0.0266667);
    REQUIRE_NEAR(scene.agents[3].velocity_x, 0.0266667);
    REQUIRE_NEAR(scene.agents[4].matrix[2], 1.0);
    REQUIRE_EQ(scene.agents[5].matrix[2], 0.0f);
    REQUIRE_EQ(scene.agents[5].matrix[0], 1.0f);
}

// One neighbor in each z row. The value was computed outside the project, adding the rows in reverse order would give
// 0xBE5E78C4.
TEST_CASE(crowd_reference_adds_the_rows_in_order) {
    ReferenceCrowd scene(4);
    scene.side = 100.0f;
    scene.agents[0] = {.x = 5.0f, .z = 5.0f, .goal_x = 5.0f, .goal_z = 5.0f, .pref_speed = 1.0f};
    scene.agents[1] = {.x = 5.375f, .z = 3.75f, .goal_x = 5.375f, .goal_z = 3.75f, .pref_speed = 1.0f};
    scene.agents[2] = {.x = 6.5f, .z = 5.25f, .goal_x = 6.5f, .goal_z = 5.25f, .pref_speed = 1.0f};
    scene.agents[3] = {.x = 5.25f, .z = 6.25f, .goal_x = 5.25f, .goal_z = 6.25f, .pref_speed = 1.0f};
    scene.step();
    REQUIRE_EQ(std::bit_cast<u32>(scene.agents[0].velocity_x), 0xBE5E78C5u);
}
