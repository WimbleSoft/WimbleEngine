#include "crowd/random.h"
#include "crowd/reference.h"
#include "support/test.h"

#include <cmath>

using namespace wimble;
using test::ReferenceAgent;
using test::ReferenceCrowd;

// Beklenen değerler elle hesaplandı, sahne koduyla üretilmedi. Hız her adımda farkın 8/60'ı kadar değişir.
#define REQUIRE_NEAR(actual, expected) REQUIRE_LT(std::fabs(static_cast<double>(actual) - (expected)), 1e-5)

TEST_CASE(crowd_random_matches_the_contract) {
    REQUIRE_EQ(crowd::random_bits(1, 0), 0x229DE055u);
    REQUIRE_EQ(crowd::random_bits(7, 1), 0x8B877B07u);
    REQUIRE_EQ(crowd::random_bits(999, 2), 0x8717D615u);
    REQUIRE_EQ(crowd::random_bits(99999, 3), 0x0CCAB32Fu);
    REQUIRE_EQ(crowd::random_bits(99999, 40), 0x83F25B25u);
    // Üst 24 bit, 2^24'e bölünmüş.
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
    // Aralarında 1 m var ve komşu hücrelerdeler: her biri 1 * (1 - 1/2) * 4 = 2 m/s itilir.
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

    // Komşunun güncellenmiş konumu okunsaydı itme 2'den küçük çıkardı.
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
    // Duvar yalnızca konumu keser: -1 + (-0.7071068 + 1) * 8/60.
    REQUIRE_NEAR(agent.velocity_x, -0.9609476);
    REQUIRE_NEAR(agent.velocity_z, 0.9609476);
}

TEST_CASE(crowd_reference_limits_the_speed) {
    // Hız ve istenen yön aynı doğrultuda: 5 m/s yaklaşık 4,47'ye iner, sonra 2,5'e kısaltılır.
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
    // Alan 1 m'den küçük, her yeni hedefe de hemen varılır.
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
