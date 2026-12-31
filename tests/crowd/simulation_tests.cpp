#include "crowd/reference.h"
#include "crowd/simulation.h"
#include "crowd/state.h"
#include "support/heap_counter.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/platform.h"

#include <algorithm>
#include <bit>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

using namespace wimble;
using test::ReferenceAgent;
using test::ReferenceCrowd;

namespace {

bool same_bits(f32 a, f32 b) {
    return std::bit_cast<u32>(a) == std::bit_cast<u32>(b);
}

// All agents, including the matrices.
void require_same(crowd::Simulation& simulation, const ReferenceCrowd& reference, u32 step) {
    World& world = simulation.world();
    const auto agents = world.query<const crowd::AgentId, const crowd::Position, const crowd::Velocity,
                                    const crowd::Goal, const crowd::GoalCount, const crowd::Transform>();
    REQUIRE_EQ(agents.entity_count(), reference.agents.size());
    world.for_each(agents, [&reference, step](Entity, const crowd::AgentId& id, const crowd::Position& position,
                                              const crowd::Velocity& velocity, const crowd::Goal& goal,
                                              const crowd::GoalCount& goal_count, const crowd::Transform& transform) {
        const ReferenceAgent& expected = reference.agents[id.value];
        const char* different = nullptr;
        if (!same_bits(position.x, expected.x) || !same_bits(position.z, expected.z)) {
            different = "position";
        } else if (!same_bits(velocity.x, expected.velocity_x) || !same_bits(velocity.z, expected.velocity_z)) {
            different = "velocity";
        } else if (!same_bits(goal.x, expected.goal_x) || !same_bits(goal.z, expected.goal_z)) {
            different = "goal";
        } else if (goal_count.value != expected.goal_count) {
            different = "goal count";
        } else if (std::memcmp(transform.values, expected.matrix, sizeof(expected.matrix)) != 0) {
            different = "transform";
        }
        if (different != nullptr) {
            test::fail(__FILE__, __LINE__,
                       std::string(different) + " differs from the reference: agents=" +
                           std::to_string(reference.agents.size()) + " step=" + std::to_string(step) +
                           " agent=" + std::to_string(id.value));
        }
    });
}

} // namespace

TEST_CASE(crowd_matches_the_reference) {
    u64 goals = 0;
    for (const u32 count : {1u, 2u, 50u, 1000u, 5000u, 10000u}) {
        const u32 steps = count <= 1000 ? 300 : 300 / test::slow_divisor;
        test::JobScope jobs(JobSystemDesc{.worker_count = 3});
        crowd::Simulation simulation;
        simulation.init(*jobs);
        simulation.spawn(count);
        ReferenceCrowd reference(count);
        for (u32 step = 1; step <= steps; ++step) {
            simulation.step();
            reference.step();
            require_same(simulation, reference, step);
            test::progress();
        }
        for (const ReferenceAgent& agent : reference.agents) {
            goals += agent.goal_count;
        }
    }
    // The comparison must also cover reaching a goal.
    REQUIRE_GT(goals, 0);
}

// Places not seen in the starting positions: the edge of the area, cell borders, agents on top of each other, everyone
// in a single cell.
TEST_CASE(crowd_matches_the_reference_from_extreme_positions) {
    constexpr u32 count = 800; // the side is 40 m, 20 cells
    const auto spread = [](u32 agent, f32 side) -> crowd::Position {
        const f32 a = static_cast<f32>(agent % 21) * 2.0f;
        const f32 b = static_cast<f32>(agent % 13) * 2.0f;
        switch (agent % 4) {
        case 0:
            return {side, side};
        case 1:
            return {side, b};
        case 2:
            return {0.0f, a};
        default:
            return {a, b};
        }
    };
    const auto crammed = [](u32 agent, f32) -> crowd::Position {
        return {6.0f + static_cast<f32>(agent % 40) * 0.04f, 8.0f + static_cast<f32>(agent / 40) * 0.09f};
    };
    using Layout = crowd::Position (*)(u32 agent, f32 side);
    for (const Layout layout : {Layout{spread}, Layout{crammed}}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = 3});
        crowd::Simulation simulation;
        simulation.init(*jobs);
        simulation.spawn(count);
        ReferenceCrowd reference(count);
        REQUIRE_EQ(reference.side, 40.0f);
        for (u32 i = 0; i < count; ++i) {
            const crowd::Position position = layout(i, reference.side);
            reference.agents[i].x = position.x;
            reference.agents[i].z = position.z;
        }
        World& world = simulation.world();
        world.for_each(world.query<const crowd::AgentId, crowd::Position>(),
                       [&reference](Entity, const crowd::AgentId& id, crowd::Position& position) {
                           position = {reference.agents[id.value].x, reference.agents[id.value].z};
                       });
        for (u32 step = 1; step <= 20; ++step) {
            simulation.step();
            reference.step();
            require_same(simulation, reference, step);
        }
        test::progress();
    }
}

// The agent stands on its goal: the desired velocity, the push and the velocity are zero. At the first stop the matrix
// is the initial one, at the second both versions must keep the previous one.
TEST_CASE(crowd_matches_the_reference_at_rest) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(1);
    ReferenceCrowd reference(1);
    World& world = simulation.world();
    const auto agents = world.query<crowd::Position, crowd::Velocity, crowd::Goal>();
    for (const f32 place : {0.25f, 0.75f}) {
        ReferenceAgent& expected = reference.agents[0];
        expected.x = expected.goal_x = place;
        expected.z = expected.goal_z = place + 0.125f;
        expected.velocity_x = expected.velocity_z = 0.0f;
        world.for_each(agents,
                       [place](Entity, crowd::Position& position, crowd::Velocity& velocity, crowd::Goal& goal) {
                           position = {place, place + 0.125f};
                           goal = {place, place + 0.125f};
                           velocity = {0.0f, 0.0f};
                       });
        for (u32 step = 1; step <= 10; ++step) {
            simulation.step();
            reference.step();
            require_same(simulation, reference, step);
        }
    }
}

// With its speed just below and just above the threshold: the rotation changes only above. The first step brings the
// speed down to 13/15.
TEST_CASE(crowd_matches_the_reference_around_the_turning_speed) {
    for (const f32 speed : {5e-7f, 1.1e-6f, 1.2e-6f, 5e-6f}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = 1});
        crowd::Simulation simulation;
        simulation.init(*jobs);
        simulation.spawn(1);
        ReferenceCrowd reference(1);
        World& world = simulation.world();
        ReferenceAgent& expected = reference.agents[0];
        expected.x = expected.goal_x = 0.5f;
        expected.z = expected.goal_z = 0.5f;
        expected.velocity_x = speed;
        world.for_each(world.query<crowd::Position, crowd::Velocity, crowd::Goal>(),
                       [speed](Entity, crowd::Position& position, crowd::Velocity& velocity, crowd::Goal& goal) {
                           position = {0.5f, 0.5f};
                           goal = {0.5f, 0.5f};
                           velocity = {speed, 0.0f};
                       });
        simulation.step();
        reference.step();
        require_same(simulation, reference, 1);
    }
}

// The number of bands of the grid reaches its limit above 32,768 agents, the number of parts above about 46,000.
TEST_CASE(crowd_matches_the_reference_with_100000_agents) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 6});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(100'000);
    ReferenceCrowd reference(100'000);
    for (u32 step = 1; step <= 2; ++step) {
        simulation.step();
        reference.step();
        require_same(simulation, reference, step);
        test::progress();
    }
}

// The reference is compiled with the same flags: if the compiler fuses a * b + c it fuses it in both and the comparison
// does not see it. The value is what MSVC and Clang with fusing turned off give.
TEST_CASE(crowd_digest_is_the_same_on_every_compiler) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 3});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(1000);
    for (int step = 0; step < 60; ++step) {
        simulation.step();
    }
    REQUIRE_EQ(simulation.digest(), 0x5277AE02A8B90280);
}

TEST_CASE(crowd_digest_does_not_depend_on_the_worker_count) {
    constexpr u32 steps = test::slow_divisor == 1 ? 200 : 40;
    constexpr u32 steps_per_digest = 20;
    for (const u32 count : {1000u, 5000u, 10000u}) {
        std::vector<u64> expected;
        for (const u32 workers : {1u, 2u, 7u, 32u}) {
            test::JobScope jobs(JobSystemDesc{.worker_count = workers});
            crowd::Simulation simulation;
            simulation.init(*jobs);
            simulation.spawn(count);
            std::vector<u64> digests;
            for (u32 step = 1; step <= steps; ++step) {
                simulation.step();
                if (step % steps_per_digest == 0) {
                    digests.push_back(simulation.digest());
                    test::progress();
                }
            }
            if (workers == 1) {
                expected = digests;
                // A constant hash would come out the same at every worker count.
                REQUIRE_NE(digests.front(), digests.back());
            }
            REQUIRE(digests == expected);
        }
    }
}

namespace {

// change alters a component of the given agent. The hash must change, and return to the old one when the value is put
// back.
template <class T, class F>
void require_digest_covers(crowd::Simulation& simulation, u32 agent, const F& change) {
    World& world = simulation.world();
    const u64 before = simulation.digest();
    T* target = nullptr;
    world.for_each(world.query<const crowd::AgentId, T>(),
                   [&target, agent](Entity, const crowd::AgentId& id, T& value) {
                       if (id.value == agent) {
                           target = &value;
                       }
                   });
    REQUIRE(target != nullptr);
    const T saved = *target;
    change(*target);
    REQUIRE_NE(simulation.digest(), before);
    *target = saved;
    REQUIRE_EQ(simulation.digest(), before);
}

} // namespace

TEST_CASE(crowd_digest_covers_every_field) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(300); // more than one chunk
    for (const u32 agent : {0u, 299u}) {
        require_digest_covers<crowd::Position>(simulation, agent, [](crowd::Position& it) { it.x += 1.0f; });
        require_digest_covers<crowd::Position>(simulation, agent, [](crowd::Position& it) { it.z += 1.0f; });
        require_digest_covers<crowd::Velocity>(simulation, agent, [](crowd::Velocity& it) { it.x += 1.0f; });
        require_digest_covers<crowd::Velocity>(simulation, agent, [](crowd::Velocity& it) { it.z += 1.0f; });
        require_digest_covers<crowd::Goal>(simulation, agent, [](crowd::Goal& it) { it.x += 1.0f; });
        require_digest_covers<crowd::Goal>(simulation, agent, [](crowd::Goal& it) { it.z += 1.0f; });
        require_digest_covers<crowd::GoalCount>(simulation, agent, [](crowd::GoalCount& it) { ++it.value; });
    }
}

TEST_CASE(crowd_steps_do_not_allocate) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 8});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(10000);
    for (int step = 0; step < 60; ++step) {
        simulation.step();
    }
    test::progress();

    // That the counter works is first confirmed with a deliberate allocation.
    const u64 probe = test::heap_new_count();
    ::operator delete(::operator new(16));
    REQUIRE_EQ(test::heap_new_count() - probe, 1);

    const u64 news = test::heap_new_count();
    const u64 mallocs = test::heap_malloc_count();
    const u64 commits = platform::vm_commit_call_count();
    for (int step = 0; step < 300; ++step) {
        simulation.step();
    }
    const u64 news_after = test::heap_new_count();
    const u64 mallocs_after = test::heap_malloc_count();
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
    REQUIRE_EQ(news_after, news);
    REQUIRE_EQ(mallocs_after, mallocs);
}

// The systems touch the same data, so they run in order: their times do not overlap and the sum does not exceed the
// step.
TEST_CASE(crowd_system_times_add_up_to_the_step) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(5000);
    u64 least[crowd::Simulation::system_count] = {~u64{0}, ~u64{0}, ~u64{0}};
    for (int step = 0; step < 20; ++step) {
        const u64 start = platform::now_ns();
        simulation.step();
        const u64 elapsed = platform::now_ns() - start;
        u64 total = 0;
        for (u32 system = 0; system < crowd::Simulation::system_count; ++system) {
            const SystemTimes times = simulation.system_times(system);
            REQUIRE_GT(times.wall_ns, 0);
            REQUIRE_GT(times.work_ns, 0);
            REQUIRE_LE(times.work_ns, times.wall_ns * jobs->worker_count());
            total += times.wall_ns;
            least[system] = std::min(least[system], times.work_ns);
        }
        REQUIRE_LE(total, elapsed);
    }
    // Steering costs much more than the others: the times must be written under their own names.
    REQUIRE(std::string_view(crowd::Simulation::system_names[1]) == "steer");
    REQUIRE_GT(least[1], least[0]);
    REQUIRE_GT(least[1], least[2]);
}

// --- State file ---

TEST_CASE(crowd_state_file_holds_twenty_bytes_per_agent) {
    constexpr u32 count = 300; // more than one chunk
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(count);
    ReferenceCrowd reference(count);
    for (int step = 0; step < 100; ++step) {
        simulation.step();
        reference.step();
    }

    std::string expected;
    for (const ReferenceAgent& agent : reference.agents) {
        const u32 words[] = {std::bit_cast<u32>(agent.x), std::bit_cast<u32>(agent.z),
                             std::bit_cast<u32>(agent.goal_x), std::bit_cast<u32>(agent.goal_z), agent.goal_count};
        for (const u32 word : words) {
            for (u32 shift = 0; shift < 32; shift += 8) {
                expected += static_cast<char>(static_cast<u8>(word >> shift));
            }
        }
    }

    char path[L_tmpnam];
    REQUIRE(std::tmpnam(path) != nullptr);
    REQUIRE(simulation.write_state(path));
    REQUIRE(simulation.write_state(path)); // replaces the existing file
    std::string written(expected.size() + 1, '\0'); // so that an extra byte written shows up too
    std::FILE* const file = std::fopen(path, "rb");
    REQUIRE(file != nullptr);
    written.resize(std::fread(written.data(), 1, written.size(), file));
    std::fclose(file);
    std::remove(path);
    REQUIRE_EQ(written.size(), usize{count} * 20);
    REQUIRE(written == expected);

    // Inside a folder that does not exist.
    REQUIRE(!simulation.write_state((std::string(path) + "/state.bin").c_str()));
}

namespace {

std::vector<crowd::StateRecord> make_states(usize count) {
    std::vector<crowd::StateRecord> states(count);
    for (usize i = 0; i < count; ++i) {
        states[i] = {1.0f, 2.0f, 3.0f, 4.0f, 5};
    }
    return states;
}

} // namespace

TEST_CASE(crowd_state_comparison_allows_one_percent_to_deviate) {
    const std::vector<crowd::StateRecord> expected = make_states(200);
    std::vector<crowd::StateRecord> actual = expected;
    actual[0].x += 0.0005f; // below 1 mm
    crowd::StateComparison result = crowd::compare_states(expected.data(), actual.data(), 200);
    REQUIRE_EQ(result.deviating, 0);
    REQUIRE(result.valid);

    actual[1].x += 0.002f;
    actual[2].z -= 0.25f;
    result = crowd::compare_states(expected.data(), actual.data(), 200);
    REQUIRE_EQ(result.deviating, 2);
    REQUIRE_EQ(result.max_deviation, 0.25);
    REQUIRE_EQ(result.goal_mismatches, 0);
    REQUIRE(result.valid);

    actual[199].z += 0.002f;
    result = crowd::compare_states(expected.data(), actual.data(), 200);
    REQUIRE_EQ(result.deviating, 3);
    REQUIRE_EQ(result.max_deviation, 0.25);
    REQUIRE(!result.valid);
}

TEST_CASE(crowd_state_comparison_rejects_any_other_goal) {
    const std::vector<crowd::StateRecord> expected = make_states(1000);
    for (int field = 0; field < 3; ++field) {
        std::vector<crowd::StateRecord> actual = expected;
        crowd::StateRecord& changed = actual[500];
        if (field == 0) {
            changed.goal_x += 0.002f;
        } else if (field == 1) {
            changed.goal_z += 0.002f;
        } else {
            ++changed.goal_count;
        }
        const crowd::StateComparison result = crowd::compare_states(expected.data(), actual.data(), 1000);
        REQUIRE_EQ(result.deviating, 0);
        REQUIRE_EQ(result.goal_mismatches, 1);
        REQUIRE(!result.valid);
    }
}

TEST_CASE(crowd_state_comparison_counts_nan_as_a_deviation) {
    const std::vector<crowd::StateRecord> expected = make_states(10);
    using Record = crowd::StateRecord;
    for (f32 Record::*const field : {&Record::x, &Record::z, &Record::goal_x, &Record::goal_z}) {
        std::vector<Record> actual = expected;
        actual[3].*field = std::bit_cast<f32>(0x7FC00000u);
        const crowd::StateComparison result = crowd::compare_states(expected.data(), actual.data(), 10);
        REQUIRE_EQ(result.deviating + result.goal_mismatches, 1);
        REQUIRE(!result.valid);
    }
}

// --- Cases expected to end the process ---

namespace {

// Agent 0 was removed and the last agent moved to its row: the order the grid and the hash rely on is broken.
template <class F>
void run_without_agent_zero(const F& use) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(10);
    World& world = simulation.world();
    Entity first{};
    world.for_each(world.query<const crowd::AgentId>(), [&first](Entity entity, const crowd::AgentId& id) {
        if (id.value == 0) {
            first = entity;
        }
    });
    world.destroy_entity(first);
    use(simulation);
}

} // namespace

CHILD_CASE(child_crowd_digest_out_of_order) {
    run_without_agent_zero([](crowd::Simulation& simulation) { (void)simulation.digest(); });
}

CHILD_CASE(child_crowd_spawns_too_many) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(crowd::Simulation::max_agents + 1);
}

CHILD_CASE(child_crowd_spawns_twice) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    crowd::Simulation simulation;
    simulation.init(*jobs);
    simulation.spawn(10);
    simulation.spawn(10);
}

TEST_CASE(crowd_misuse_stops_the_process) {
    test::require_child_stops("child_crowd_digest_out_of_order", "agent 9 is stored at row 0");
    test::require_child_stops("child_crowd_spawns_too_many", "8388609 agents requested, limit is 8388608");
    test::require_child_stops("child_crowd_spawns_twice", "agents are already spawned");
}

#if defined(WIMBLE_ASSERTS)

CHILD_CASE(child_crowd_steps_out_of_order) {
    run_without_agent_zero([](crowd::Simulation& simulation) { simulation.step(); });
}

TEST_CASE(crowd_step_checks_the_agent_order) {
    test::require_child_stops("child_crowd_steps_out_of_order", "agents are not stored in the order of their numbers");
}

#endif
