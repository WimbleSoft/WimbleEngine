#include "ecs/ecs_support.h"
#include "jobs/random.h"
#include "memory/budget_scope.h"
#include "support/heap_counter.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/platform.h"
#include "wimble/ecs/schedule.h"

#include <atomic>
#include <new>
#include <thread>
#include <vector>

using namespace wimble;
using test::Huge;
using test::Id;
using test::Number;
using test::Position;
using test::Tag;
using test::Velocity;

// --- Order ---

namespace {

u32 dice(u64 value, u64 turn, u64 salt) {
    test::Random random{value * 1'000'003 + turn * 101 + salt};
    return random.below(100);
}

// Three systems give conflicting commands to the same entities, create and destroy them.
u64 digest_after_commands(u32 workers) {
    constexpr u64 turns = 30;
    test::JobScope jobs(JobSystemDesc{.worker_count = workers, .queue_capacity = 64});
    World world;
    world.init();
    for (u64 i = 0; i < 4000; ++i) {
        world.create_entity(Number{i});
    }
    const auto numbers = world.query<const Number>();
    u64 turn = 0;
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("change", SystemAccess().read<Number>(), [numbers, &turn](SystemContext& context) {
        context.parallel_for_each(numbers, 1, [&turn](Entity entity, const Number& number, Commands& commands) {
            const u32 pick = dice(number.value, turn, 1);
            const f32 value = static_cast<f32>(pick);
            if (pick < 10) {
                commands.destroy_entity(entity);
            } else if (pick < 25) {
                commands.add<Velocity>(entity, {value, 1.0f});
            } else if (pick < 40) {
                commands.remove<Velocity>(entity);
            } else if (pick < 50) {
                const PendingEntity created = commands.create_entity(Number{number.value * 7 + turn}, Tag{});
                commands.add<Position>(created, {value, 2.0f});
            }
        });
        context.commands().create_entity(Number{turn});
    });
    schedule.add_system("change again", SystemAccess().read<Number>(), [numbers, &turn](SystemContext& context) {
        context.commands().create_entity(Number{turn + 1}, Position{});
        context.parallel_for_each(numbers, 2, [&turn](Entity entity, const Number& number, Commands& commands) {
            const u32 pick = dice(number.value, turn, 2);
            if (pick < 20) {
                commands.add<Velocity>(entity, {static_cast<f32>(pick), 3.0f});
            } else if (pick < 30) {
                commands.add<Tag>(entity);
            } else if (pick < 40) {
                commands.remove<Tag>(entity);
            }
        });
    });
    // Many short parts.
    schedule.add_system("create", SystemAccess(), [&turn](SystemContext& context) {
        context.parallel_for(150, 1, [&turn](usize begin, usize, Commands& commands) {
            commands.create_entity(Number{begin * 13 + turn});
        });
    });
    schedule.build();
    for (; turn < turns; ++turn) {
        schedule.update();
        // Commands the second system gives to destroyed entities.
        REQUIRE_GT(schedule.skipped_commands(), 0);
    }
    test::require_consistent(world);
    test::progress();
    return test::digest(world);
}

} // namespace

TEST_CASE(ecs_commands_give_the_same_world_with_any_worker_count) {
    test::register_components();
    const u64 expected = digest_after_commands(1);
    for (const u32 workers : {2u, 7u, 32u}) {
        for (u32 repeat = 0; repeat < 3; ++repeat) {
            REQUIRE_EQ(digest_after_commands(workers), expected);
        }
    }
}

TEST_CASE(ecs_commands_apply_in_recording_order) {
    constexpr u32 turns = 500 / test::slow_divisor;
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 7});
    World world;
    world.init();
    Entity entities[5];
    for (Entity& entity : entities) {
        entity = world.create_entity();
    }
    std::atomic<bool> second_done{false};
    Schedule schedule;
    schedule.init(world, *jobs);
    // The system added later finishes first, its commands must still be applied later.
    schedule.add_system("first", SystemAccess(), [&](SystemContext& context) {
        while (!second_done.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        Commands& commands = context.commands();
        for (const Entity entity : entities) {
            commands.add<Number>(entity, {1});
        }
        context.parallel_for(100, 1, [&](usize begin, usize, Commands& part) {
            // A nested call does not change the part's place in the order.
            context.parallel_for(2, 1, [](usize, usize, Commands&) {});
            for (int i = 1; i < 4; ++i) {
                part.add<Number>(entities[i], {begin + 10});
            }
        });
        commands.add<Number>(entities[2], {5});
        commands.add<Number>(entities[3], {5});
        context.parallel_for(50, 1, [&](usize begin, usize, Commands& part) {
            part.add<Number>(entities[3], {begin + 1000});
        });
    });
    schedule.add_system("second", SystemAccess(), [&](SystemContext& context) {
        context.commands().add<Number>(entities[4], {2});
        second_done.store(true, std::memory_order_release);
    });
    schedule.build();

    const u64 expected[5] = {1, 109, 5, 1049, 2};
    for (u32 turn = 0; turn < turns; ++turn) {
        second_done.store(false);
        schedule.update();
        for (int i = 0; i < 5; ++i) {
            REQUIRE_EQ(world.get<const Number>(entities[i]).value, expected[i]);
            world.remove<Number>(entities[i]);
        }
    }
}

// --- Targets ---

TEST_CASE(ecs_later_commands_reach_a_pending_entity) {
    constexpr usize parts = 40;
    test::register_components();
    for (const u32 workers : {1u, 7u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers});
        World world;
        world.init();
        Schedule schedule;
        schedule.init(world, *jobs);
        schedule.add_system("create", SystemAccess(), [](SystemContext& context) {
            context.parallel_for(parts, 1, [](usize begin, usize, Commands& commands) {
                const PendingEntity full = commands.create_entity(Id{begin}, Number{1}, Tag{});
                const PendingEntity bare = commands.create_entity();
                commands.add<Number>(full, {begin * 2});
                commands.add<Position>(full);
                commands.add<Id>(bare, {begin + 1000});
                commands.remove<Tag>(full);
                commands.add<Velocity>(bare, {3.0f, 4.0f});

                // A command after the destruction is skipped.
                const PendingEntity destroyed = commands.create_entity(Id{begin + 2000});
                commands.destroy_entity(destroyed);
                commands.add<Number>(destroyed, {1});
            });
            // The body's writer is the same on both sides of the parallel call.
            const PendingEntity around = context.commands().create_entity(Id{3000});
            context.parallel_for(2, 1, [](usize, usize, Commands&) {});
            context.commands().add<Velocity>(around, {1.0f, 1.0f});
            context.commands().add<Number>(around, {77});
        });
        schedule.build();
        schedule.update();

        REQUIRE_EQ(schedule.skipped_commands(), parts);
        REQUIRE_EQ(world.entities().alive_count(), 2 * parts + 1);
        test::require_consistent(world);
        usize full_count = 0;
        world.for_each(world.query<const Id, const Number, const Position, Without<Tag, Velocity>>(),
                       [&](Entity, const Id& id, const Number& number, const Position& position) {
                           REQUIRE_EQ(number.value, id.value * 2);
                           REQUIRE_EQ(position.x, 0.0f);
                           ++full_count;
                       });
        REQUIRE_EQ(full_count, parts);
        usize bare_count = 0;
        world.for_each(world.query<const Id, const Velocity, Without<Number>>(),
                       [&](Entity, const Id& id, const Velocity& velocity) {
                           REQUIRE_EQ(id.value, 1000 + bare_count);
                           REQUIRE_EQ(velocity.z, 4.0f);
                           ++bare_count;
                       });
        REQUIRE_EQ(bare_count, parts);
        u64 around_value = 0;
        world.for_each(world.query<const Id, const Number, Without<Position>>(),
                       [&](Entity, const Id& id, const Number& number) {
                           REQUIRE_EQ(id.value, 3000);
                           around_value = number.value;
                       });
        REQUIRE_EQ(around_value, 77);
    }
}

TEST_CASE(ecs_commands_to_dead_entities_are_skipped) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init();
    const Entity dead = world.create_entity(Number{1});
    world.destroy_entity(dead);
    const Entity alive = world.create_entity(Number{2}); // the same slot
    REQUIRE_EQ(alive.index, dead.index);
    const u64 before = test::digest(world);
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("late", SystemAccess(), [dead](SystemContext& context) {
        Commands& commands = context.commands();
        commands.add<Number>(dead, {3});
        commands.add<Tag>(dead);
        commands.remove<Number>(dead);
        commands.destroy_entity(dead);
        commands.destroy_entity(Entity{});
    });
    schedule.build();
    schedule.update();
    REQUIRE_EQ(schedule.skipped_commands(), 5);
    REQUIRE_EQ(test::digest(world), before);
}

TEST_CASE(ecs_command_can_be_larger_than_a_block) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    const Entity target = world.create_entity(Number{1});
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("large", SystemAccess(), [target](SystemContext& context) {
        Huge huge{};
        huge.values[0] = 1;
        huge.values[8999] = 2;
        Commands& commands = context.commands();
        commands.create_entity(Id{1}, huge);
        commands.add<Number>(target, {5});
        commands.add(target, huge);
        commands.add<Number>(target, {6});
    });
    schedule.build();
    schedule.update();
    usize found = 0;
    world.for_each(world.query<const Huge>(), [&found](Entity, const Huge& huge) {
        REQUIRE_EQ(huge.values[0], 1);
        REQUIRE_EQ(huge.values[8999], 2);
        ++found;
    });
    REQUIRE_EQ(found, 2);
    REQUIRE_EQ(world.get<const Number>(target).value, 6);
}

// --- Memory ---

// With a single worker the order is known: while the first part waits for the job at the very bottom of the queue, it
// runs the second part first.
TEST_CASE(ecs_waiting_part_does_not_mix_streams) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    JobSystem* const system = &*jobs;
    bool second_ran_inside = false;
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("mixed", SystemAccess(), [&, system](SystemContext& context) {
        JobCounter bottom;
        bool second_done = false;
        system->submit(&bottom, [](u32) {});
        context.parallel_for(2, 1, [&](usize begin, usize, Commands& commands) {
            const auto record = [&commands](u64 first, u64 last) {
                for (u64 i = first; i < last; ++i) {
                    commands.create_entity(Number{i});
                }
            };
            if (begin == 0) {
                record(0, 100);
                system->wait(bottom);
                second_ran_inside = second_done;
                record(100, 200);
            } else {
                record(200, 400);
                second_done = true;
            }
        });
        system->wait(bottom);
    });
    schedule.build();
    schedule.update();
    REQUIRE(second_ran_inside);
    u64 next = 0;
    world.for_each(world.query<const Number>(), [&next](Entity, const Number& number) {
        REQUIRE_EQ(number.value, next);
        ++next;
    });
    REQUIRE_EQ(next, 400);
}

TEST_CASE(ecs_warm_update_does_not_allocate) {
    constexpr u64 count = 200;
    test::register_components();
    const test::BudgetScope ecs_scope(MemoryTag::ecs, 64 * mib);
    const test::BudgetScope command_scope(MemoryTag::commands, 16 * mib);
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init();
    const auto numbers = world.query<const Number>();
    Schedule schedule;
    schedule.init(world, *jobs);
    REQUIRE_GE(memory_usage(MemoryTag::commands).current, 4 * ScheduleDesc{}.command_commit);
    // Every update renews all entities, and the commands of a frame fit in the 64 KB reserved per worker up front.
    schedule.add_system("replace", SystemAccess().read<Number>(), [numbers](SystemContext& context) {
        context.parallel_for(count, 8, [](usize begin, usize end, Commands& commands) {
            for (usize i = begin; i < end; ++i) {
                commands.create_entity(Number{i});
            }
        });
        context.parallel_for_each(numbers, 1, [](Entity entity, const Number&, Commands& commands) {
            commands.destroy_entity(entity);
        });
    });
    schedule.build();
    for (int turn = 0; turn < 20; ++turn) {
        schedule.update();
    }

    // That the counter works is first confirmed with a deliberate allocation.
    const u64 probe = test::heap_new_count();
    ::operator delete(::operator new(16));
    REQUIRE_EQ(test::heap_new_count() - probe, 1);

    const u64 news = test::heap_new_count();
    const u64 mallocs = test::heap_malloc_count();
    const u64 commits = platform::vm_commit_call_count();
    for (int turn = 0; turn < 300; ++turn) {
        schedule.update();
    }
    const u64 news_after = test::heap_new_count();
    const u64 mallocs_after = test::heap_malloc_count();
    REQUIRE_EQ(platform::vm_commit_call_count(), commits);
    REQUIRE_EQ(news_after, news);
    REQUIRE_EQ(mallocs_after, mallocs);
    REQUIRE_EQ(world.entities().alive_count(), count);
    REQUIRE_EQ(schedule.skipped_commands(), 0);
}

// In each round a different worker records many commands. One round needs a quarter of the limit, if the memory grew
// with the worker count it would run out in the fourth round.
TEST_CASE(ecs_command_memory_does_not_grow_with_the_workers) {
    constexpr u32 workers = 8;
    constexpr u64 commands_per_turn = 250;
    test::register_components();
    const test::BudgetScope scope(MemoryTag::commands, 8 * mib);
    test::JobScope jobs(JobSystemDesc{.worker_count = workers});
    World world;
    world.init();
    const Entity dead = world.create_entity();
    world.destroy_entity(dead);
    JobSystem* const system = &*jobs;
    u32 turn = 0;
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("heavy", SystemAccess(), [&turn, system, dead](SystemContext& context) {
        std::atomic<u32> started{0};
        // Each worker gets exactly one part, the one whose turn it is records. The target is dead: the world does not
        // change.
        context.parallel_for(workers, 1, [&](usize, usize, Commands& commands) {
            started.fetch_add(1, std::memory_order_acq_rel);
            while (started.load(std::memory_order_acquire) != workers) {
                std::this_thread::yield();
            }
            if (system->worker_index() == turn % workers) {
                for (u64 i = 0; i < commands_per_turn; ++i) {
                    commands.add(dead, Huge{});
                }
            }
        });
    });
    schedule.build();
    for (; turn < 3 * workers; ++turn) {
        schedule.update();
        REQUIRE_EQ(schedule.skipped_commands(), commands_per_turn);
        test::progress();
    }
}

// --- Cases expected to end the process ---

#if defined(WIMBLE_ASSERTS)

namespace {

template <class F>
void run_body(const F& body) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("suspect", SystemAccess(), body);
    schedule.build();
    schedule.update();
}

} // namespace

CHILD_CASE(child_ecs_nested_part_records) {
    run_body([](SystemContext& context) {
        context.parallel_for(1, 1, [&context](usize, usize, Commands&) {
            context.parallel_for(1, 1, [](usize, usize, Commands& inner) { inner.create_entity(); });
        });
    });
}

CHILD_CASE(child_ecs_nested_part_records_through_the_outer_writer) {
    run_body([](SystemContext& context) {
        context.parallel_for(1, 1, [&context](usize, usize, Commands& outer) {
            context.parallel_for(1, 1, [&outer](usize, usize, Commands&) { outer.create_entity(); });
        });
    });
}

CHILD_CASE(child_ecs_part_records_through_the_body_writer) {
    run_body([](SystemContext& context) {
        context.parallel_for(1, 1, [&context](usize, usize, Commands&) { context.commands().create_entity(); });
    });
}

// Returning from its own nested call must not open a closed writer.
CHILD_CASE(child_ecs_nested_part_records_after_its_own_call) {
    run_body([](SystemContext& context) {
        context.parallel_for(1, 1, [&context](usize, usize, Commands&) {
            context.parallel_for(1, 1, [&context](usize, usize, Commands& inner) {
                context.parallel_for(1, 1, [](usize, usize, Commands&) {});
                inner.create_entity();
            });
        });
    });
}

CHILD_CASE(child_ecs_pending_entity_leaves_its_part) {
    run_body([](SystemContext& context) {
        const PendingEntity pending = context.commands().create_entity();
        context.parallel_for(1, 1, [&pending](usize, usize, Commands& commands) { commands.destroy_entity(pending); });
    });
}

TEST_CASE(ecs_commands_are_only_recorded_by_their_part) {
    for (const char* const name :
         {"child_ecs_nested_part_records", "child_ecs_nested_part_records_through_the_outer_writer",
          "child_ecs_part_records_through_the_body_writer", "child_ecs_nested_part_records_after_its_own_call"}) {
        test::require_child_stops(name, "commands recorded inside a parallel_for");
    }
    test::require_child_stops("child_ecs_pending_entity_leaves_its_part", "belongs to other commands");
}

#endif
