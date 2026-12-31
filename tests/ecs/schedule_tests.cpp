#include "ecs/ecs_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/ecs/schedule.h"

#include <atomic>
#include <thread>
#include <vector>

using namespace wimble;
using test::Id;
using test::Number;
using test::Position;
using test::run_one_system;
using test::Tag;
using test::Velocity;

TEST_CASE(ecs_access_conflicts_only_when_one_side_writes) {
    test::register_components();
    World world;
    world.init();
    int first_object = 0;
    int second_object = 0;
    const Resource<int> first = world.add_resource("first", first_object);
    const Resource<int> second = world.add_resource("second", second_object);

    const SystemAccess none{};
    const SystemAccess reads_number = SystemAccess().read<Number, Position>();
    const SystemAccess writes_number = SystemAccess().write<Number>().read<Velocity>();
    const SystemAccess writes_position = SystemAccess().write<Position>();
    const SystemAccess reads_first = SystemAccess().read(first);
    const SystemAccess writes_first = SystemAccess().write(first);
    const SystemAccess writes_second = SystemAccess().write(second);
    struct Case {
        const SystemAccess* a;
        const SystemAccess* b;
        bool conflict;
    };
    const Case cases[] = {
        {&none, &writes_number, false},          {&reads_number, &reads_number, false},
        {&reads_number, &writes_number, true},   {&writes_number, &writes_number, true},
        {&writes_number, &writes_position, false}, {&reads_number, &writes_position, true},
        {&reads_first, &reads_first, false},     {&reads_first, &writes_first, true},
        {&writes_first, &writes_first, true},    {&writes_first, &writes_second, false},
        {&reads_number, &writes_first, false},
    };
    for (const Case& it : cases) {
        REQUIRE_EQ(it.a->conflicts_with(*it.b), it.conflict);
        REQUIRE_EQ(it.b->conflicts_with(*it.a), it.conflict);
    }
}

// A system that declares it writes must be able to read the same data without declaring it separately.
TEST_CASE(ecs_declared_write_allows_reading) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    const Entity entity = world.create_entity(Number{5});
    const auto numbers = world.query<const Number>();
    u64 shared = 7;
    const Resource<u64> resource = world.add_resource("shared", shared);
    u64 sum = 0;
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system(
        "reader", SystemAccess().write<Number>().write(resource), [&, numbers](SystemContext& context) {
            context.for_each(numbers, [&sum](Entity, const Number& number) { sum += number.value; });
            sum += context.get<const Number>(entity).value + context.read(resource);
        });
    schedule.build();
    schedule.update();
    REQUIRE_EQ(sum, 17);
}

// All bits of the resource mask: if those after 32 were shifted wrongly, separate resources would conflict.
TEST_CASE(ecs_all_64_resources_are_distinct) {
    World world;
    world.init();
    int objects[World::max_resources] = {};
    std::vector<Resource<int>> resources;
    for (int& object : objects) {
        resources.push_back(world.add_resource("resource", object));
    }
    for (u32 i = 0; i < World::max_resources; ++i) {
        const SystemAccess one = SystemAccess().write(resources[i]);
        for (u32 k = 0; k < World::max_resources; ++k) {
            REQUIRE_EQ(one.conflicts_with(SystemAccess().read(resources[k])), i == k);
            REQUIRE_EQ(one.can_write_resource(k), i == k);
        }
    }
}

// Systems that write an object registered under two names must not run at the same time.
TEST_CASE(ecs_one_object_is_one_resource) {
    World world;
    world.init();
    int object = 0;
    int other = 0;
    const Resource<int> first = world.add_resource("first", object);
    const Resource<int> second = world.add_resource("second", other);
    const Resource<int> again = world.add_resource("again", object);
    REQUIRE_NE(second.index, first.index);
    REQUIRE_EQ(again.index, first.index);
    REQUIRE(SystemAccess().write(again).conflicts_with(SystemAccess().write(first)));
}

namespace {

// Not atomic on purpose: if the order is not kept, readers see an intermediate value.
struct Shared {
    u64 value = 0;
};

} // namespace

TEST_CASE(ecs_systems_sharing_a_resource_keep_their_order) {
    constexpr u32 turns = 2000 / test::slow_divisor;
    constexpr usize reader_count = 3;
    for (const u32 workers : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers});
        World world;
        world.init();
        Shared shared;
        const Resource<Shared> resource = world.add_resource("shared", shared);
        u64 between[reader_count] = {};
        u64 after[reader_count] = {};

        Schedule schedule;
        schedule.init(world, *jobs);
        schedule.add_system("triple", SystemAccess().write(resource), [resource](SystemContext& context) {
            Shared& target = context.write(resource);
            target.value = target.value * 3 + 1;
        });
        for (u64& seen : between) {
            u64* const out = &seen;
            schedule.add_system("read triple", SystemAccess().read(resource),
                                [resource, out](SystemContext& context) { *out = context.read(resource).value; });
        }
        schedule.add_system("quintuple", SystemAccess().write(resource), [resource](SystemContext& context) {
            Shared& target = context.write(resource);
            target.value = target.value * 5 + 2;
        });
        for (u64& seen : after) {
            u64* const out = &seen;
            schedule.add_system("read quintuple", SystemAccess().read(resource),
                                [resource, out](SystemContext& context) { *out = context.read(resource).value; });
        }
        schedule.build();

        u64 expected = 0;
        for (u32 turn = 0; turn < turns; ++turn) {
            schedule.update();
            expected = expected * 3 + 1;
            for (const u64 seen : between) {
                REQUIRE_EQ(seen, expected);
            }
            expected = expected * 5 + 2;
            for (const u64 seen : after) {
                REQUIRE_EQ(seen, expected);
            }
        }
        test::progress();
    }
}

// The systems wait for each other: if they were put in order the watchdog would end the test.
TEST_CASE(ecs_systems_without_conflicts_run_together) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init();
    Shared shared;
    const Resource<Shared> resource = world.add_resource("shared", shared);
    std::atomic<u32> arrived{0};
    const auto meet = [&arrived](SystemContext&) {
        arrived.fetch_add(1);
        while (arrived.load() < 2) {
            std::this_thread::yield();
        }
    };
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("first", SystemAccess().read<Number>().write<Position>().read(resource), meet);
    schedule.add_system("second", SystemAccess().read<Number>().write<Velocity>().read(resource), meet);
    schedule.build();
    for (int turn = 0; turn < 50; ++turn) {
        arrived.store(0);
        schedule.update();
        REQUIRE_EQ(arrived.load(), 2);
    }
}

TEST_CASE(ecs_schedule_without_systems_updates) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init();
    const Entity entity = world.create_entity();
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.build();
    schedule.update();
    schedule.update();
    REQUIRE(world.is_alive(entity));
    REQUIRE_EQ(schedule.skipped_commands(), 0);
    // The world must be changeable again.
    world.destroy_entity(entity);
    REQUIRE_EQ(world.entities().alive_count(), 0);
}

TEST_CASE(ecs_parallel_iteration_matches_the_serial_order) {
    test::register_components();
    for (const u32 workers : {1u, 2u, 7u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers});
        World world;
        world.init();
        const auto counted = world.query<Number, const Id>();
        for (u64 i = 0; i < 6000; ++i) {
            if (i % 3 == 0) {
                world.create_entity(Id{i}, Number{0}, Tag{});
            } else {
                world.create_entity(Id{i}, Number{0});
            }
        }
        world.create_entity(Id{9999}); // not in the query
        const usize total = counted.entity_count();
        REQUIRE_EQ(total, 6000);
        std::vector<Entity> expected;
        world.for_each(counted, [&expected](Entity entity, Number&, const Id&) { expected.push_back(entity); });

        std::vector<Entity> by_chunk(total);
        std::vector<Entity> by_index(total);
        std::vector<Entity> by_context(total);
        Schedule schedule;
        schedule.init(world, *jobs);
        schedule.add_system(
            "visit", SystemAccess().write<Number>().read<Id>(), [&, counted](SystemContext& context) {
                context.parallel_for_each(counted, 1, [](Entity, Number& number, const Id& id, Commands&) {
                    number.value += id.value;
                });
                context.parallel_for_each_chunk(
                    counted, 2, [&](const ChunkView& chunk, Number* numbers, const Id* ids, Commands&) {
                        for (usize row = 0; row < chunk.count; ++row) {
                            REQUIRE_EQ(numbers[row].value, ids[row].value);
                            ++numbers[row].value;
                            by_chunk[chunk.first + row] = chunk.entities[row];
                        }
                    });
                // A parallel call independent of the query, reaches chunks by number.
                context.parallel_for(counted.chunk_count(), 1, [&](usize begin, usize end, Commands&) {
                    REQUIRE_EQ(end, begin + 1);
                    context.visit_chunk(counted, begin, [&](const ChunkView& chunk, Number* numbers, const Id* ids) {
                        REQUIRE_EQ(chunk.index, begin);
                        for (usize row = 0; row < chunk.count; ++row) {
                            REQUIRE_EQ(numbers[row].value, ids[row].value + 1);
                            by_index[chunk.first + row] = chunk.entities[row];
                        }
                    });
                });
                usize next = 0;
                context.for_each(counted, [&](Entity entity, Number&, const Id&) { by_context[next++] = entity; });
                REQUIRE_EQ(next, total);
            });
        schedule.build();
        schedule.update();
        REQUIRE(by_chunk == expected);
        REQUIRE(by_index == expected);
        REQUIRE(by_context == expected);
        world.for_each(counted, [](Entity, Number& number, const Id& id) { REQUIRE_EQ(number.value, id.value + 1); });
    }
}

TEST_CASE(ecs_context_gets_single_components) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    const Entity source = world.create_entity(Number{5});
    const Entity target = world.create_entity(Position{}, Number{1});
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("copy", SystemAccess().read<Number>().write<Position>(), [=](SystemContext& context) {
        context.get<Position>(target).x = static_cast<f32>(context.get<const Number>(source).value);
    });
    schedule.build();
    schedule.update();
    REQUIRE_EQ(world.get<const Position>(target).x, 5.0f);
}

namespace {

void spin_for(u64 duration_ns) {
    const u64 end = platform::now_ns() + duration_ns;
    while (platform::now_ns() < end) {
        cpu_relax();
    }
}

} // namespace

TEST_CASE(ecs_system_times_do_not_count_waiting) {
    constexpr u64 ms = 1'000'000;
    for (const u32 workers : {1u, 4u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers});
        World world;
        world.init();
        Schedule schedule;
        schedule.init(world, *jobs);
        schedule.add_system("idle", SystemAccess(), [](SystemContext&) {});
        const SystemId busy = schedule.add_system("busy", SystemAccess(), [](SystemContext& context) {
            spin_for(2 * ms);
            context.parallel_for(4, 1, [&context](usize, usize, Commands&) {
                spin_for(ms);
                context.parallel_for(2, 1, [](usize, usize, Commands&) { spin_for(ms); });
            });
        });
        schedule.build();
        // Twice: the times are of the last update, they do not add up.
        schedule.update();
        schedule.update();
        const SystemTimes times = schedule.times(busy);
        // The total work is 2 + 4 + 8, the longest chain 2 + 1 + 1.
        REQUIRE_GE(times.work_ns, 14 * ms);
        REQUIRE_GE(times.wall_ns, 4 * ms);
        if (workers == 1) {
            // If the time of a waiting part counted too, the total would exceed the wall time.
            REQUIRE_LE(times.work_ns, times.wall_ns);
        }
    }
}

// --- Cases expected to end the process ---

CHILD_CASE(child_ecs_structure_changes_in_a_system) {
    test::register_components();
    run_one_system(SystemAccess(), [](SystemContext&, World& world, Entity) { world.create_entity(); });
}

CHILD_CASE(child_ecs_query_created_in_a_system) {
    test::register_components();
    run_one_system(SystemAccess(), [](SystemContext&, World& world, Entity) { (void)world.query<const Number>(); });
}

TEST_CASE(ecs_structure_is_fixed_while_systems_run) {
    test::require_child_stops("child_ecs_structure_changes_in_a_system", "entity created while systems run");
    test::require_child_stops("child_ecs_query_created_in_a_system", "query created while systems run");
}

#if defined(WIMBLE_ASSERTS)

namespace {

template <class T, class F>
void run_with_query(const SystemAccess& access, const F& body) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    world.create_entity(Number{1});
    const auto numbers = world.query<T>();
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("suspect", access, [numbers, &body](SystemContext& context) { body(context, numbers); });
    schedule.build();
    schedule.update();
}

} // namespace

CHILD_CASE(child_ecs_undeclared_read) {
    test::register_components();
    run_with_query<const Number>(SystemAccess().read<Position>(), [](SystemContext& context, const auto& numbers) {
        context.for_each(numbers, [](Entity, const Number&) {});
    });
}

CHILD_CASE(child_ecs_undeclared_write) {
    test::register_components();
    run_with_query<Number>(SystemAccess().read<Number>(), [](SystemContext& context, const auto& numbers) {
        context.for_each_chunk(numbers, [](const ChunkView&, Number*) {});
    });
}

CHILD_CASE(child_ecs_undeclared_parallel_rows) {
    test::register_components();
    run_with_query<Number>(SystemAccess().read<Number>(), [](SystemContext& context, const auto& numbers) {
        context.parallel_for_each(numbers, 1, [](Entity, Number&, Commands&) {});
    });
}

CHILD_CASE(child_ecs_undeclared_parallel_chunks) {
    test::register_components();
    run_with_query<Number>(SystemAccess().read<Number>(), [](SystemContext& context, const auto& numbers) {
        context.parallel_for_each_chunk(numbers, 1, [](const ChunkView&, Number*, Commands&) {});
    });
}

CHILD_CASE(child_ecs_undeclared_visit) {
    test::register_components();
    run_with_query<Number>(SystemAccess().read<Number>(), [](SystemContext& context, const auto& numbers) {
        context.visit_chunk(numbers, 0, [](const ChunkView&, Number*) {});
    });
}

CHILD_CASE(child_ecs_visit_past_the_last_chunk) {
    test::register_components();
    run_with_query<const Number>(SystemAccess().read<Number>(), [](SystemContext& context, const auto& numbers) {
        context.visit_chunk(numbers, 1, [](const ChunkView&, const Number*) {});
    });
}

CHILD_CASE(child_ecs_undeclared_get_read) {
    test::register_components();
    run_one_system(SystemAccess(), [](SystemContext& context, World&, Entity entity) {
        (void)context.get<const Number>(entity);
    });
}

CHILD_CASE(child_ecs_undeclared_get_write) {
    test::register_components();
    run_one_system(SystemAccess().read<Number>(), [](SystemContext& context, World&, Entity entity) {
        context.get<Number>(entity).value = 2;
    });
}

CHILD_CASE(child_ecs_get_around_the_context) {
    test::register_components();
    run_one_system(SystemAccess().write<Number>(), [](SystemContext&, World& world, Entity entity) {
        world.get<Number>(entity).value = 2;
    });
}

namespace {

// A system that declares the resource with declare and uses it with use.
template <class Declare, class Use>
void run_with_resource(const Declare& declare, const Use& use) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    Shared shared;
    const Resource<Shared> resource = world.add_resource("shared", shared);
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("suspect", declare(resource),
                        [resource, &use](SystemContext& context) { use(context, resource); });
    schedule.build();
    schedule.update();
}

} // namespace

CHILD_CASE(child_ecs_undeclared_resource_read) {
    run_with_resource([](const Resource<Shared>&) { return SystemAccess(); },
                      [](SystemContext& context, const Resource<Shared>& resource) { (void)context.read(resource); });
}

CHILD_CASE(child_ecs_undeclared_resource_write) {
    run_with_resource([](const Resource<Shared>& resource) { return SystemAccess().read(resource); },
                      [](SystemContext& context, const Resource<Shared>& resource) {
                          context.write(resource).value = 1;
                      });
}

TEST_CASE(ecs_undeclared_access_is_caught) {
    test::require_child_stops("child_ecs_undeclared_read", "'suspect' reads component 'number'");
    for (const char* const name :
         {"child_ecs_undeclared_write", "child_ecs_undeclared_parallel_rows", "child_ecs_undeclared_parallel_chunks",
          "child_ecs_undeclared_visit", "child_ecs_undeclared_get_write"}) {
        test::require_child_stops(name, "'suspect' writes component 'number'");
    }
    test::require_child_stops("child_ecs_undeclared_get_read", "'suspect' reads component 'number'");
    test::require_child_stops("child_ecs_get_around_the_context", "through SystemContext::get");
    test::require_child_stops("child_ecs_undeclared_resource_read", "'suspect' reads resource 'shared'");
    test::require_child_stops("child_ecs_undeclared_resource_write", "'suspect' writes resource 'shared'");
}

TEST_CASE(ecs_visited_chunk_must_exist) {
    test::require_child_stops("child_ecs_visit_past_the_last_chunk", "index < query.chunk_count()");
}

#endif
