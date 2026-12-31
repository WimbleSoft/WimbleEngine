#include "ecs/ecs_support.h"
#include "memory/budget_scope.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/ecs/world.h"

#include <atomic>
#include <thread>

using namespace wimble;
using test::Huge;
using test::Number;
using test::Position;
using test::Tag;
using test::Velocity;

TEST_CASE(ecs_query_sees_archetypes_created_later) {
    test::register_components();
    World world;
    world.init();
    world.create_entity(Number{1});
    const auto numbers = world.query<const Number>();
    REQUIRE_EQ(numbers.entity_count(), 1);
    world.create_entity(Number{2}, Position{});
    world.create_entity(Position{});
    const Entity moved = world.create_entity(Velocity{});
    REQUIRE_EQ(numbers.entity_count(), 2);
    world.add<Number>(moved, {4});
    REQUIRE_EQ(numbers.entity_count(), 3);

    u64 sum = 0;
    world.for_each(numbers, [&sum](Entity, const Number& number) { sum += number.value; });
    REQUIRE_EQ(sum, 7);
}

TEST_CASE(ecs_query_with_and_without) {
    test::register_components();
    World world;
    world.init();
    world.create_entity(Number{1});
    world.create_entity(Number{2}, Tag{});
    world.create_entity(Number{4}, Tag{}, Velocity{});
    world.create_entity(Number{8}, Velocity{});
    world.create_entity(Tag{});
    const auto sum = [&world](const auto& query) {
        u64 total = 0;
        world.for_each(query, [&total](Entity, const Number& number) { total += number.value; });
        return total;
    };
    REQUIRE_EQ(sum(world.query<const Number>()), 15);
    REQUIRE_EQ(sum(world.query<const Number, With<Tag>>()), 6);
    REQUIRE_EQ(sum(world.query<const Number, Without<Tag>>()), 9);
    REQUIRE_EQ(sum(world.query<const Number, With<Tag>, Without<Velocity>>()), 2);
    REQUIRE_EQ(sum(world.query<const Number, With<Tag, Velocity>>()), 4);
    REQUIRE_EQ(sum(world.query<const Number, Without<Tag, Velocity>>()), 1);
}

TEST_CASE(ecs_query_writes_through_several_components) {
    test::register_components();
    World world;
    world.init();
    for (u64 i = 0; i < 3000; ++i) {
        const f32 value = static_cast<f32>(i);
        world.create_entity(Number{i}, Velocity{value, 2.0f * value}, Position{1.0f, 1.0f});
    }
    const auto moving = world.query<Position, const Velocity>();
    world.for_each(moving, [](Entity, Position& position, const Velocity& velocity) {
        position.x += velocity.x;
        position.z += velocity.z;
    });
    usize visited = 0;
    world.for_each(world.query<const Number, const Position>(),
                   [&visited](Entity, const Number& number, const Position& position) {
                       const f32 value = static_cast<f32>(number.value);
                       REQUIRE_EQ(position.x, 1.0f + value);
                       REQUIRE_EQ(position.z, 1.0f + 2.0f * value);
                       ++visited;
                   });
    REQUIRE_EQ(visited, 3000);
}

TEST_CASE(ecs_query_numbers_its_chunks) {
    test::register_components();
    World world;
    world.init();
    const auto numbers = world.query<const Number>();
    REQUIRE_EQ(numbers.chunk_count(), 0);
    REQUIRE_EQ(numbers.entity_count(), 0);
    usize calls = 0;
    world.for_each_chunk(numbers, [&calls](const ChunkView&, const Number*) { ++calls; });
    REQUIRE_EQ(calls, 0);

    // One archetype has several chunks, one is empty, one has a single row per chunk, one has half a chunk.
    for (u64 i = 0; i < 2500; ++i) {
        world.create_entity(Number{i});
    }
    world.destroy_entity(world.create_entity(Number{0}, Velocity{}));
    for (u64 i = 2500; i < 2503; ++i) {
        world.create_entity(Number{i}, Huge{});
    }
    for (u64 i = 2503; i < 2600; ++i) {
        world.create_entity(Number{i}, Tag{});
    }

    usize next_index = 0;
    usize next_first = 0;
    world.for_each_chunk(numbers, [&](const ChunkView& chunk, const Number* values) {
        REQUIRE_EQ(chunk.index, next_index);
        REQUIRE_EQ(chunk.first, next_first);
        REQUIRE_GT(chunk.count, 0);
        for (usize row = 0; row < chunk.count; ++row) {
            REQUIRE_EQ(values[row].value, chunk.first + row);
            REQUIRE(&world.get<const Number>(chunk.entities[row]) == &values[row]);
        }
        ++next_index;
        next_first += chunk.count;
    });
    REQUIRE_EQ(next_index, numbers.chunk_count());
    REQUIRE_GE(next_index, 6);
    REQUIRE_EQ(next_first, 2600);
    REQUIRE_EQ(numbers.entity_count(), 2600);
}

// If every call opened a new record, code that takes its query every frame would fill the memory.
TEST_CASE(ecs_equal_queries_share_their_record) {
    test::register_components();
    const test::BudgetScope scope(MemoryTag::ecs, 64 * mib);
    World world;
    world.init();
    (void)world.query<const Number, Without<Tag>>();
    const usize before = memory_usage(MemoryTag::ecs).current;
    for (int i = 0; i < 1000; ++i) {
        (void)world.query<Number, Without<Tag>>();
    }
    REQUIRE_EQ(memory_usage(MemoryTag::ecs).current, before);
}

// Iterations that only read can be parallel. If the lock counter loses an increment, the next change stops the process.
TEST_CASE(ecs_world_can_be_read_by_two_jobs) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init();
    for (u64 i = 0; i < 100; ++i) {
        world.create_entity(Number{i});
    }
    const auto numbers = world.query<const Number>();
    std::atomic<u64> sum{0};
    for (int round = 0; round < 50; ++round) {
        std::atomic<u32> arrived{0};
        jobs->parallel_for(2, 1, [&](usize, usize, u32) {
            arrived.fetch_add(1);
            while (arrived.load() < 2) {
                std::this_thread::yield();
            }
            u64 local = 0;
            for (int i = 0; i < 1000; ++i) {
                world.for_each(numbers, [&local](Entity, const Number& number) { local += number.value; });
            }
            sum.fetch_add(local);
        });
        world.destroy_entity(world.create_entity(Tag{}));
        test::progress();
    }
    REQUIRE_EQ(sum.load(), u64{50} * 2 * 1000 * 4950);
}

// --- Cases expected to end the process ---

CHILD_CASE(child_ecs_changes_structure_while_iterating) {
    test::register_components();
    World world;
    world.init();
    world.create_entity(Number{1});
    const auto numbers = world.query<const Number>();
    world.for_each(numbers, [&world](Entity entity, const Number&) { world.destroy_entity(entity); });
}

TEST_CASE(ecs_structure_is_fixed_while_iterating) {
    test::require_child_stops("child_ecs_changes_structure_while_iterating",
                              "entity destroyed while systems run or a query is iterated");
}
