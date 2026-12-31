#include "ecs/ecs_support.h"
#include "memory/budget_scope.h"
#include "support/test.h"
#include "wimble/ecs/world.h"

#include <vector>

using namespace wimble;
using test::Aligned;
using test::Bytes3;
using test::Huge;
using test::Number;
using test::Position;
using test::Tag;
using test::Velocity;

namespace {

// While only one archetype has entities.
const Archetype& only_archetype(const World& world) {
    const Archetype* found = nullptr;
    for (const Archetype* const archetype : world.archetypes()) {
        if (archetype->entity_count != 0) {
            REQUIRE(found == nullptr);
            found = archetype;
        }
    }
    REQUIRE(found != nullptr);
    return *found;
}

usize used_chunks(const World& world) {
    usize total = 0;
    for (const Archetype* const archetype : world.archetypes()) {
        total += archetype->chunks.size();
    }
    return total;
}

} // namespace

TEST_CASE(ecs_chunk_layout_is_aligned_and_as_full_as_possible) {
    test::register_components();
    World world;
    world.init();
    world.create_entity(Position{}, Bytes3{}, Aligned{}, Tag{});
    const Archetype& archetype = only_archetype(world);
    REQUIRE_EQ(archetype.column_count, 3);

    const auto layout_bytes = [](usize rows) {
        return align_up(rows * sizeof(Entity), 64) + align_up(rows * sizeof(Position), 64) +
               align_up(rows * sizeof(Bytes3), 64) + align_up(rows * sizeof(Aligned), 64);
    };
    REQUIRE_LE(layout_bytes(archetype.capacity), 16384);
    REQUIRE_GT(layout_bytes(archetype.capacity + 1), 16384);

    REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(archetype.chunks[0]) % 64, 0);
    usize end = archetype.capacity * sizeof(Entity);
    for (u32 i = 0; i < archetype.column_count; ++i) {
        const Column& column = archetype.columns[i];
        REQUIRE_EQ(column.offset % 64, 0);
        REQUIRE_GE(column.offset, end);
        end = column.offset + usize{archetype.capacity} * column.size;
    }
    REQUIRE_LE(end, 16384);
}

TEST_CASE(ecs_rows_cross_the_chunk_boundary) {
    test::register_components();
    World world;
    world.init();
    std::vector<Entity> entities;
    entities.push_back(world.create_entity(Number{0}));
    const Archetype& archetype = only_archetype(world);
    const u32 capacity = archetype.capacity;
    for (u64 i = 1; i < capacity; ++i) {
        entities.push_back(world.create_entity(Number{i}));
    }
    REQUIRE_EQ(archetype.chunks.size(), 1);
    entities.push_back(world.create_entity(Number{capacity}));
    REQUIRE_EQ(archetype.chunks.size(), 2);
    REQUIRE_EQ(archetype.rows_in_chunk(0), capacity);
    REQUIRE_EQ(archetype.rows_in_chunk(1), 1);

    // The single row of the second chunk is moved to the gap in the first chunk.
    world.destroy_entity(entities[3]);
    REQUIRE_EQ(archetype.chunks.size(), 1);
    REQUIRE_EQ(archetype.entity_count, capacity);
    test::require_consistent(world);
    for (u64 i = 0; i <= capacity; ++i) {
        REQUIRE_EQ(world.is_alive(entities[i]), i != 3);
        if (i != 3) {
            REQUIRE_EQ(world.get<const Number>(entities[i]).value, i);
        }
    }

    // When the last row itself is removed nothing is moved.
    world.destroy_entity(entities[capacity - 1]);
    test::require_consistent(world);
    REQUIRE_EQ(world.get<const Number>(entities[capacity]).value, capacity);

    for (u64 i = 0; i <= capacity; ++i) {
        if (world.is_alive(entities[i])) {
            world.destroy_entity(entities[i]);
        }
    }
    REQUIRE_EQ(archetype.chunks.size(), 0);
    test::require_consistent(world);
}

TEST_CASE(ecs_archetype_with_only_tags) {
    test::register_components();
    World world;
    world.init();
    const auto tagged = world.query<With<Tag>>();
    std::vector<Entity> entities;
    for (int i = 0; i < 2049; ++i) {
        entities.push_back(world.create_entity(Tag{}));
    }
    const Archetype& archetype = only_archetype(world);
    REQUIRE_EQ(archetype.column_count, 0);
    REQUIRE_EQ(archetype.capacity, 16384 / sizeof(Entity));
    REQUIRE_EQ(archetype.chunks.size(), 2);

    usize visited = 0;
    world.for_each(tagged, [&](Entity entity) { REQUIRE(entity == entities[visited++]); });
    REQUIRE_EQ(visited, entities.size());

    world.destroy_entity(entities[0]);
    test::require_consistent(world);
    REQUIRE(world.has<Tag>(entities.back()));
    world.remove<Tag>(entities.back());
    REQUIRE(!world.has<Tag>(entities.back()));
    REQUIRE_EQ(tagged.entity_count(), 2047);
    test::require_consistent(world);
}

TEST_CASE(ecs_archetype_with_one_entity_per_chunk) {
    test::register_components();
    World world;
    world.init();
    std::vector<Entity> entities;
    for (u64 i = 0; i < 3; ++i) {
        entities.push_back(world.create_entity(Number{i}, Huge{}));
        world.get<Huge>(entities.back()).values[8999] = static_cast<u8>(i + 1);
    }
    const Archetype& archetype = only_archetype(world);
    REQUIRE_EQ(archetype.capacity, 1);
    REQUIRE_EQ(archetype.chunks.size(), 3);
    world.destroy_entity(entities[1]);
    REQUIRE_EQ(archetype.chunks.size(), 2);
    test::require_consistent(world);
    for (const u64 i : {u64{0}, u64{2}}) {
        REQUIRE_EQ(world.get<const Number>(entities[i]).value, i);
        REQUIRE_EQ(world.get<const Huge>(entities[i]).values[8999], i + 1);
    }
}

TEST_CASE(ecs_adding_and_removing_components_keeps_the_others) {
    test::register_components();
    World world;
    world.init();
    std::vector<Entity> entities;
    for (u64 i = 0; i < 100; ++i) {
        const Bytes3 bytes{{static_cast<u8>(i), static_cast<u8>(i + 1), static_cast<u8>(i + 2)}};
        entities.push_back(world.create_entity(Number{i}, bytes));
    }
    const auto require_values = [&world, &entities] {
        for (u64 i = 0; i < 100; ++i) {
            REQUIRE_EQ(world.get<const Number>(entities[i]).value, i);
            REQUIRE_EQ(world.get<const Bytes3>(entities[i]).values[0], i);
            REQUIRE_EQ(world.get<const Bytes3>(entities[i]).values[2], i + 2);
        }
        test::require_consistent(world);
    };
    for (u64 i = 0; i < 100; i += 2) {
        world.add<Velocity>(entities[i], {static_cast<f32>(i), -1.0f});
    }
    require_values();
    for (u64 i = 0; i < 100; ++i) {
        REQUIRE_EQ(world.has<Velocity>(entities[i]), i % 2 == 0);
        if (i % 2 == 0) {
            REQUIRE_EQ(world.get<const Velocity>(entities[i]).x, static_cast<f32>(i));
        }
    }

    // Adding one that exists only changes the value, removing one that does not exist has no effect.
    const usize archetypes = world.archetypes().size();
    world.add<Velocity>(entities[0], {5.0f, 6.0f});
    REQUIRE_EQ(world.get<const Velocity>(entities[0]).x, 5.0f);
    world.remove<Velocity>(entities[1]);
    REQUIRE_EQ(world.archetypes().size(), archetypes);
    require_values();

    for (const Entity entity : entities) {
        world.remove<Velocity>(entity);
    }
    require_values();
    REQUIRE_EQ(only_archetype(world).entity_count, 100);
}

TEST_CASE(ecs_component_added_without_a_value_is_zero) {
    test::register_components();
    World world;
    world.init();
    const Entity entity = world.create_entity(Position{});
    // The same row and chunk are used full first.
    world.add<Number>(entity, {~u64{0}});
    world.remove<Number>(entity);
    world.add<Number>(entity);
    REQUIRE_EQ(world.get<const Number>(entity).value, 0);
    world.add<Number>(entity, {7});
    world.add<Number>(entity);
    REQUIRE_EQ(world.get<const Number>(entity).value, 0);
}

namespace {

struct Holder {
    Velocity velocity;
};

} // namespace

// If the old row were removed before the value was read, the velocity of the last row that took its place would be
// added.
TEST_CASE(ecs_added_value_may_live_in_the_moved_row) {
    test::register_components();
    register_component<Holder>("holder");
    World world;
    world.init();
    const Entity first = world.create_entity(Holder{{1.0f, 2.0f}});
    world.create_entity(Holder{{3.0f, 4.0f}});
    world.add<Velocity>(first, world.get<const Holder>(first).velocity);
    REQUIRE_EQ(world.get<const Velocity>(first).x, 1.0f);
    REQUIRE_EQ(world.get<const Velocity>(first).z, 2.0f);
}

TEST_CASE(ecs_empty_chunks_return_to_the_pool) {
    test::register_components();
    World world;
    // A single chunk that does not return exhausts the memory in the next round.
    world.init({.max_chunks = 4});
    for (int turn = 0; turn < 20; ++turn) {
        std::vector<Entity> entities;
        for (int i = 0; i < 4; ++i) {
            entities.push_back(turn % 2 == 0 ? world.create_entity(Huge{}) : world.create_entity(Huge{}, Tag{}));
        }
        REQUIRE_EQ(used_chunks(world), 4);
        for (const Entity entity : entities) {
            world.destroy_entity(entity);
        }
        REQUIRE_EQ(used_chunks(world), 0);
    }
}

TEST_CASE(ecs_world_returns_all_memory) {
    test::register_components();
    const test::BudgetScope scope(MemoryTag::ecs, 64 * mib);
    World world;
    int objects[3] = {};
    for (int& object : objects) {
        world.init();
        for (u64 i = 0; i < 5000; ++i) {
            world.create_entity(Number{i}, Position{});
        }
        REQUIRE_EQ((world.query<const Number, With<Position>>().entity_count()), 5000);
        // A new world starts from scratch: no empty slot or resource is left from the previous round.
        const Entity last = world.create_entity();
        REQUIRE_EQ(last.index, 5000);
        world.destroy_entity(last);
        REQUIRE_EQ(world.add_resource("object", object).index, 0);
        world.destroy();
        REQUIRE_EQ(memory_usage(MemoryTag::ecs).current, 0);
    }
}

// --- Cases expected to end the process ---

namespace {

struct TooLarge {
    u8 values[16384];
};

} // namespace

CHILD_CASE(child_ecs_component_does_not_fit) {
    test::register_components();
    register_component<TooLarge>("too_large");
    World world;
    world.init();
    world.create_entity(Number{1}, TooLarge{});
}

CHILD_CASE(child_ecs_destroys_twice) {
    test::register_components();
    World world;
    world.init();
    const Entity entity = world.create_entity(Number{1});
    world.destroy_entity(entity);
    world.create_entity(Number{2}); // the old handle is invalid even if the slot is full
    world.destroy_entity(entity);
}

CHILD_CASE(child_ecs_gets_a_missing_component) {
    test::register_components();
    World world;
    world.init();
    world.get<Velocity>(world.create_entity(Number{1})).x = 1.0f;
}

CHILD_CASE(child_ecs_runs_out_of_chunks) {
    test::register_components();
    World world;
    world.init({.max_chunks = 1});
    world.create_entity(Huge{});
    world.create_entity(Huge{});
}

TEST_CASE(ecs_world_misuse_stops_the_process) {
    test::require_child_stops("child_ecs_component_does_not_fit", "does not fit in a chunk: number, too_large");
    test::require_child_stops("child_ecs_destroys_twice", "is not alive");
    test::require_child_stops("child_ecs_gets_a_missing_component", "has no component 'velocity'");
    test::require_child_stops("child_ecs_runs_out_of_chunks", "out of memory: tag=ecs requested=16384");
}
