#include "support/test.h"
#include "wimble/ecs/entity_table.h"

#include <limits>

using namespace wimble;

TEST_CASE(ecs_entity_handles_go_stale) {
    EntityTable table;
    table.init(100);
    const Entity first = table.create();
    const Entity second = table.create();
    REQUIRE_NE(first.index, second.index);
    REQUIRE_NE(first.generation, 0);
    REQUIRE(table.find(first) != nullptr);
    REQUIRE(table.find(Entity{}) == nullptr);
    REQUIRE(table.find(Entity{2, 1}) == nullptr);

    table.release(first);
    REQUIRE(table.find(first) == nullptr);
    // The next handle has not been given out yet.
    REQUIRE(table.find(Entity{first.index, first.generation + 1}) == nullptr);
    REQUIRE(table.find(second) != nullptr);
    REQUIRE_EQ(table.alive_count(), 1);

    // The slot is used again, the old handle is still invalid.
    const Entity reused = table.create();
    REQUIRE_EQ(reused.index, first.index);
    REQUIRE(table.find(first) == nullptr);
    REQUIRE(table.find(reused) != nullptr);
    REQUIRE_EQ(table.alive_count(), 2);
}

TEST_CASE(ecs_entity_generation_limit_retires_the_slot) {
    constexpr u32 last_generation = std::numeric_limits<u32>::max();
    EntityTable table;
    table.init(100, last_generation - 1);
    const Entity first = table.create();
    table.release(first);
    const Entity last = table.create();
    REQUIRE_EQ(last.index, first.index);
    REQUIRE_EQ(last.generation, last_generation);
    REQUIRE(table.find(last) != nullptr);

    table.release(last);
    REQUIRE(table.find(last) == nullptr);
    REQUIRE(table.find(Entity{last.index, 0}) == nullptr);
    REQUIRE_NE(table.create().index, last.index);
    REQUIRE_NE(table.create().index, last.index);
    REQUIRE_EQ(table.alive_count(), 2);
}
