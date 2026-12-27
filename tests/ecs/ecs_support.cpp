#include "ecs/ecs_support.h"

#include "support/test.h"

#include <cstring>
#include <string>

namespace wimble::test {

namespace {

void mix(u64& hash, const void* data, usize bytes) {
    const u8* source = static_cast<const u8*>(data);
    while (bytes != 0) {
        u64 word = 0;
        const usize step = bytes < sizeof(word) ? bytes : sizeof(word);
        std::memcpy(&word, source, step);
        hash = (hash ^ word) * 0x9E3779B97F4A7C15;
        hash ^= hash >> 32;
        source += step;
        bytes -= step;
    }
}

} // namespace

void register_components() {
    register_component<Id>("id");
    register_component<Number>("number");
    register_component<Position>("position");
    register_component<Velocity>("velocity");
    register_component<Bytes3>("bytes3");
    register_component<Aligned>("aligned");
    register_component<Large>("large");
    register_component<Huge>("huge");
    register_component<Tag>("tag");
    register_component<OtherTag>("other_tag");
}

u64 digest(const World& world) {
    u64 hash = 1;
    for (const Archetype* const archetype : world.archetypes()) {
        mix(hash, &archetype->entity_count, sizeof(archetype->entity_count));
        for (usize chunk = 0; chunk < archetype->chunks.size(); ++chunk) {
            const usize rows = archetype->rows_in_chunk(chunk);
            mix(hash, archetype->entities(chunk), rows * sizeof(Entity));
            for (u32 i = 0; i < archetype->column_count; ++i) {
                const Column& column = archetype->columns[i];
                mix(hash, &column.component, sizeof(column.component));
                mix(hash, archetype->chunks[chunk] + column.offset, rows * column.size);
            }
        }
    }
    return hash;
}

void require_consistent(const World& world) {
    usize total = 0;
    for (const Archetype* const archetype : world.archetypes()) {
        const usize capacity = archetype->capacity;
        REQUIRE_EQ(archetype->chunks.size(), (archetype->entity_count + capacity - 1) / capacity);
        for (usize chunk = 0; chunk < archetype->chunks.size(); ++chunk) {
            const u32 rows = archetype->rows_in_chunk(chunk);
            for (u32 row = 0; row < rows; ++row) {
                const EntityRecord* const record = world.entities().find(archetype->entities(chunk)[row]);
                REQUIRE(record != nullptr);
                REQUIRE_EQ(record->archetype, archetype->index);
                REQUIRE_EQ(record->chunk, chunk);
                REQUIRE_EQ(record->row, row);
            }
            total += rows;
        }
    }
    REQUIRE_EQ(total, world.entities().alive_count());
}

void require_child_check(const char* name, const char* message) {
    const ChildResult result = run_child(name);
    if (result.exit_code != 3 || result.error.find(message) == std::string::npos) {
        fail(__FILE__, __LINE__,
             std::string(name) + " exited with " + std::to_string(result.exit_code) + ", expected 3 and \"" + message +
                 "\", stderr:\n" + result.error);
    }
}

} // namespace wimble::test
