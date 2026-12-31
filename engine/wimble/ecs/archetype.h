#pragma once

#include "wimble/core/types.h"
#include "wimble/ecs/component.h"
#include "wimble/ecs/entity.h"
#include "wimble/ecs/virtual_array.h"
#include "wimble/memory/arena.h"

namespace wimble {

inline constexpr usize chunk_bytes = 16 * kib;

struct Column {
    u32 component;
    u32 size;
    u32 offset; // in the chunk
};

// Entities with the same set of components. The last row always moves into a removed row, so all chunks but the last
// are full and the row counts follow from a single entity_count.
struct Archetype {
    static constexpr u16 no_column = 0xFFFF;

    ComponentMask mask;
    u32 index = 0; // in World::archetypes
    u32 capacity = 0; // rows per chunk
    u32 entity_count = 0;
    u32 column_count = 0;
    const Column* columns = nullptr; // in increasing component order, without tags
    VirtualArray<u8*> chunks;
    u16 offsets[max_components]; // from the component to the array's place, no_column if it has no array

    [[nodiscard]] u32 rows_in_chunk(usize chunk) const {
        return chunk + 1 < chunks.size() ? capacity : entity_count - static_cast<u32>(chunk) * capacity;
    }
    // The entity array is at the start of the chunk.
    [[nodiscard]] Entity* entities(usize chunk) const { return reinterpret_cast<Entity*>(chunks[chunk]); }
};

// WIMBLE_CHECK if not even one row fits in a chunk. The memory comes from storage, the world calls the destructor.
[[nodiscard]] Archetype* create_archetype(Arena& storage, const ComponentMask& mask, u32 index, u32 max_chunks);

} // namespace wimble
