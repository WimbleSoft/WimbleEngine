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
    u32 offset; // chunk içinde
};

// Aynı bileşen kümesini taşıyan entity'ler. Silinen satıra her zaman son satır taşınır, bu yüzden sonuncusu
// dışındaki bütün chunk'lar doludur ve satır sayıları tek bir entity_count'tan çıkar.
struct Archetype {
    static constexpr u16 no_column = 0xFFFF;

    ComponentMask mask;
    u32 index = 0; // World::archetypes içinde
    u32 capacity = 0; // chunk başına satır
    u32 entity_count = 0;
    u32 column_count = 0;
    const Column* columns = nullptr; // artan bileşen sırasıyla, etiketler yok
    VirtualArray<u8*> chunks;
    u16 offsets[max_components]; // bileşenden dizinin yerine, dizisi yoksa no_column

    [[nodiscard]] u32 rows_in_chunk(usize chunk) const {
        return chunk + 1 < chunks.size() ? capacity : entity_count - static_cast<u32>(chunk) * capacity;
    }
    // Entity dizisi chunk'ın başındadır.
    [[nodiscard]] Entity* entities(usize chunk) const { return reinterpret_cast<Entity*>(chunks[chunk]); }
};

// Chunk'a tek satır bile sığmıyorsa WIMBLE_CHECK. Bellek storage'dan gelir, yıkıcıyı dünya çağırır.
[[nodiscard]] Archetype* create_archetype(Arena& storage, const ComponentMask& mask, u32 index, u32 max_chunks);

} // namespace wimble
