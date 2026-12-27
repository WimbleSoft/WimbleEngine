#pragma once

#include "wimble/core/types.h"
#include "wimble/ecs/entity.h"
#include "wimble/ecs/virtual_array.h"

namespace wimble {

struct EntityRecord {
    u32 generation; // boş ve emekli yuvada 0: verilmemiş tutamaç geçerli görünmez
    u32 archetype;
    u32 chunk; // boş yuvada bir sonraki tutamacın nesli
    u32 row; // boş yuvada sonraki boş yuva
};

// Tutamaçtan entity'nin yerine. Boşalan yuvalar son giren ilk çıkar sırasıyla yeniden kullanılır.
class EntityTable {
public:
    // first_generation, nesil taşmasını denemek içindir.
    void init(u32 max_entities, u32 first_generation = 1);
    void destroy();

    // Yeri place ile yazılana kadar belirsizdir.
    [[nodiscard]] Entity create();
    void release(Entity entity);
    void place(Entity entity, u32 archetype, u32 chunk, u32 row);

    // Tutamaç geçersizse null.
    [[nodiscard]] const EntityRecord* find(Entity entity) const {
        if (entity.index >= records_.size() || entity.generation == 0) {
            return nullptr;
        }
        const EntityRecord& record = records_[entity.index];
        return record.generation == entity.generation ? &record : nullptr;
    }

    [[nodiscard]] u32 alive_count() const { return alive_count_; }

private:
    static constexpr u32 none = 0xFFFFFFFF;

    VirtualArray<EntityRecord> records_;
    u32 first_free_ = none;
    u32 alive_count_ = 0;
    u32 first_generation_ = 1;
};

} // namespace wimble
