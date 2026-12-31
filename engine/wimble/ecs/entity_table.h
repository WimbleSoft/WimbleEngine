#pragma once

#include "wimble/core/types.h"
#include "wimble/ecs/entity.h"
#include "wimble/ecs/virtual_array.h"

namespace wimble {

struct EntityRecord {
    u32 generation; // 0 in empty and retired slots: a handle never given out does not look valid
    u32 archetype;
    u32 chunk; // in an empty slot, the generation of the next handle
    u32 row; // in an empty slot, the next empty slot
};

// From a handle to the entity's place. Freed slots are reused last in, first out.
class EntityTable {
public:
    // first_generation is for testing generation overflow.
    void init(u32 max_entities, u32 first_generation = 1);
    void destroy();

    // Its place is undefined until written with place.
    [[nodiscard]] Entity create();
    void release(Entity entity);
    void place(Entity entity, u32 archetype, u32 chunk, u32 row);

    // Null if the handle is invalid.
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
