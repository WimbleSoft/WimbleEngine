#include "wimble/ecs/entity_table.h"

#include "wimble/core/assert.h"

#include <limits>

namespace wimble {

void EntityTable::init(u32 max_entities, u32 first_generation) {
    WIMBLE_ASSERT(first_generation != 0);
    records_.init(MemoryTag::ecs, max_entities, 64 * kib);
    first_free_ = none;
    alive_count_ = 0;
    first_generation_ = first_generation;
}

void EntityTable::destroy() {
    records_.destroy();
    first_free_ = none;
    alive_count_ = 0;
}

Entity EntityTable::create() {
    ++alive_count_;
    if (first_free_ != none) {
        const u32 index = first_free_;
        EntityRecord& record = records_[index];
        first_free_ = record.row;
        record.generation = record.chunk;
        return {index, record.generation};
    }
    const u32 index = static_cast<u32>(records_.size());
    records_.push({first_generation_, 0, 0, 0});
    return {index, first_generation_};
}

void EntityTable::release(Entity entity) {
    WIMBLE_ASSERT(find(entity) != nullptr);
    EntityRecord& record = records_[entity.index];
    --alive_count_;
    const u32 generation = record.generation;
    record.generation = 0;
    if (generation == std::numeric_limits<u32>::max()) {
        // If the generation wrapped around, old handles would become valid again, so the slot is never used again.
        return;
    }
    record.chunk = generation + 1;
    record.row = first_free_;
    first_free_ = entity.index;
}

void EntityTable::place(Entity entity, u32 archetype, u32 chunk, u32 row) {
    WIMBLE_ASSERT(find(entity) != nullptr);
    EntityRecord& record = records_[entity.index];
    record.archetype = archetype;
    record.chunk = chunk;
    record.row = row;
}

} // namespace wimble
