#include "wimble/ecs/world.h"

#include "wimble/memory/budget.h"

#include <atomic>
#include <bit>
#include <cstring>
#include <new>

namespace wimble {

namespace {

constexpr u32 empty_slot = 0xFFFFFFFF;
constexpr usize storage_reserve_bytes = 256 * mib;

// Number of the last world created in the process.
constinit std::atomic<u64> g_last_world_id{0};

void write_component(const Archetype& archetype, u32 chunk, u32 row, const ComponentValue& value) {
    const usize size = component_info(value.component).size;
    if (size == 0) {
        return;
    }
    u8* const target = archetype.chunks[chunk] + archetype.offsets[value.component] + row * size;
    if (value.data != nullptr) {
        // The value can be a reference to the component itself.
        std::memmove(target, value.data, size);
    } else {
        std::memset(target, 0, size);
    }
}

} // namespace

void World::init(const WorldDesc& desc) {
    WIMBLE_CHECK(archetype_table_ == nullptr, "world is already initialized");
    WIMBLE_CHECK(desc.max_entities != 0 && desc.max_chunks != 0 && desc.max_archetypes != 0,
                 "world limits must not be zero");
    check_memory(storage_.init({.tag = MemoryTag::ecs, .reserve_bytes = storage_reserve_bytes}), MemoryTag::ecs,
                 storage_reserve_bytes);
    check_memory(chunk_pool_.init({.tag = MemoryTag::ecs, .block_size = chunk_bytes, .capacity = desc.max_chunks}),
                 MemoryTag::ecs, desc.max_chunks * sizeof(u32));
    entities_.init(desc.max_entities);
    archetypes_.init(MemoryTag::ecs, desc.max_archetypes);

    const u32 table_size = std::bit_ceil(desc.max_archetypes * 2);
    archetype_table_ = storage_.alloc_array<u32>(table_size);
    check_memory(archetype_table_ != nullptr, MemoryTag::ecs, table_size * sizeof(u32));
    for (u32 i = 0; i < table_size; ++i) {
        archetype_table_[i] = empty_slot;
    }
    table_mask_ = table_size - 1;
    max_archetypes_ = desc.max_archetypes;
    max_chunks_ = desc.max_chunks;
    id_ = g_last_world_id.fetch_add(1, std::memory_order_relaxed) + 1;
}

void World::destroy() {
    if (archetype_table_ == nullptr) {
        return;
    }
    check_unlocked("world destroyed");
    id_ = 0;
    for (Archetype* const archetype : archetypes_) {
        archetype->~Archetype();
    }
    for (QueryState* query = queries_; query != nullptr;) {
        QueryState* const next = query->next;
        query->~QueryState();
        query = next;
    }
    queries_ = nullptr;
    archetype_table_ = nullptr;
    resource_count_ = 0;
    archetypes_.destroy();
    entities_.destroy();
    chunk_pool_.destroy();
    storage_.destroy();
}

// --- Structural change ---

Entity World::create(const ComponentValue* values, u32 count) {
    check_unlocked("entity created");
    ComponentMask mask;
    for (u32 i = 0; i < count; ++i) {
        mask.add(values[i].component);
    }
    Archetype& archetype = find_or_create_archetype(mask);
    const Entity entity = entities_.create();
    const RowPosition position = append_row(archetype, entity);
    for (u32 i = 0; i < count; ++i) {
        write_component(archetype, position.chunk, position.row, values[i]);
    }
    return entity;
}

void World::destroy_entity(Entity entity) {
    check_unlocked("entity destroyed");
    const EntityRecord& record = record_of(entity);
    remove_row(*archetypes_[record.archetype], {record.chunk, record.row});
    entities_.release(entity);
}

void World::add_component(Entity entity, u32 component, const void* value) {
    check_unlocked("component added");
    const EntityRecord& record = record_of(entity);
    const Archetype& archetype = *archetypes_[record.archetype];
    const ComponentValue added{component, value};
    if (archetype.mask.test(component)) {
        write_component(archetype, record.chunk, record.row, added);
        return;
    }
    ComponentMask mask = archetype.mask;
    mask.add(component);
    move_entity(entity, find_or_create_archetype(mask), &added);
}

void World::remove_component(Entity entity, u32 component) {
    check_unlocked("component removed");
    const Archetype& archetype = archetype_of(entity);
    if (!archetype.mask.test(component)) {
        return;
    }
    ComponentMask mask = archetype.mask;
    mask.remove(component);
    move_entity(entity, find_or_create_archetype(mask), nullptr);
}

void World::move_entity(Entity entity, Archetype& target, const ComponentValue* added) {
    // A copy: append_row turns the record to the new place.
    const EntityRecord from = record_of(entity);
    Archetype& source = *archetypes_[from.archetype];
    const RowPosition to = append_row(target, entity);
    const u8* const source_data = source.chunks[from.chunk];
    u8* const target_data = target.chunks[to.chunk];
    for (u32 i = 0; i < target.column_count; ++i) {
        const Column& column = target.columns[i];
        const u16 source_offset = source.offsets[column.component];
        if (source_offset != Archetype::no_column) {
            const usize size = column.size;
            std::memcpy(target_data + column.offset + to.row * size, source_data + source_offset + from.row * size,
                        size);
        }
    }
    // Before the old row is removed: the value can be a reference into a component in the old row.
    if (added != nullptr) {
        write_component(target, to.chunk, to.row, *added);
    }
    remove_row(source, {from.chunk, from.row});
}

World::RowPosition World::append_row(Archetype& archetype, Entity entity) {
    if (archetype.entity_count == archetype.chunks.size() * archetype.capacity) {
        void* const chunk = chunk_pool_.alloc();
        if (chunk == nullptr) [[unlikely]] {
            check_memory(false, MemoryTag::ecs, chunk_bytes);
        }
        archetype.chunks.push(static_cast<u8*>(chunk));
    }
    const u32 chunk = static_cast<u32>(archetype.chunks.size() - 1);
    const u32 row = archetype.entity_count - chunk * archetype.capacity;
    ++archetype.entity_count;
    archetype.entities(chunk)[row] = entity;
    entities_.place(entity, archetype.index, chunk, row);
    return {chunk, row};
}

// Does not touch the removed entity's record in the table.
void World::remove_row(Archetype& archetype, RowPosition position) {
    const u32 last_chunk = static_cast<u32>(archetype.chunks.size() - 1);
    const u32 last_row = archetype.rows_in_chunk(last_chunk) - 1;
    u8* const last_data = archetype.chunks[last_chunk];
    if (position.chunk != last_chunk || position.row != last_row) {
        u8* const data = archetype.chunks[position.chunk];
        for (u32 i = 0; i < archetype.column_count; ++i) {
            const Column& column = archetype.columns[i];
            const usize size = column.size;
            std::memcpy(data + column.offset + position.row * size, last_data + column.offset + last_row * size, size);
        }
        const Entity moved = archetype.entities(last_chunk)[last_row];
        archetype.entities(position.chunk)[position.row] = moved;
        entities_.place(moved, archetype.index, position.chunk, position.row);
    }
    --archetype.entity_count;
    if (last_row == 0) {
        archetype.chunks.pop();
        chunk_pool_.free(last_data);
    }
}

// --- Archetype and query ---

Archetype& World::find_or_create_archetype(const ComponentMask& mask) {
    u32 slot = static_cast<u32>(mask.hash()) & table_mask_;
    while (archetype_table_[slot] != empty_slot) {
        Archetype& known = *archetypes_[archetype_table_[slot]];
        if (known.mask == mask) {
            return known;
        }
        slot = (slot + 1) & table_mask_;
    }

    const u32 index = static_cast<u32>(archetypes_.size());
    WIMBLE_CHECK(index < max_archetypes_, "world is full: %u archetypes", max_archetypes_);
    Archetype* const archetype = create_archetype(storage_, mask, index, max_chunks_);
    archetypes_.push(archetype);
    archetype_table_[slot] = index;
    for (QueryState* query = queries_; query != nullptr; query = query->next) {
        if (query->matches(mask)) {
            query->archetypes.push(archetype);
        }
    }
    return *archetype;
}

const QueryState* World::find_or_create_query(const ComponentMask& required, const ComponentMask& excluded) {
    check_unlocked("query created");
    for (const QueryState* query = queries_; query != nullptr; query = query->next) {
        if (query->required == required && query->excluded == excluded) {
            return query;
        }
    }
    void* const memory = storage_.alloc(sizeof(QueryState), alignof(QueryState));
    check_memory(memory != nullptr, MemoryTag::ecs, sizeof(QueryState));
    QueryState* const query = new (memory) QueryState;
    query->required = required;
    query->excluded = excluded;
    query->archetypes.init(MemoryTag::ecs, max_archetypes_);
    for (Archetype* const archetype : archetypes_) {
        if (query->matches(archetype->mask)) {
            query->archetypes.push(archetype);
        }
    }
    query->next = queries_;
    queries_ = query;
    return query;
}

u32 World::find_or_add_resource(const char* name, const void* object) {
    check_unlocked("resource added");
    for (u32 i = 0; i < resource_count_; ++i) {
        if (resource_objects_[i] == object) {
            return i;
        }
    }
    WIMBLE_CHECK(resource_count_ < max_resources, "resource '%s' exceeds the limit of %u", name, max_resources);
    resource_names_[resource_count_] = name;
    resource_objects_[resource_count_] = object;
    return resource_count_++;
}

void World::check_unlocked(const char* action) const {
    WIMBLE_CHECK(!running_ && iterating_.load(std::memory_order_relaxed) == 0,
                 "%s while systems run or a query is iterated", action);
}

} // namespace wimble
