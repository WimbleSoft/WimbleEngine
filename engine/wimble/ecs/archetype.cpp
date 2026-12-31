#include "wimble/ecs/archetype.h"

#include "wimble/core/assert.h"
#include "wimble/memory/budget.h"

#include <new>

namespace wimble {

namespace {

usize array_bytes(usize rows, usize size) {
    return align_up(rows * size, 64);
}

usize layout_bytes(const Column* columns, u32 column_count, usize rows) {
    usize total = array_bytes(rows, sizeof(Entity));
    for (u32 i = 0; i < column_count; ++i) {
        total += array_bytes(rows, columns[i].size);
    }
    return total;
}

usize rows_per_chunk(const Column* columns, u32 column_count) {
    usize row_bytes = sizeof(Entity);
    for (u32 i = 0; i < column_count; ++i) {
        row_bytes += columns[i].size;
    }
    // Goes down from an upper bound found without counting the alignment padding.
    usize rows = chunk_bytes / row_bytes;
    while (rows != 0 && layout_bytes(columns, column_count, rows) > chunk_bytes) {
        --rows;
    }
    return rows;
}

[[noreturn]] void fail_too_large(const Column* columns, u32 column_count) {
    char names[512];
    usize length = 0;
    const auto append = [&names, &length](const char* text) {
        for (; *text != '\0' && length + 1 < sizeof(names); ++text) {
            names[length++] = *text;
        }
    };
    for (u32 i = 0; i < column_count; ++i) {
        append(i == 0 ? "" : ", ");
        append(component_info(columns[i].component).name);
    }
    names[length] = '\0';
    detail::check_failed("rows_per_chunk != 0", __FILE__, __LINE__, "one entity does not fit in a chunk: %s", names);
}

} // namespace

Archetype* create_archetype(Arena& storage, const ComponentMask& mask, u32 index, u32 max_chunks) {
    Column columns[max_components];
    u32 column_count = 0;
    for (u32 component = 0; component < max_components; ++component) {
        if (mask.test(component)) {
            const u32 size = component_info(component).size;
            if (size != 0) {
                columns[column_count++] = {component, size, 0};
            }
        }
    }
    const usize rows = rows_per_chunk(columns, column_count);
    if (rows == 0) {
        fail_too_large(columns, column_count);
    }

    void* const memory = storage.alloc(sizeof(Archetype), alignof(Archetype));
    check_memory(memory != nullptr, MemoryTag::ecs, sizeof(Archetype));
    Column* const stored = storage.alloc_array<Column>(column_count);
    check_memory(stored != nullptr, MemoryTag::ecs, column_count * sizeof(Column));

    Archetype* const archetype = new (memory) Archetype;
    archetype->mask = mask;
    archetype->index = index;
    archetype->capacity = static_cast<u32>(rows);
    archetype->column_count = column_count;
    archetype->columns = stored;
    archetype->chunks.init(MemoryTag::ecs, max_chunks);
    for (u16& offset : archetype->offsets) {
        offset = Archetype::no_column;
    }
    usize offset = array_bytes(rows, sizeof(Entity));
    for (u32 i = 0; i < column_count; ++i) {
        columns[i].offset = static_cast<u32>(offset);
        stored[i] = columns[i];
        archetype->offsets[columns[i].component] = static_cast<u16>(offset);
        offset += array_bytes(rows, columns[i].size);
    }
    return archetype;
}

} // namespace wimble
