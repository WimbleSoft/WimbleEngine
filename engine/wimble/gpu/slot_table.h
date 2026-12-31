#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

namespace wimble::gpu {

// A handle table with fixed capacity. It keeps only places and generations, the resource itself is in the backend's
// arrays.
template <class H>
class SlotTable {
public:
    [[nodiscard]] bool init(Arena& storage, u32 capacity) {
        generations_ = storage.alloc_array<u32>(capacity);
        free_ = storage.alloc_array<u32>(capacity);
        if (generations_ == nullptr || free_ == nullptr) {
            return false;
        }
        capacity_ = capacity;
        free_count_ = capacity;
        for (u32 i = 0; i < capacity; ++i) {
            generations_[i] = 1;
            free_[i] = capacity - 1 - i;
        }
        return true;
    }

    // An invalid handle if the table is full.
    [[nodiscard]] H take() {
        if (free_count_ == 0) {
            return {};
        }
        const u32 index = free_[--free_count_];
        return {index, generations_[index]};
    }

    // The handle becomes invalid at once, the place is not given out again until release: a frame in flight can still
    // use the index.
    void retire(H handle) {
        ++generations_[index_of(handle)];
    }

    void release(u32 index) {
        WIMBLE_ASSERT(free_count_ < capacity_);
        free_[free_count_++] = index;
    }

    [[nodiscard]] u32 index_of(H handle) const {
        WIMBLE_ASSERT(handle.valid() && handle.index < capacity_ && generations_[handle.index] == handle.generation,
                      "stale gpu handle: index=%u generation=%u", handle.index, handle.generation);
        return handle.index;
    }

private:
    u32* generations_ = nullptr;
    u32* free_ = nullptr;
    u32 free_count_ = 0;
    u32 capacity_ = 0;
};

} // namespace wimble::gpu
