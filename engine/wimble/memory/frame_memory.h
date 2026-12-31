#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

namespace wimble {

struct FrameMemoryDesc {
    u32 slot_count; // usually the worker count
    usize initial_commit = 256 * kib; // per arena, each slot has two arenas
};

// Memory taken in frame N is valid until the end of frame N+1. Only one thread uses a slot at a time.
// There is no rewind on purpose: wait also runs other jobs on the same worker, and a rewind would delete their memory.
// WIMBLE_CHECK if memory runs out.
class FrameMemory {
public:
    FrameMemory() = default;
    ~FrameMemory() { destroy(); }
    FrameMemory(const FrameMemory&) = delete;
    FrameMemory& operator=(const FrameMemory&) = delete;

    void init(const FrameMemoryDesc& desc);
    void destroy();

    [[nodiscard]] void* alloc(u32 slot, usize bytes, usize alignment = 16) {
        WIMBLE_ASSERT(slot < slot_count_);
        void* const result = slots_[slot].arenas[current_].alloc(bytes, alignment);
        if (result == nullptr) [[unlikely]] {
            check_memory(false, MemoryTag::frame, bytes);
        }
        return result;
    }

    // Called while no slot is in use.
    void next_frame();

private:
    // The arenas of neighboring workers must not fall on the same cache line.
    struct alignas(64) Slot {
        Arena arenas[2];
    };

    Arena storage_;
    Slot* slots_ = nullptr;
    u32 slot_count_ = 0;
    u32 current_ = 0;
};

} // namespace wimble
