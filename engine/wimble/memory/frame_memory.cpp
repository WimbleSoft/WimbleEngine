#include "wimble/memory/frame_memory.h"

#include <new>

namespace wimble {

void FrameMemory::init(const FrameMemoryDesc& desc) {
    WIMBLE_ASSERT(slots_ == nullptr && desc.slot_count != 0);
    const usize storage_bytes = desc.slot_count * sizeof(Slot);
    check_memory(storage_.init({.tag = MemoryTag::frame, .reserve_bytes = storage_bytes}), MemoryTag::frame,
                 storage_bytes);
    void* const storage = storage_.alloc(storage_bytes, alignof(Slot));
    check_memory(storage != nullptr, MemoryTag::frame, storage_bytes);
    slots_ = static_cast<Slot*>(storage);
    slot_count_ = desc.slot_count;
    current_ = 0;

    // Each arena reserves addresses for the whole budget, so the budget is the only limit.
    const usize limit = memory_usage(MemoryTag::frame).limit;
    check_memory(desc.initial_commit <= limit, MemoryTag::frame, desc.initial_commit);
    for (u32 i = 0; i < slot_count_; ++i) {
        Slot* const slot = new (&slots_[i]) Slot;
        for (Arena& arena : slot->arenas) {
            const bool ok = arena.init(
                {.tag = MemoryTag::frame, .reserve_bytes = limit, .initial_commit = desc.initial_commit});
            check_memory(ok, MemoryTag::frame, desc.initial_commit);
        }
    }
}

void FrameMemory::destroy() {
    for (u32 i = 0; i < slot_count_; ++i) {
        slots_[i].~Slot();
    }
    slots_ = nullptr;
    slot_count_ = 0;
    storage_.destroy();
}

void FrameMemory::next_frame() {
    current_ ^= 1;
    for (u32 i = 0; i < slot_count_; ++i) {
        slots_[i].arenas[current_].reset();
    }
}

} // namespace wimble
