#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

namespace wimble {

struct FrameMemoryDesc {
    u32 slot_count; // genellikle worker sayısı
    usize initial_commit = 256 * kib; // arena başına, her yuvada iki arena var
};

// N. karede alınan bellek N+1. karenin sonuna kadar geçerlidir. Bir yuvayı aynı anda tek thread kullanır.
// Geri sarma bilerek yok: wait aynı worker'da başka işleri de çalıştırır, geri sarma onların belleğini silerdi.
// Bellek yetmezse WIMBLE_CHECK.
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

    // Hiçbir yuva kullanılmıyorken çağrılır.
    void next_frame();

private:
    // Komşu worker'ların arenaları aynı önbellek satırına düşmesin.
    struct alignas(64) Slot {
        Arena arenas[2];
    };

    Arena storage_;
    Slot* slots_ = nullptr;
    u32 slot_count_ = 0;
    u32 current_ = 0;
};

} // namespace wimble
