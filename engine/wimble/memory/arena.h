#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/types.h"
#include "wimble/memory/budget.h"
#include "wimble/memory/retire.h"

#include <bit>
#include <limits>
#include <type_traits>

namespace wimble {

struct ArenaDesc {
    MemoryTag tag;
    usize reserve_bytes;
    usize initial_commit = 0;
    // A power of two, at least one page. The budget is spent in these steps: a request that would fit can return null
    // too, so the step is made smaller for a small budget.
    usize commit_step = 64 * kib;
};

struct ArenaMark {
    usize offset;
};

// Single threaded. The memory does not come zeroed.
class Arena {
public:
    Arena() = default;
    ~Arena() { destroy(); }
    Arena(const Arena&) = delete;
    Arena& operator=(const Arena&) = delete;

    [[nodiscard]] bool init(const ArenaDesc& desc);
    void destroy();

    // If the space or the budget is not enough, returns null and the arena does not change.
    [[nodiscard]] void* alloc(usize bytes, usize alignment = 16) {
        WIMBLE_ASSERT(std::has_single_bit(alignment) && alignment <= 4096);
        // The base is 64 KB aligned, so aligning the offset is enough. committed_ is a multiple of the page and the
        // alignment is at most one page, so start <= committed_ and the subtraction does not overflow.
        const usize start = align_up(offset_, alignment);
        if (bytes > committed_ - start) [[unlikely]] {
            return commit_and_alloc(start, bytes);
        }
        return take(start, bytes);
    }

    template <class T>
    [[nodiscard]] T* alloc_array(usize count) {
        static_assert(std::is_trivially_destructible_v<T>, "arena never runs destructors");
        if (count > std::numeric_limits<usize>::max() / sizeof(T)) {
            return nullptr;
        }
        return static_cast<T*>(alloc(count * sizeof(T), alignof(T)));
    }

    [[nodiscard]] ArenaMark mark() const { return {offset_}; }

    // Only in an arena with a single owner. No wait, submit or parallel_for may come between mark and rewind.
    void rewind(ArenaMark target) {
        WIMBLE_ASSERT(target.offset <= offset_);
        retire_memory(base_ + target.offset, offset_ - target.offset);
        offset_ = target.offset;
    }

    // The committed memory is kept.
    void reset() { rewind({0}); }

    [[nodiscard]] usize used() const { return offset_; }
    [[nodiscard]] usize committed() const { return committed_; }

private:
    [[nodiscard]] void* take(usize start, usize bytes) {
        u8* const result = base_ + start;
        WIMBLE_ASAN_UNPOISON(result, bytes);
        offset_ = start + bytes;
        return result;
    }

    [[nodiscard]] void* commit_and_alloc(usize start, usize bytes);
    [[nodiscard]] bool commit_up_to(usize target);

    u8* base_ = nullptr;
    usize offset_ = 0;
    usize committed_ = 0;
    usize reserved_ = 0;
    usize commit_step_ = 0;
    MemoryTag tag_ = MemoryTag::count;
};

} // namespace wimble
