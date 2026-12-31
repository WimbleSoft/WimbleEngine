#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/budget.h"

#include <atomic>

namespace wimble {

struct BlockPoolDesc {
    MemoryTag tag;
    usize block_size; // rounded up to a multiple of 64
    u32 capacity;
    // A power of two, at least one page. The budget is spent in these steps: a request that would fit can return null
    // too, so the step is made smaller for a small budget.
    usize commit_step = 64 * kib;
};

// Fixed-size blocks aligned to 64 bytes. alloc and free can be called from any thread.
// Blocks are committed as needed, the link array (4 bytes per block) at setup.
class BlockPool {
public:
    BlockPool() = default;
    ~BlockPool() { destroy(); }
    BlockPool(const BlockPool&) = delete;
    BlockPool& operator=(const BlockPool&) = delete;

    [[nodiscard]] bool init(const BlockPoolDesc& desc);
    // Blocks given out become invalid.
    void destroy();

    // Null if all blocks are in use or the budget is not enough. The memory does not come zeroed.
    [[nodiscard]] void* alloc();
    void free(void* block);

    [[nodiscard]] usize block_size() const { return block_size_; }

private:
    static constexpr u32 none = 0xFFFFFFFF;

    [[nodiscard]] u32 pop();
    [[nodiscard]] u32 take_fresh();
    [[nodiscard]] bool grow();

    u8* blocks_ = nullptr;
    std::atomic<u32>* links_ = nullptr;
    usize block_size_ = 0;
    usize blocks_bytes_ = 0;
    usize links_bytes_ = 0;
    usize commit_step_ = 0;
    u32 capacity_ = 0;
    MemoryTag tag_ = MemoryTag::count;

    // The low 32 bits are the first free block, the high 32 bits a tag that grows with every change (against ABA).
    alignas(64) std::atomic<u64> head_{none};
    // Indices smaller than this have been given out at least once.
    alignas(64) std::atomic<u32> fresh_{0};
    std::atomic<u32> committed_blocks_{0};
    std::atomic<u32> grow_lock_{0};
    usize committed_bytes_ = 0; // guarded by grow_lock_
};

} // namespace wimble
