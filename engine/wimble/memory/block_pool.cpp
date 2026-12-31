#include "wimble/memory/block_pool.h"

#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/core/race_point.h"
#include "wimble/memory/retire.h"

#include <bit>
#include <new>

namespace wimble {

namespace {

static_assert(std::atomic<u32>::is_always_lock_free);
static_assert(std::atomic<u64>::is_always_lock_free);

constexpr u32 index_of(u64 head) {
    return static_cast<u32>(head & 0xFFFFFFFF);
}

constexpr u64 next_head(u64 head, u32 index) {
    const u32 tag = static_cast<u32>(head >> 32) + 1;
    return (u64{tag} << 32) | index;
}

} // namespace

bool BlockPool::init(const BlockPoolDesc& desc) {
    WIMBLE_ASSERT(blocks_ == nullptr);
    WIMBLE_ASSERT(desc.block_size != 0 && desc.capacity != 0 && desc.capacity < none);
    WIMBLE_ASSERT(std::has_single_bit(desc.commit_step) && desc.commit_step >= platform::page_size);

    const usize links_bytes = align_up(desc.capacity * sizeof(std::atomic<u32>), platform::page_size);
    void* const links = platform::vm_reserve(links_bytes);
    if (links == nullptr) {
        return false;
    }
    if (!memory_commit(desc.tag, links, links_bytes)) {
        platform::vm_release(links, links_bytes);
        return false;
    }

    const usize stride = align_up(desc.block_size, 64);
    const usize blocks_bytes = align_up(desc.capacity * stride, platform::page_size);
    void* const blocks = platform::vm_reserve(blocks_bytes);
    if (blocks == nullptr) {
        memory_release(desc.tag, links, links_bytes, links_bytes);
        return false;
    }

    links_ = static_cast<std::atomic<u32>*>(links);
    for (u32 i = 0; i < desc.capacity; ++i) {
        new (&links_[i]) std::atomic<u32>(none);
    }
    blocks_ = static_cast<u8*>(blocks);
    block_size_ = stride;
    blocks_bytes_ = blocks_bytes;
    links_bytes_ = links_bytes;
    commit_step_ = desc.commit_step;
    capacity_ = desc.capacity;
    tag_ = desc.tag;
    return true;
}

void BlockPool::destroy() {
    if (blocks_ == nullptr) {
        return;
    }
    memory_release(tag_, blocks_, blocks_bytes_, committed_bytes_);
    memory_release(tag_, links_, links_bytes_, links_bytes_);
    blocks_ = nullptr;
    links_ = nullptr;
    capacity_ = 0;
    committed_bytes_ = 0;
    head_.store(none, std::memory_order_relaxed);
    fresh_.store(0, std::memory_order_relaxed);
    committed_blocks_.store(0, std::memory_order_relaxed);
}

void* BlockPool::alloc() {
    u32 index = pop();
    if (index == none) {
        index = take_fresh();
    }
    if (index == none) {
        // The last new blocks may have been taken and given back after the first look. Without looking again it would
        // return null before the pool is full.
        index = pop();
    }
    if (index == none) {
        return nullptr;
    }
    u8* const block = blocks_ + index * block_size_;
    WIMBLE_ASAN_UNPOISON(block, block_size_);
    return block;
}

void BlockPool::free(void* block) {
    const usize offset = static_cast<usize>(static_cast<u8*>(block) - blocks_);
    const usize position = offset / block_size_;
    WIMBLE_ASSERT(offset % block_size_ == 0 && position < fresh_.load(std::memory_order_relaxed),
                  "block does not belong to this pool");
    const u32 index = static_cast<u32>(position);

    // Another thread can take it the moment it enters the list, so it is marked first.
    retire_memory(block, block_size_);
    u64 head = head_.load(std::memory_order_relaxed);
    do {
        links_[index].store(index_of(head), std::memory_order_relaxed);
        WIMBLE_RACE_POINT();
    } while (!head_.compare_exchange_weak(head, next_head(head, index), std::memory_order_release,
                                          std::memory_order_relaxed));
}

u32 BlockPool::pop() {
    u64 head = head_.load(std::memory_order_acquire);
    for (;;) {
        const u32 index = index_of(head);
        if (index == none) {
            return none;
        }
        // If the block went to someone else meanwhile, the link read is old and the tag makes the CAS fail.
        WIMBLE_RACE_POINT();
        const u32 next = links_[index].load(std::memory_order_relaxed);
        WIMBLE_RACE_POINT();
        if (head_.compare_exchange_weak(head, next_head(head, next), std::memory_order_acquire,
                                        std::memory_order_acquire)) {
            return index;
        }
    }
}

u32 BlockPool::take_fresh() {
    u32 index = fresh_.load(std::memory_order_relaxed);
    for (;;) {
        if (index == capacity_) {
            return none;
        }
        WIMBLE_RACE_POINT();
        if (index < committed_blocks_.load(std::memory_order_acquire)) {
            WIMBLE_RACE_POINT();
            if (fresh_.compare_exchange_weak(index, index + 1, std::memory_order_relaxed)) {
                return index;
            }
        } else {
            if (!grow()) {
                return none;
            }
            index = fresh_.load(std::memory_order_relaxed);
        }
    }
}

bool BlockPool::grow() {
    while (grow_lock_.exchange(1, std::memory_order_acquire) != 0) {
        platform::wait_on_address(grow_lock_, 1);
    }

    WIMBLE_RACE_POINT();
    bool ok = true;
    const u32 available = committed_blocks_.load(std::memory_order_relaxed);
    // Another thread may have grown it while waiting for the lock.
    if (available < capacity_ && fresh_.load(std::memory_order_relaxed) >= available) {
        const usize stepped = align_up((usize{available} + 1) * block_size_, commit_step_);
        const usize target = stepped < blocks_bytes_ ? stepped : blocks_bytes_;
        u8* const address = blocks_ + committed_bytes_;
        const usize bytes = target - committed_bytes_;
        ok = memory_commit(tag_, address, bytes);
        if (ok) {
            WIMBLE_ASAN_POISON(address, bytes);
            committed_bytes_ = target;
            const usize whole = target / block_size_;
            committed_blocks_.store(whole < capacity_ ? static_cast<u32>(whole) : capacity_,
                                    std::memory_order_release);
        }
    }

    WIMBLE_RACE_POINT();
    grow_lock_.store(0, std::memory_order_release);
    WIMBLE_RACE_POINT();
    platform::wake_one(grow_lock_);
    return ok;
}

} // namespace wimble
