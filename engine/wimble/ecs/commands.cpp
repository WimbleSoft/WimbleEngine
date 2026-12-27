#include "wimble/ecs/commands.h"

#include "wimble/core/assert.h"
#include "wimble/memory/budget.h"

namespace wimble {

namespace {

constexpr usize block_payload_bytes = kib - sizeof(detail::CommandBlock);

} // namespace

void* Commands::push(detail::CommandKind kind, Entity entity, const detail::CreateCommand* pending, u32 component,
                     usize value_bytes) {
    const usize bytes = sizeof(detail::ComponentCommand) + value_bytes;
    u8* const memory = record(bytes);
    void* const value = value_bytes != 0 ? memory + sizeof(detail::ComponentCommand) : nullptr;
    new (memory) detail::ComponentCommand{{kind, static_cast<u32>(bytes)}, entity, pending, value, component};
    return value;
}

u8* Commands::record(usize bytes) {
    WIMBLE_ASSERT(open_, "commands recorded inside a parallel_for that was opened by their part");
    WIMBLE_ASSERT(jobs_->worker_index() == worker_, "commands recorded from another worker");
    WIMBLE_ASSERT(bytes % 8 == 0);
    if (block_ == nullptr || bytes > block_left_) {
        add_block(bytes);
    }
    u8* const result = reinterpret_cast<u8*>(block_ + 1) + block_->used;
    block_->used += bytes;
    block_left_ -= bytes;
    return result;
}

void Commands::add_block(usize bytes) {
    if (stream_ == nullptr) {
        stream_ = new (allocate(sizeof(detail::CommandStream)))
            detail::CommandStream{key_, memory_->streams, nullptr};
        memory_->streams = stream_;
        if (owner_ == nullptr) {
            owner_ = stream_;
        }
    }
    const usize payload = bytes > block_payload_bytes ? bytes : block_payload_bytes;
    detail::CommandBlock* const block =
        new (allocate(sizeof(detail::CommandBlock) + payload)) detail::CommandBlock{nullptr, 0};
    if (block_ != nullptr) {
        block_->next = block;
    } else {
        stream_->first = block;
    }
    block_ = block;
    block_left_ = payload;
}

void* Commands::allocate(usize bytes) {
    void* const memory = memory_->arena.alloc(bytes);
    if (memory == nullptr) [[unlikely]] {
        check_memory(false, MemoryTag::commands, bytes);
    }
    return memory;
}

void Commands::begin_stream(const detail::StreamKey& key) {
    key_ = key;
    stream_ = nullptr;
    block_ = nullptr;
    block_left_ = 0;
}

} // namespace wimble
