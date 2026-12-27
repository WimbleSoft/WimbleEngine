#include "wimble/memory/arena.h"

#include "wimble/core/platform.h"

namespace wimble {

bool Arena::init(const ArenaDesc& desc) {
    WIMBLE_ASSERT(base_ == nullptr);
    WIMBLE_ASSERT(desc.reserve_bytes != 0 && desc.initial_commit <= desc.reserve_bytes);
    WIMBLE_ASSERT(std::has_single_bit(desc.commit_step) && desc.commit_step >= platform::page_size);

    const usize reserve_bytes = align_up(desc.reserve_bytes, platform::reserve_granularity);
    base_ = static_cast<u8*>(platform::vm_reserve(reserve_bytes));
    if (base_ == nullptr) {
        return false;
    }
    reserved_ = reserve_bytes;
    commit_step_ = desc.commit_step;
    tag_ = desc.tag;
    if (desc.initial_commit != 0 && !commit_up_to(align_up(desc.initial_commit, platform::page_size))) {
        destroy();
        return false;
    }
    return true;
}

void Arena::destroy() {
    if (base_ == nullptr) {
        return;
    }
    memory_release(tag_, base_, reserved_, committed_);
    base_ = nullptr;
    offset_ = 0;
    committed_ = 0;
    reserved_ = 0;
}

void* Arena::commit_and_alloc(usize start, usize bytes) {
    if (bytes > reserved_ - start) {
        return nullptr;
    }
    const usize stepped = align_up(start + bytes, commit_step_);
    if (!commit_up_to(stepped < reserved_ ? stepped : reserved_)) {
        return nullptr;
    }
    return take(start, bytes);
}

bool Arena::commit_up_to(usize target) {
    u8* const address = base_ + committed_;
    const usize bytes = target - committed_;
    if (!memory_commit(tag_, address, bytes)) {
        return false;
    }
    WIMBLE_ASAN_POISON(address, bytes);
    committed_ = target;
    return true;
}

} // namespace wimble
