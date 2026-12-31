#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/platform.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/memory/budget.h"

#include <new>
#include <type_traits>

namespace wimble {

// An array that grows in an address range reserved up front: items do not move, the commit is kept when it shrinks.
// Equal arena pieces taken one after another are contiguous, so an arena alone is enough.
// WIMBLE_CHECK if the memory or the reserved range runs out.
template <class T>
class VirtualArray {
    static_assert(std::is_trivially_copyable_v<T>);

public:
    void init(MemoryTag tag, usize max_size, usize commit_step = platform::page_size) {
        const usize bytes = max_size * sizeof(T);
        check_memory(arena_.init({.tag = tag, .reserve_bytes = bytes, .commit_step = commit_step}), tag, bytes);
        tag_ = tag;
        data_ = static_cast<T*>(arena_.alloc(0, alignof(T)));
        size_ = 0;
    }

    void destroy() {
        arena_.destroy();
        data_ = nullptr;
        size_ = 0;
    }

    void push(const T& value) {
        void* const slot = arena_.alloc(sizeof(T), alignof(T));
        if (slot == nullptr) [[unlikely]] {
            check_memory(false, tag_, sizeof(T));
        }
        new (slot) T(value);
        ++size_;
    }

    void pop() {
        WIMBLE_ASSERT(size_ != 0);
        --size_;
        arena_.rewind({size_ * sizeof(T)});
    }

    [[nodiscard]] usize size() const { return size_; }

    [[nodiscard]] T& operator[](usize index) {
        WIMBLE_ASSERT(index < size_);
        return data_[index];
    }
    [[nodiscard]] const T& operator[](usize index) const {
        WIMBLE_ASSERT(index < size_);
        return data_[index];
    }

    [[nodiscard]] const T* begin() const { return data_; }
    [[nodiscard]] const T* end() const { return data_ + size_; }

private:
    Arena arena_;
    T* data_ = nullptr;
    usize size_ = 0;
    MemoryTag tag_ = MemoryTag::count;
};

} // namespace wimble
