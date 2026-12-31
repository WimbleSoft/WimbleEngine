#pragma once

// The internal header of this folder, not included from outside.

#include "wimble/core/log.h"

#if !defined(WIN32_LEAN_AND_MEAN)
#define WIN32_LEAN_AND_MEAN
#endif
#if !defined(NOMINMAX)
#define NOMINMAX
#endif
#include <windows.h>

#include <d3d12.h>
#include <d3d12sdklayers.h>
#include <dxgi1_6.h>

namespace wimble::gpu::dx12 {

// A COM pointer with a single owner.
template <class T>
class ComPtr {
public:
    ComPtr() = default;
    ~ComPtr() { reset(); }
    ComPtr(const ComPtr&) = delete;
    ComPtr& operator=(const ComPtr&) = delete;

    [[nodiscard]] T* get() const { return pointer_; }
    T* operator->() const { return pointer_; }
    [[nodiscard]] explicit operator bool() const { return pointer_ != nullptr; }

    // For a call that fills it. Releases the old one.
    [[nodiscard]] T** put() {
        reset();
        return &pointer_;
    }
    // Gives ownership to the caller.
    [[nodiscard]] T* release() {
        T* const pointer = pointer_;
        pointer_ = nullptr;
        return pointer;
    }
    void reset() {
        if (pointer_ != nullptr) {
            pointer_->Release();
            pointer_ = nullptr;
        }
    }

private:
    T* pointer_ = nullptr;
};

[[nodiscard]] inline bool succeeded(HRESULT result, const char* operation) {
    if (FAILED(result)) {
        log_error("dx12: %s failed, 0x%08lX", operation, static_cast<unsigned long>(result));
        return false;
    }
    return true;
}

} // namespace wimble::gpu::dx12
