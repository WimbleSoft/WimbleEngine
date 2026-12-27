#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/gpu/types.h"

#include <atomic>
#include <bit>

namespace wimble::gpu {

struct UploadBuffer {
    BufferHandle buffer;
    // Sürekli eşlenmiş. DX12'de 64 KB hizalı, Vulkan yalnızca 64 baytı garanti eder.
    u8* data = nullptr;
};

class UploadRegion {
public:
    void init(const UploadBuffer (&buffers)[frames_in_flight], usize capacity) {
        for (u32 i = 0; i < frames_in_flight; ++i) {
            buffers_[i] = buffers[i];
        }
        capacity_ = capacity;
    }

    // Yuvanın önceki karesi GPU'da bitmiş olmalı.
    void begin_frame(u32 slot) {
        current_ = slot;
        used_.store(0, std::memory_order_relaxed);
    }

    // Her thread'den. Yazılanların GPU'ya görünmesini karenin gönderilmesi sağlar, bu yüzden relaxed yeter.
    [[nodiscard]] UploadAllocation allocate(usize bytes, usize alignment) {
        WIMBLE_ASSERT(std::has_single_bit(alignment) && alignment <= 64 * kib);
        usize used = used_.load(std::memory_order_relaxed);
        usize start = 0;
        do {
            start = align_up(used, alignment);
            WIMBLE_CHECK(start <= capacity_ && bytes <= capacity_ - start,
                         "gpu upload region is full: requested=%zu used=%zu capacity=%zu", bytes, used, capacity_);
        } while (!used_.compare_exchange_weak(used, start + bytes, std::memory_order_relaxed));
        const UploadBuffer& target = buffers_[current_];
        return {target.data + start, target.buffer, start};
    }

private:
    UploadBuffer buffers_[frames_in_flight];
    usize capacity_ = 0;
    u32 current_ = 0;
    // Diğer alanlar yalnızca okunur, yazılan sayaç onların önbellek satırını düşürmesin.
    alignas(64) std::atomic<usize> used_{0};
};

} // namespace wimble::gpu
