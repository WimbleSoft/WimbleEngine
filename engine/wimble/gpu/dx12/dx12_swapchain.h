#pragma once

#include "wimble/core/types.h"
#include "wimble/gpu/dx12/dx12_common.h"

namespace wimble::gpu::dx12 {

class Swapchain {
public:
    // Başarısızlıkta log yazar.
    [[nodiscard]] bool init(IDXGIFactory6* factory, ID3D12CommandQueue* queue, HWND window, u32 width, u32 height,
                            bool vsync);
    // Hiçbir arka görüntü GPU'da kullanılmıyorken çağrılır.
    void destroy();
    [[nodiscard]] HRESULT resize(u32 width, u32 height);
    [[nodiscard]] HRESULT present();

    [[nodiscard]] bool exists() const { return static_cast<bool>(swapchain_); }
    [[nodiscard]] ID3D12Resource* back_buffer() const {
        return back_buffers_[swapchain_->GetCurrentBackBufferIndex()].get();
    }
    [[nodiscard]] bool has_size(u32 width, u32 height) const { return width == width_ && height == height_; }

private:
    // İki kare uçuştayken üçüncüsü ekranda durabilsin.
    static constexpr u32 buffer_count = 3;

    [[nodiscard]] HRESULT get_back_buffers();

    ComPtr<IDXGISwapChain3> swapchain_;
    ComPtr<ID3D12Resource> back_buffers_[buffer_count];
    u32 width_ = 0;
    u32 height_ = 0;
    bool vsync_ = true;
    bool tearing_ = false;
};

} // namespace wimble::gpu::dx12
