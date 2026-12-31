#include "wimble/gpu/dx12/dx12_swapchain.h"

namespace wimble::gpu::dx12 {

bool Swapchain::init(IDXGIFactory6* factory, ID3D12CommandQueue* queue, HWND window, u32 width, u32 height,
                     bool vsync) {
    vsync_ = vsync;
    BOOL tearing_supported = FALSE;
    const HRESULT tearing_result = factory->CheckFeatureSupport(DXGI_FEATURE_PRESENT_ALLOW_TEARING, &tearing_supported,
                                                                sizeof(tearing_supported));
    tearing_ = !vsync && SUCCEEDED(tearing_result) && tearing_supported != FALSE;

    DXGI_SWAP_CHAIN_DESC1 desc{};
    desc.Width = width;
    desc.Height = height;
    // The flip model does not accept an sRGB format. The scene is already encoded in the sRGB intermediate target, the
    // bytes are copied as they are.
    desc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    desc.SampleDesc.Count = 1;
    desc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    desc.BufferCount = buffer_count;
    desc.Scaling = DXGI_SCALING_STRETCH;
    desc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    desc.AlphaMode = DXGI_ALPHA_MODE_IGNORE;
    desc.Flags = tearing_ ? static_cast<UINT>(DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING) : 0u;
    ComPtr<IDXGISwapChain1> created;
    if (!succeeded(factory->CreateSwapChainForHwnd(queue, window, &desc, nullptr, nullptr, created.put()),
                   "CreateSwapChainForHwnd") ||
        !succeeded(created->QueryInterface(IID_PPV_ARGS(swapchain_.put())), "IDXGISwapChain3")) {
        return false;
    }
    // So DXGI does not catch Alt+Enter. Without it, only a shortcut stays open.
    if (FAILED(factory->MakeWindowAssociation(window, DXGI_MWA_NO_ALT_ENTER))) {
        log_error("dx12: MakeWindowAssociation failed");
    }
    width_ = width;
    height_ = height;
    return succeeded(get_back_buffers(), "IDXGISwapChain::GetBuffer");
}

void Swapchain::destroy() {
    for (ComPtr<ID3D12Resource>& buffer : back_buffers_) {
        buffer.reset();
    }
    swapchain_.reset();
}

HRESULT Swapchain::get_back_buffers() {
    for (u32 i = 0; i < buffer_count; ++i) {
        const HRESULT result = swapchain_->GetBuffer(i, IID_PPV_ARGS(back_buffers_[i].put()));
        if (FAILED(result)) {
            return result;
        }
    }
    return S_OK;
}

HRESULT Swapchain::resize(u32 width, u32 height) {
    for (ComPtr<ID3D12Resource>& buffer : back_buffers_) {
        buffer.reset();
    }
    // The flags must be the same as at creation.
    const HRESULT result =
        swapchain_->ResizeBuffers(buffer_count, width, height, DXGI_FORMAT_R8G8B8A8_UNORM,
                                  tearing_ ? static_cast<UINT>(DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING) : 0u);
    if (FAILED(result)) {
        return result;
    }
    width_ = width;
    height_ = height;
    return get_back_buffers();
}

HRESULT Swapchain::present() {
    return swapchain_->Present(vsync_ ? 1u : 0u, tearing_ ? DXGI_PRESENT_ALLOW_TEARING : 0u);
}

} // namespace wimble::gpu::dx12
