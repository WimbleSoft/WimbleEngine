#pragma once

#include "wimble/gpu/device_base.h"
#include "wimble/gpu/dx12/dx12_command_list.h"
#include "wimble/gpu/dx12/dx12_common.h"
#include "wimble/gpu/dx12/dx12_swapchain.h"

namespace wimble::gpu::dx12 {

// The order in the root signature, exactly as in bindless.hlsli.
enum RootParameter : UINT { root_push, root_buffers, root_textures, root_samplers, root_parameter_count };

// In the resource heap the buffers come first, then the textures.
inline constexpr u32 resource_descriptor_count = max_buffers + max_textures;

[[nodiscard]] DXGI_FORMAT to_dxgi(Format format);
[[nodiscard]] D3D12_CLEAR_VALUE clear_value(const TextureInfo& texture);

class Dx12Device final : public DeviceBase {
public:
    // shutdown is called even if it is left half done.
    [[nodiscard]] bool init(const DeviceDesc& desc, Arena& storage);

    [[nodiscard]] BufferHandle create_buffer(const BufferDesc& desc) override;
    [[nodiscard]] TextureHandle create_texture(const TextureDesc& desc) override;
    [[nodiscard]] PipelineHandle create_pipeline(const PipelineDesc& desc) override;
    void begin_frame() override;
    [[nodiscard]] CommandList& begin_commands() override;
    void end_frame() override;
    void wait_idle() override;
    void resize_window(u32 width, u32 height) override;
    void shutdown() override;

    // --- For the command list ---

    [[nodiscard]] ID3D12Resource* resource(BufferHandle buffer) const { return buffers_[index_of(buffer)]; }
    [[nodiscard]] ID3D12Resource* resource(TextureHandle texture) const { return textures_[index_of(texture)]; }
    [[nodiscard]] ID3D12PipelineState* pipeline_state(PipelineHandle pipeline) const {
        return pipelines_[index_of(pipeline)];
    }
    // RTV or DSV depending on the texture's format.
    [[nodiscard]] D3D12_CPU_DESCRIPTOR_HANDLE target_view(TextureHandle texture) const;
    // Binds the heaps, the root signature and the tables to the list.
    void bind_root(ID3D12GraphicsCommandList* list) const;
    [[nodiscard]] ID3D12QueryHeap* query_heap() const { return query_heap_.get(); }
    [[nodiscard]] ID3D12Resource* query_results() const { return query_results_.get(); }
    [[nodiscard]] const Swapchain& swapchain() const { return swapchain_; }
    // On failure writes the reason for the device loss and stops.
    void require(HRESULT result, const char* operation) const;

private:
    struct DescriptorHeap {
        ComPtr<ID3D12DescriptorHeap> heap;
        UINT stride = 0;

        [[nodiscard]] D3D12_CPU_DESCRIPTOR_HANDLE cpu(u32 index) const {
            D3D12_CPU_DESCRIPTOR_HANDLE handle = heap->GetCPUDescriptorHandleForHeapStart();
            handle.ptr += SIZE_T{index} * stride;
            return handle;
        }
        [[nodiscard]] D3D12_GPU_DESCRIPTOR_HANDLE gpu(u32 index) const {
            D3D12_GPU_DESCRIPTOR_HANDLE handle = heap->GetGPUDescriptorHandleForHeapStart();
            handle.ptr += UINT64{index} * stride;
            return handle;
        }
    };

    static void __stdcall on_message(D3D12_MESSAGE_CATEGORY category, D3D12_MESSAGE_SEVERITY severity,
                                     D3D12_MESSAGE_ID id, LPCSTR description, void* context);

    void enable_debug_layer();
    [[nodiscard]] bool select_adapter(u32 wanted);
    void read_adapter_info();
    [[nodiscard]] bool create_device();
    void connect_debug_messages();
    // Only when there is no interface with a callback.
    void read_stored_messages();
    [[nodiscard]] bool create_queue();
    [[nodiscard]] bool create_descriptor_heap(DescriptorHeap& heap, D3D12_DESCRIPTOR_HEAP_TYPE type, u32 count,
                                              bool shader_visible);
    [[nodiscard]] bool create_root_signature();
    void create_samplers();
    [[nodiscard]] bool create_queries();
    [[nodiscard]] bool create_upload_buffers(usize bytes);
    // On failure stays empty and logs.
    void create_buffer_resource(ComPtr<ID3D12Resource>& buffer, D3D12_HEAP_TYPE heap, u64 bytes, const char* name);
    // Takes ownership. mapped is null in gpu memory.
    [[nodiscard]] BufferHandle register_buffer(ComPtr<ID3D12Resource>& buffer, const BufferInfo& added);

    void wait_for_frame(u64 finished);
    void finish_frame(u64 finished);
    void release_resource(const RetiredResource& retired);

    ComPtr<IDXGIFactory6> factory_;
    ComPtr<IDXGIAdapter1> adapter_;
    ComPtr<ID3D12Device10> device_;
    ComPtr<ID3D12InfoQueue1> callback_queue_;
    ComPtr<ID3D12InfoQueue> stored_queue_;
    DWORD callback_cookie_ = 0;

    ComPtr<ID3D12CommandQueue> queue_;
    ComPtr<ID3D12Fence> fence_; // its value is the last frame finished on the GPU
    HANDLE fence_event_ = nullptr;
    ComPtr<ID3D12CommandAllocator> allocators_[frames_in_flight];
    Dx12CommandList list_;
    bool list_used_ = false; // in the open frame

    DescriptorHeap resource_heap_;
    DescriptorHeap sampler_heap_;
    DescriptorHeap color_heap_;
    DescriptorHeap depth_heap_;
    ComPtr<ID3D12RootSignature> root_signature_;

    ComPtr<ID3D12QueryHeap> query_heap_;
    ComPtr<ID3D12Resource> query_results_;
    const u64* query_ticks_ = nullptr;
    f64 ns_per_tick_ = 0.0;

    Swapchain swapchain_;

    // By the index of the handle, an empty place is null.
    ID3D12Resource** buffers_ = nullptr;
    ID3D12Resource** textures_ = nullptr;
    ID3D12PipelineState** pipelines_ = nullptr;
};

} // namespace wimble::gpu::dx12
