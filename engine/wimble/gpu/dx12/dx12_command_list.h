#pragma once

#include "wimble/gpu/device.h"
#include "wimble/gpu/dx12/dx12_common.h"

namespace wimble::gpu::dx12 {

class Dx12Device;

class Dx12CommandList final : public CommandList {
public:
    // Creates a closed list.
    [[nodiscard]] bool init(Dx12Device& device, ID3D12Device10* api);

    // The first timestamp of the frame is taken in begin, the last at the start of copy_to_window or in end.
    void begin(ID3D12CommandAllocator* allocator);
    void end();
    [[nodiscard]] ID3D12CommandList* get() const { return list_.get(); }
    [[nodiscard]] bool copied_to_window() const { return copied_to_window_; }

    void copy_buffer(BufferHandle dest, u64 dest_offset, BufferHandle source, u64 source_offset, u64 bytes) override;
    void copy_texture_to_buffer(BufferHandle dest, TextureHandle source) override;
    void copy_to_window(TextureHandle source) override;
    void transition(BufferHandle buffer, BufferUse before, BufferUse after) override;
    void transition(TextureHandle texture, TextureUse before, TextureUse after) override;
    void begin_render_pass(const RenderPassDesc& pass) override;
    void end_render_pass() override;
    void set_viewport(const Viewport& viewport) override;
    void set_scissor(const Scissor& scissor) override;
    void set_pipeline(PipelineHandle pipeline) override;
    void set_push_constants(const void* data, u32 bytes) override;
    void set_index_buffer(BufferHandle buffer, u64 offset) override;
    void draw(u32 vertex_count, u32 instance_count) override;
    void draw_indexed(u32 index_count, u32 instance_count) override;
    [[nodiscard]] u32 begin_zone(const char* name) override;
    void end_zone(u32 zone) override;

private:
    // Outside a render pass and before copy_to_window.
    [[nodiscard]] bool can_record() const { return !in_render_pass_ && !copied_to_window_; }
    void write_timestamp(u32 query);
    void barrier(const D3D12_TEXTURE_BARRIER& texture);

    Dx12Device* device_ = nullptr;
    ComPtr<ID3D12GraphicsCommandList7> list_;
    bool copied_to_window_ = false;
    bool in_render_pass_ = false;
};

} // namespace wimble::gpu::dx12
