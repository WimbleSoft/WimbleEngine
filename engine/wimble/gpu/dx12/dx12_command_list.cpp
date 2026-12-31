#include "wimble/gpu/dx12/dx12_command_list.h"

#include "wimble/core/assert.h"
#include "wimble/gpu/dx12/dx12_device.h"

namespace wimble::gpu::dx12 {

namespace {

struct BufferScope {
    D3D12_BARRIER_SYNC sync;
    D3D12_BARRIER_ACCESS access;
};

struct TextureScope {
    D3D12_BARRIER_SYNC sync;
    D3D12_BARRIER_ACCESS access;
    D3D12_BARRIER_LAYOUT layout;
};

BufferScope scope_of(BufferUse use) {
    switch (use) {
    case BufferUse::copy_source:
        return {D3D12_BARRIER_SYNC_COPY, D3D12_BARRIER_ACCESS_COPY_SOURCE};
    case BufferUse::copy_dest:
        return {D3D12_BARRIER_SYNC_COPY, D3D12_BARRIER_ACCESS_COPY_DEST};
    case BufferUse::shader_read:
        return {D3D12_BARRIER_SYNC_VERTEX_SHADING | D3D12_BARRIER_SYNC_PIXEL_SHADING,
                D3D12_BARRIER_ACCESS_SHADER_RESOURCE};
    case BufferUse::index_read:
        return {D3D12_BARRIER_SYNC_INDEX_INPUT, D3D12_BARRIER_ACCESS_INDEX_BUFFER};
    case BufferUse::host_read:
        break;
    }
    return {D3D12_BARRIER_SYNC_NONE, D3D12_BARRIER_ACCESS_NO_ACCESS};
}

TextureScope scope_of(TextureUse use) {
    switch (use) {
    case TextureUse::color_target:
        return {D3D12_BARRIER_SYNC_RENDER_TARGET, D3D12_BARRIER_ACCESS_RENDER_TARGET,
                D3D12_BARRIER_LAYOUT_RENDER_TARGET};
    case TextureUse::depth_target:
        return {D3D12_BARRIER_SYNC_DEPTH_STENCIL, D3D12_BARRIER_ACCESS_DEPTH_STENCIL_WRITE,
                D3D12_BARRIER_LAYOUT_DEPTH_STENCIL_WRITE};
    case TextureUse::shader_read:
        return {D3D12_BARRIER_SYNC_VERTEX_SHADING | D3D12_BARRIER_SYNC_PIXEL_SHADING,
                D3D12_BARRIER_ACCESS_SHADER_RESOURCE, D3D12_BARRIER_LAYOUT_SHADER_RESOURCE};
    case TextureUse::copy_source:
        return {D3D12_BARRIER_SYNC_COPY, D3D12_BARRIER_ACCESS_COPY_SOURCE, D3D12_BARRIER_LAYOUT_COPY_SOURCE};
    case TextureUse::undefined:
        break;
    }
    return {D3D12_BARRIER_SYNC_NONE, D3D12_BARRIER_ACCESS_NO_ACCESS, D3D12_BARRIER_LAYOUT_UNDEFINED};
}

D3D12_TEXTURE_BARRIER texture_barrier(ID3D12Resource* resource, const TextureScope& before,
                                      const TextureScope& after) {
    D3D12_TEXTURE_BARRIER barrier{};
    barrier.SyncBefore = before.sync;
    barrier.SyncAfter = after.sync;
    barrier.AccessBefore = before.access;
    barrier.AccessAfter = after.access;
    barrier.LayoutBefore = before.layout;
    barrier.LayoutAfter = after.layout;
    barrier.pResource = resource;
    barrier.Subresources.IndexOrFirstMipLevel = 0xFFFFFFFFu; // all
    return barrier;
}

D3D12_RENDER_PASS_BEGINNING_ACCESS beginning_access(LoadOp load, const TextureInfo& texture) {
    D3D12_RENDER_PASS_BEGINNING_ACCESS access{};
    switch (load) {
    case LoadOp::load:
        access.Type = D3D12_RENDER_PASS_BEGINNING_ACCESS_TYPE_PRESERVE;
        break;
    case LoadOp::clear:
        access.Type = D3D12_RENDER_PASS_BEGINNING_ACCESS_TYPE_CLEAR;
        access.Clear.ClearValue = clear_value(texture);
        break;
    case LoadOp::discard:
        access.Type = D3D12_RENDER_PASS_BEGINNING_ACCESS_TYPE_DISCARD;
        break;
    }
    return access;
}

D3D12_RENDER_PASS_ENDING_ACCESS ending_access(StoreOp store) {
    D3D12_RENDER_PASS_ENDING_ACCESS access{};
    access.Type = store == StoreOp::store ? D3D12_RENDER_PASS_ENDING_ACCESS_TYPE_PRESERVE
                                          : D3D12_RENDER_PASS_ENDING_ACCESS_TYPE_DISCARD;
    return access;
}

} // namespace

bool Dx12CommandList::init(Dx12Device& device, ID3D12Device10* api) {
    device_ = &device;
    return succeeded(api->CreateCommandList1(0, D3D12_COMMAND_LIST_TYPE_DIRECT, D3D12_COMMAND_LIST_FLAG_NONE,
                                             IID_PPV_ARGS(list_.put())),
                     "CreateCommandList1");
}

void Dx12CommandList::begin(ID3D12CommandAllocator* allocator) {
    device_->require(list_->Reset(allocator, nullptr), "ID3D12GraphicsCommandList::Reset");
    copied_to_window_ = false;
    write_timestamp(0);
    device_->bind_root(list_.get());
    list_->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
}

void Dx12CommandList::end() {
    WIMBLE_ASSERT(!in_render_pass_, "a render pass was not ended");
    if (!copied_to_window_) {
        write_timestamp(1);
    }
    const u32 first = device_->slot() * max_queries;
    list_->ResolveQueryData(device_->query_heap(), D3D12_QUERY_TYPE_TIMESTAMP, first, device_->query_count(),
                            device_->query_results(), u64{first} * sizeof(u64));
    device_->require(list_->Close(), "ID3D12GraphicsCommandList::Close");
}

void Dx12CommandList::write_timestamp(u32 query) {
    list_->EndQuery(device_->query_heap(), D3D12_QUERY_TYPE_TIMESTAMP, device_->slot() * max_queries + query);
}

void Dx12CommandList::copy_buffer(BufferHandle dest, u64 dest_offset, BufferHandle source, u64 source_offset,
                                  u64 bytes) {
    WIMBLE_ASSERT(can_record());
    WIMBLE_ASSERT(dest_offset + bytes <= device_->buffer_info(dest).bytes);
    WIMBLE_ASSERT(source_offset + bytes <= device_->buffer_info(source).bytes);
    list_->CopyBufferRegion(device_->resource(dest), dest_offset, device_->resource(source), source_offset, bytes);
}

void Dx12CommandList::copy_texture_to_buffer(BufferHandle dest, TextureHandle source) {
    WIMBLE_ASSERT(can_record());
    const TextureInfo& texture = device_->texture_info(source);
    const ReadbackLayout layout = readback_layout(texture.width, texture.height);
    WIMBLE_ASSERT(layout.bytes <= device_->buffer_info(dest).bytes, "readback buffer is too small");

    D3D12_TEXTURE_COPY_LOCATION to{};
    to.pResource = device_->resource(dest);
    to.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
    to.PlacedFootprint.Footprint = {to_dxgi(texture.format), texture.width, texture.height, 1, layout.row_bytes};
    D3D12_TEXTURE_COPY_LOCATION from{};
    from.pResource = device_->resource(source);
    from.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
    list_->CopyTextureRegion(&to, 0, 0, 0, &from, nullptr);
}

void Dx12CommandList::copy_to_window(TextureHandle source) {
    const Swapchain& swapchain = device_->swapchain();
    WIMBLE_ASSERT(swapchain.exists(), "the device has no window");
    WIMBLE_ASSERT(can_record());
    const TextureInfo& texture = device_->texture_info(source);
    WIMBLE_CHECK(swapchain.has_size(texture.width, texture.height), "the image is %ux%u, not the size of the window",
                 texture.width, texture.height);

    constexpr TextureScope present{D3D12_BARRIER_SYNC_NONE, D3D12_BARRIER_ACCESS_NO_ACCESS,
                                   D3D12_BARRIER_LAYOUT_PRESENT};
    constexpr TextureScope copy_dest{D3D12_BARRIER_SYNC_COPY, D3D12_BARRIER_ACCESS_COPY_DEST,
                                     D3D12_BARRIER_LAYOUT_COPY_DEST};
    // In Vulkan the copy to the window is submitted separately and not measured, so here too the frame's time ends
    // before it.
    write_timestamp(1);
    ID3D12Resource* const back_buffer = swapchain.back_buffer();
    barrier(texture_barrier(back_buffer, present, copy_dest));
    list_->CopyResource(back_buffer, device_->resource(source));
    barrier(texture_barrier(back_buffer, copy_dest, present));
    copied_to_window_ = true;
}

void Dx12CommandList::barrier(const D3D12_TEXTURE_BARRIER& texture) {
    D3D12_BARRIER_GROUP group{};
    group.Type = D3D12_BARRIER_TYPE_TEXTURE;
    group.NumBarriers = 1;
    group.pTextureBarriers = &texture;
    list_->Barrier(1, &group);
}

void Dx12CommandList::transition(BufferHandle buffer, BufferUse before, BufferUse after) {
    WIMBLE_ASSERT(can_record());
    // The CPU's read is ordered by the frame's fence, DX12 does not want a transition as well.
    if (before == BufferUse::host_read || after == BufferUse::host_read) {
        return;
    }
    const BufferScope from = scope_of(before);
    const BufferScope to = scope_of(after);
    D3D12_BUFFER_BARRIER buffer_barrier{};
    buffer_barrier.SyncBefore = from.sync;
    buffer_barrier.SyncAfter = to.sync;
    buffer_barrier.AccessBefore = from.access;
    buffer_barrier.AccessAfter = to.access;
    buffer_barrier.pResource = device_->resource(buffer);
    buffer_barrier.Offset = 0;
    buffer_barrier.Size = UINT64_MAX; // DX12 accepts only the whole buffer
    D3D12_BARRIER_GROUP group{};
    group.Type = D3D12_BARRIER_TYPE_BUFFER;
    group.NumBarriers = 1;
    group.pBufferBarriers = &buffer_barrier;
    list_->Barrier(1, &group);
}

void Dx12CommandList::transition(TextureHandle texture, TextureUse before, TextureUse after) {
    WIMBLE_ASSERT(can_record());
    WIMBLE_ASSERT(after != TextureUse::undefined);
    barrier(texture_barrier(device_->resource(texture), scope_of(before), scope_of(after)));
}

void Dx12CommandList::begin_render_pass(const RenderPassDesc& pass) {
    WIMBLE_ASSERT(can_record(), "render passes cannot be nested or follow copy_to_window");
    const TextureInfo& color = device_->texture_info(pass.color.texture);
    WIMBLE_ASSERT(color.format != Format::d32);
    D3D12_RENDER_PASS_RENDER_TARGET_DESC color_desc{};
    color_desc.cpuDescriptor = device_->target_view(pass.color.texture);
    color_desc.BeginningAccess = beginning_access(pass.color.load, color);
    color_desc.EndingAccess = ending_access(pass.color.store);

    D3D12_RENDER_PASS_DEPTH_STENCIL_DESC depth_desc{};
    const bool has_depth = pass.depth.texture.valid();
    if (has_depth) {
        const TextureInfo& depth = device_->texture_info(pass.depth.texture);
        WIMBLE_ASSERT(depth.format == Format::d32);
        WIMBLE_ASSERT(depth.width == color.width && depth.height == color.height, "render targets differ in size");
        depth_desc.cpuDescriptor = device_->target_view(pass.depth.texture);
        depth_desc.DepthBeginningAccess = beginning_access(pass.depth.load, depth);
        depth_desc.DepthEndingAccess = ending_access(pass.depth.store);
        depth_desc.StencilBeginningAccess.Type = D3D12_RENDER_PASS_BEGINNING_ACCESS_TYPE_NO_ACCESS;
        depth_desc.StencilEndingAccess.Type = D3D12_RENDER_PASS_ENDING_ACCESS_TYPE_NO_ACCESS;
    }
    list_->BeginRenderPass(1, &color_desc, has_depth ? &depth_desc : nullptr, D3D12_RENDER_PASS_FLAG_NONE);
    in_render_pass_ = true;
    set_viewport({0.0f, 0.0f, static_cast<f32>(color.width), static_cast<f32>(color.height)});
    set_scissor({0, 0, color.width, color.height});
}

void Dx12CommandList::end_render_pass() {
    WIMBLE_ASSERT(in_render_pass_, "no render pass is open");
    list_->EndRenderPass();
    in_render_pass_ = false;
}

void Dx12CommandList::set_viewport(const Viewport& viewport) {
    const D3D12_VIEWPORT value{viewport.x, viewport.y, viewport.width, viewport.height, 0.0f, 1.0f};
    list_->RSSetViewports(1, &value);
}

void Dx12CommandList::set_scissor(const Scissor& scissor) {
    const D3D12_RECT value{static_cast<LONG>(scissor.x), static_cast<LONG>(scissor.y),
                           static_cast<LONG>(scissor.x + scissor.width),
                           static_cast<LONG>(scissor.y + scissor.height)};
    list_->RSSetScissorRects(1, &value);
}

void Dx12CommandList::set_pipeline(PipelineHandle pipeline) {
    list_->SetPipelineState(device_->pipeline_state(pipeline));
}

void Dx12CommandList::set_push_constants(const void* data, u32 bytes) {
    WIMBLE_ASSERT(bytes != 0 && bytes % 4 == 0 && bytes <= max_push_bytes);
    list_->SetGraphicsRoot32BitConstants(root_push, bytes / 4, data, 0);
}

void Dx12CommandList::set_index_buffer(BufferHandle buffer, u64 offset) {
    const u64 bytes = device_->buffer_info(buffer).bytes;
    WIMBLE_ASSERT(offset % 4 == 0 && offset < bytes);
    D3D12_INDEX_BUFFER_VIEW view{};
    view.BufferLocation = device_->resource(buffer)->GetGPUVirtualAddress() + offset;
    view.SizeInBytes = static_cast<UINT>(bytes - offset);
    view.Format = DXGI_FORMAT_R32_UINT;
    list_->IASetIndexBuffer(&view);
}

void Dx12CommandList::draw(u32 vertex_count, u32 instance_count) {
    WIMBLE_ASSERT(in_render_pass_);
    list_->DrawInstanced(vertex_count, instance_count, 0, 0);
}

void Dx12CommandList::draw_indexed(u32 index_count, u32 instance_count) {
    WIMBLE_ASSERT(in_render_pass_);
    list_->DrawIndexedInstanced(index_count, instance_count, 0, 0, 0);
}

u32 Dx12CommandList::begin_zone(const char* name) {
    WIMBLE_ASSERT(can_record());
    const u32 zone = device_->open_zone(name);
    write_timestamp(zone_begin_query(zone));
    return zone;
}

void Dx12CommandList::end_zone(u32 zone) {
    WIMBLE_ASSERT(can_record());
    device_->close_zone(zone);
    write_timestamp(zone_end_query(zone));
}

} // namespace wimble::gpu::dx12
