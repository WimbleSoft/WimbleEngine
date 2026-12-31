#pragma once

#include "wimble/core/types.h"
#include "wimble/gpu/types.h"
#include "wimble/memory/arena.h"

namespace wimble::gpu {

// Given by Device::begin_commands, valid until end_frame. Only one thread uses a list at a time.
//
// In transitions the previous use is the last use of the resource, earlier frames included. Upload memory needs no
// transition. Copies, transitions and GPU zones are recorded outside a render pass; drawing and its state inside.
class CommandList {
public:
    virtual void copy_buffer(BufferHandle dest, u64 dest_offset, BufferHandle source, u64 source_offset,
                             u64 bytes) = 0;
    // To the start of dest, in readback_layout order. source must be in copy_source use.
    virtual void copy_texture_to_buffer(BufferHandle dest, TextureHandle source) = 0;
    // Must be the last command of the list: the copy can wait for the screen, and work after it would wait too. Not
    // part of the GPU time. At most once per frame. source must be in copy_source use and have the size last reported
    // to the window.
    // end_frame presents it. If the window accepts no image at that moment the copy can be skipped silently.
    virtual void copy_to_window(TextureHandle source) = 0;

    virtual void transition(BufferHandle buffer, BufferUse before, BufferUse after) = 0;
    virtual void transition(TextureHandle texture, TextureUse before, TextureUse after) = 0;

    // Sets the viewport and the scissor to the whole target.
    virtual void begin_render_pass(const RenderPassDesc& pass) = 0;
    virtual void end_render_pass() = 0;

    virtual void set_viewport(const Viewport& viewport) = 0;
    virtual void set_scissor(const Scissor& scissor) = 0;
    virtual void set_pipeline(PipelineHandle pipeline) = 0;
    // Kept when the pipeline changes. bytes is a multiple of 4, at most max_push_bytes.
    virtual void set_push_constants(const void* data, u32 bytes) = 0;
    // Indices are 32 bit, offset is a multiple of 4.
    virtual void set_index_buffer(BufferHandle buffer, u64 offset) = 0;
    // First vertex and first instance are left out on purpose: SV_VertexID and SV_InstanceID do not include them in
    // DX12 but do in Vulkan.
    virtual void draw(u32 vertex_count, u32 instance_count) = 0;
    virtual void draw_indexed(u32 index_count, u32 instance_count) = 0;

    // name is not copied, it must live until the times are read. The returned value is given to end_zone.
    [[nodiscard]] virtual u32 begin_zone(const char* name) = 0;
    virtual void end_zone(u32 zone) = 0;

protected:
    CommandList() = default;
    ~CommandList() = default;
    CommandList(const CommandList&) = delete;
    CommandList& operator=(const CommandList&) = delete;
};

// All calls except allocate_upload are made from one thread. If a resource cannot be created a log is written and an
// invalid handle is returned. Losing the device stops with WIMBLE_CHECK.
class Device {
public:
    [[nodiscard]] virtual BufferHandle create_buffer(const BufferDesc& desc) = 0;
    [[nodiscard]] virtual TextureHandle create_texture(const TextureDesc& desc) = 0;
    [[nodiscard]] virtual PipelineHandle create_pipeline(const PipelineDesc& desc) = 0;
    // The handle becomes invalid at once. The resource is deleted when the last frame that could use it finishes on the
    // GPU.
    virtual void destroy(BufferHandle buffer) = 0;
    virtual void destroy(TextureHandle texture) = 0;
    virtual void destroy(PipelineHandle pipeline) = 0;

    // The index in the arrays of bindless.hlsli. A buffer in upload memory can be read too.
    [[nodiscard]] virtual u32 shader_index(BufferHandle buffer) const = 0;
    [[nodiscard]] virtual u32 shader_index(TextureHandle texture) const = 0;

    // The contents of a readback buffer. Not read before the frame that wrote it finishes on the GPU.
    [[nodiscard]] virtual const void* readback_data(BufferHandle buffer) const = 0;

    // In an open frame, from any thread. The memory is valid for that frame. alignment is a power of two, at most 64
    // KB. The offset in the buffer is aligned to it, the pointer only up to 64 bytes. WIMBLE_CHECK if the region fills
    // up.
    [[nodiscard]] virtual UploadAllocation allocate_upload(usize bytes, usize alignment = 16) = 0;

    // Waits until the oldest frame finishes on the GPU.
    virtual void begin_frame() = 0;
    // Lists are submitted in the order they were taken. For now at most one is taken per frame.
    [[nodiscard]] virtual CommandList& begin_commands() = 0;
    // Submits the commands and presents the image if copy_to_window was called.
    virtual void end_frame() = 0;
    // Called between frames, returns when everything submitted has finished.
    virtual void wait_idle() = 0;

    // The new size of the window. Called between frames and includes wait_idle. The size cannot be zero.
    virtual void resize_window(u32 width, u32 height) = 0;

    // Number of the last begin_frame, the first frame is 1.
    [[nodiscard]] virtual u64 frame() const = 0;
    // Presented frames, frames where copy_to_window was skipped do not count.
    [[nodiscard]] virtual u64 presented_frames() const = 0;
    // Time spent waiting for the GPU and the screen since the last begin_frame.
    [[nodiscard]] virtual u64 wait_ns() const = 0;
    // Null if the frame's result has not been read or was overwritten. After the begin_frame of frame N, N - 2 can be
    // read, after wait_idle the last two frames.
    [[nodiscard]] virtual const GpuTimings* gpu_timings(u64 frame) const = 0;

    [[nodiscard]] virtual const AdapterInfo& info() const = 0;
    // True in a checked build if the layer is installed.
    [[nodiscard]] virtual bool validation_enabled() const = 0;
    // Warnings and errors since setup.
    [[nodiscard]] virtual u32 validation_message_count() const = 0;

    // Waits for the GPU and releases everything. The object no longer exists after this. Called by DeviceOwner.
    virtual void shutdown() = 0;

protected:
    Device() = default;
    ~Device() = default;
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;
};

class DeviceOwner {
public:
    DeviceOwner() = default;
    ~DeviceOwner() { destroy(); }
    DeviceOwner(const DeviceOwner&) = delete;
    DeviceOwner& operator=(const DeviceOwner&) = delete;

    // Logs the reason if it cannot be set up.
    [[nodiscard]] bool init(const DeviceDesc& desc);
    void destroy();

    [[nodiscard]] Device& operator*() const { return *device_; }
    [[nodiscard]] Device* operator->() const { return device_; }

private:
    Arena storage_;
    Device* device_ = nullptr;
};

} // namespace wimble::gpu
