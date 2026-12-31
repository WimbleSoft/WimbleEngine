#include "wimble/gpu/device_base.h"

#include "wimble/core/log.h"

namespace wimble::gpu {

bool DeviceBase::init_tables(Arena& storage) {
    buffer_info_ = storage.alloc_array<BufferInfo>(max_buffers);
    texture_info_ = storage.alloc_array<TextureInfo>(max_textures);
    retired_ = storage.alloc_array<RetiredResource>(retired_capacity);
    if (buffer_info_ == nullptr || texture_info_ == nullptr || retired_ == nullptr ||
        !buffers_.init(storage, max_buffers) || !textures_.init(storage, max_textures) ||
        !pipelines_.init(storage, max_pipelines)) {
        log_error("gpu: out of memory for the resource tables");
        return false;
    }
    return true;
}

BufferHandle DeviceBase::add_buffer(const BufferInfo& added) {
    const BufferHandle handle = buffers_.take();
    if (handle.valid()) {
        buffer_info_[handle.index] = added;
    } else {
        log_error("gpu: more than %u buffers", max_buffers);
    }
    return handle;
}

TextureHandle DeviceBase::add_texture(const TextureInfo& added) {
    const TextureHandle handle = textures_.take();
    if (handle.valid()) {
        texture_info_[handle.index] = added;
    } else {
        log_error("gpu: more than %u textures", max_textures);
    }
    return handle;
}

PipelineHandle DeviceBase::add_pipeline() {
    const PipelineHandle handle = pipelines_.take();
    if (!handle.valid()) {
        log_error("gpu: more than %u pipelines", max_pipelines);
    }
    return handle;
}

void DeviceBase::destroy(BufferHandle buffer) {
    const u32 index = index_of(buffer);
    buffers_.retire(buffer);
    retire(ResourceKind::buffer, index);
}

void DeviceBase::destroy(TextureHandle texture) {
    const u32 index = index_of(texture);
    textures_.retire(texture);
    retire(ResourceKind::texture, index);
}

void DeviceBase::destroy(PipelineHandle pipeline) {
    const u32 index = index_of(pipeline);
    pipelines_.retire(pipeline);
    retire(ResourceKind::pipeline, index);
}

void DeviceBase::retire(ResourceKind kind, u32 index) {
    WIMBLE_ASSERT(retired_count_ < retired_capacity);
    // If no frame is open, frame_ is the last submitted frame and is the latest that could have used the resource.
    retired_[(retired_first_ + retired_count_) % retired_capacity] = {frame_, kind, index};
    ++retired_count_;
}

bool DeviceBase::next_retired(u64 completed, RetiredResource& resource) {
    if (retired_count_ == 0 || retired_[retired_first_].frame > completed) {
        return false;
    }
    resource = retired_[retired_first_];
    retired_first_ = (retired_first_ + 1) % retired_capacity;
    --retired_count_;
    switch (resource.kind) {
    case ResourceKind::buffer:
        buffers_.release(resource.index);
        break;
    case ResourceKind::texture:
        textures_.release(resource.index);
        break;
    case ResourceKind::pipeline:
        pipelines_.release(resource.index);
        break;
    }
    return true;
}

u32 DeviceBase::shader_index(BufferHandle buffer) const {
    WIMBLE_ASSERT(buffer_info(buffer).shader_visible, "readback buffers cannot be read by shaders");
    return index_of(buffer);
}

u32 DeviceBase::shader_index(TextureHandle texture) const {
    WIMBLE_ASSERT(texture_info(texture).format != Format::d32, "depth targets cannot be read by shaders");
    return index_of(texture);
}

const void* DeviceBase::readback_data(BufferHandle buffer) const {
    const BufferInfo& source = buffer_info(buffer);
    WIMBLE_ASSERT(source.mapped != nullptr && !source.shader_visible, "not a readback buffer");
    return source.mapped;
}

UploadAllocation DeviceBase::allocate_upload(usize bytes, usize alignment) {
    WIMBLE_ASSERT(frame_open_, "upload memory belongs to an open frame");
    return upload_.allocate(bytes, alignment);
}

u64 DeviceBase::open_frame() {
    WIMBLE_ASSERT(!frame_open_, "begin_frame was called twice");
    frame_open_ = true;
    wait_ns_ = 0;
    ++frame_;
    return frame_ > frames_in_flight ? frame_ - frames_in_flight : 0;
}

void DeviceBase::start_recording() {
    recording_[slot()] = {};
    recording_[slot()].frame = frame_;
    upload_.begin_frame(slot());
}

void DeviceBase::close_frame() {
    WIMBLE_ASSERT(frame_open_, "end_frame without begin_frame");
    WIMBLE_ASSERT(recording_[slot()].open_zones == 0, "a gpu zone was not ended");
    frame_open_ = false;
}

u32 DeviceBase::open_zone(const char* name) {
    Recording& recording = recording_[slot()];
    WIMBLE_CHECK(recording.zone_count < max_gpu_zones, "more than %u gpu zones in a frame", max_gpu_zones);
    recording.zone_names[recording.zone_count] = name;
    recording.open_zones |= 1u << recording.zone_count;
    return recording.zone_count++;
}

void DeviceBase::close_zone(u32 zone) {
    Recording& recording = recording_[slot()];
    WIMBLE_ASSERT(zone < recording.zone_count && (recording.open_zones & (1u << zone)) != 0, "gpu zone is not open");
    recording.open_zones &= ~(1u << zone);
}
static_assert(max_gpu_zones <= 32, "open_zones has one bit per zone");

void DeviceBase::store_timings(u64 finished, const u64* ticks, f64 ns_per_tick) {
    const u32 index = static_cast<u32>(finished % frames_in_flight);
    const Recording& recording = recording_[index];
    GpuTimings& result = timings_[index];
    if (recording.frame != finished || result.frame == finished) {
        return;
    }
    const auto elapsed = [ticks, ns_per_tick](u32 first, u32 last) {
        // The number must not overflow if the clock briefly goes backwards.
        return ticks[last] > ticks[first]
                   ? static_cast<u64>(static_cast<f64>(ticks[last] - ticks[first]) * ns_per_tick)
                   : 0;
    };
    result.frame = finished;
    result.total_ns = recording.has_commands ? elapsed(0, 1) : 0;
    result.zone_count = recording.zone_count;
    for (u32 i = 0; i < recording.zone_count; ++i) {
        result.zones[i] = {recording.zone_names[i], elapsed(zone_begin_query(i), zone_end_query(i))};
    }
}

const GpuTimings* DeviceBase::gpu_timings(u64 finished) const {
    const GpuTimings& result = timings_[finished % frames_in_flight];
    return finished != 0 && result.frame == finished ? &result : nullptr;
}

void DeviceBase::report_validation_message(const char* text) {
    validation_messages_.fetch_add(1, std::memory_order_relaxed);
    log_error("gpu validation: %s", text);
}

} // namespace wimble::gpu
