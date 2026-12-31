#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/platform.h"
#include "wimble/core/types.h"
#include "wimble/gpu/device.h"
#include "wimble/gpu/slot_table.h"
#include "wimble/gpu/types.h"
#include "wimble/gpu/upload_region.h"
#include "wimble/memory/arena.h"

#include <atomic>

namespace wimble::gpu {

// The timestamps of one frame: 0 start, 1 end, then two per zone.
inline constexpr u32 max_queries = 2 + 2 * max_gpu_zones;

constexpr u32 zone_begin_query(u32 zone) {
    return 2 + 2 * zone;
}
constexpr u32 zone_end_query(u32 zone) {
    return 3 + 2 * zone;
}

struct BufferInfo {
    u64 bytes = 0;
    void* mapped = nullptr; // null in gpu memory
    bool shader_visible = true;
};

struct TextureInfo {
    u32 width = 0;
    u32 height = 0;
    Format format = Format::none;
    Color clear_color;
};

enum class ResourceKind : u8 { buffer, texture, pipeline };

// A resource no longer used but which the GPU may still be using.
struct RetiredResource {
    u64 frame; // the last frame that can use it
    ResourceKind kind;
    u32 index;
};

// The state shared by the two backends. The backend keeps the resource in its own arrays at the index of the handle.
//
// Order of a frame:
//   begin_frame:  open_frame, timed_wait until the frame it returned finishes, finish_frame, start_recording
//   end_frame:    submit, close_frame
//   finish_frame: store_timings, then release the resources until next_retired is empty
class DeviceBase : public Device {
public:
    void destroy(BufferHandle buffer) final;
    void destroy(TextureHandle texture) final;
    void destroy(PipelineHandle pipeline) final;
    [[nodiscard]] u32 shader_index(BufferHandle buffer) const final;
    [[nodiscard]] u32 shader_index(TextureHandle texture) const final;
    [[nodiscard]] const void* readback_data(BufferHandle buffer) const final;
    [[nodiscard]] UploadAllocation allocate_upload(usize bytes, usize alignment) final;
    [[nodiscard]] u64 frame() const final { return frame_; }
    [[nodiscard]] u64 presented_frames() const final { return presented_frames_; }
    [[nodiscard]] u64 wait_ns() const final { return wait_ns_; }
    [[nodiscard]] const GpuTimings* gpu_timings(u64 finished) const final;
    [[nodiscard]] const AdapterInfo& info() const final { return info_; }
    [[nodiscard]] bool validation_enabled() const final { return validation_enabled_; }
    [[nodiscard]] u32 validation_message_count() const final {
        return validation_messages_.load(std::memory_order_relaxed);
    }

    // --- For the command list ---

    // An old handle stops with an assert.
    [[nodiscard]] u32 index_of(BufferHandle buffer) const { return buffers_.index_of(buffer); }
    [[nodiscard]] u32 index_of(TextureHandle texture) const { return textures_.index_of(texture); }
    [[nodiscard]] u32 index_of(PipelineHandle pipeline) const { return pipelines_.index_of(pipeline); }
    [[nodiscard]] const BufferInfo& buffer_info(BufferHandle buffer) const { return buffer_info_[index_of(buffer)]; }
    [[nodiscard]] const TextureInfo& texture_info(TextureHandle texture) const {
        return texture_info_[index_of(texture)];
    }
    [[nodiscard]] u32 open_zone(const char* name);
    void close_zone(u32 zone);
    // Number of timestamps recorded in the open frame.
    [[nodiscard]] u32 query_count() const { return 2 + 2 * recording_[slot()].zone_count; }
    // The slot of the open frame, less than frames_in_flight.
    [[nodiscard]] u32 slot() const { return static_cast<u32>(frame_ % frames_in_flight); }

protected:
    DeviceBase() = default;
    ~DeviceBase() = default;

    // Allocates memory for the tables. Logs if it is not enough.
    [[nodiscard]] bool init_tables(Arena& storage);

    // If the table is full, logs and returns an invalid handle; the backend releases the resource it had created.
    [[nodiscard]] BufferHandle add_buffer(const BufferInfo& added);
    [[nodiscard]] TextureHandle add_texture(const TextureInfo& added);
    [[nodiscard]] PipelineHandle add_pipeline();

    // The frame to wait for, 0 if there is none.
    [[nodiscard]] u64 open_frame();
    void start_recording();
    void close_frame();
    [[nodiscard]] bool frame_is_open() const { return frame_open_; }

    template <class F>
    void timed_wait(const F& wait) {
        const u64 start = platform::now_ns();
        wait();
        wait_ns_ += platform::now_ns() - start;
    }

    // ticks is the query_count() timestamps of the frame, read only if a command list was taken in the frame.
    void store_timings(u64 finished, const u64* ticks, f64 ns_per_tick);
    void mark_commands_recorded() { recording_[slot()].has_commands = true; }
    void mark_presented() { ++presented_frames_; }
    // completed is the last finished frame. Frees the place of the next resource; false means nothing is left to
    // release.
    [[nodiscard]] bool next_retired(u64 completed, RetiredResource& resource);

    // From any thread.
    void report_validation_message(const char* text);

    AdapterInfo info_{};
    bool validation_enabled_ = false;
    UploadRegion upload_;

private:
    static constexpr u32 retired_capacity = max_buffers + max_textures + max_pipelines;

    struct Recording {
        u64 frame = 0;
        bool has_commands = false;
        u32 zone_count = 0;
        u32 open_zones = 0;
        const char* zone_names[max_gpu_zones] = {};
    };

    void retire(ResourceKind kind, u32 index);

    SlotTable<BufferHandle> buffers_;
    SlotTable<TextureHandle> textures_;
    SlotTable<PipelineHandle> pipelines_;
    BufferInfo* buffer_info_ = nullptr;
    TextureInfo* texture_info_ = nullptr;

    // A ring. Each place enters at most once, so it cannot overflow.
    RetiredResource* retired_ = nullptr;
    u32 retired_first_ = 0;
    u32 retired_count_ = 0;

    u64 frame_ = 0;
    u64 presented_frames_ = 0;
    u64 wait_ns_ = 0;
    bool frame_open_ = false;
    Recording recording_[frames_in_flight];
    GpuTimings timings_[frames_in_flight] = {};
    std::atomic<u32> validation_messages_{0};
};

} // namespace wimble::gpu
