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

// Bir karenin zaman damgaları: 0 başlangıç, 1 bitiş, sonra bölge başına iki tane.
inline constexpr u32 max_queries = 2 + 2 * max_gpu_zones;

constexpr u32 zone_begin_query(u32 zone) {
    return 2 + 2 * zone;
}
constexpr u32 zone_end_query(u32 zone) {
    return 3 + 2 * zone;
}

struct BufferInfo {
    u64 bytes = 0;
    void* mapped = nullptr; // gpu belleğinde null
    bool shader_visible = true;
};

struct TextureInfo {
    u32 width = 0;
    u32 height = 0;
    Format format = Format::none;
    Color clear_color;
};

enum class ResourceKind : u8 { buffer, texture, pipeline };

// Kullanılmayan ama GPU'nun hâlâ kullanabileceği kaynak.
struct RetiredResource {
    u64 frame; // onu kullanabilecek son kare
    ResourceKind kind;
    u32 index;
};

// İki arka ucun paylaştığı durum. Arka uç kaynağı kendi dizilerinde tutamacın indeksiyle saklar.
//
// Karenin sırası:
//   begin_frame:  open_frame, döndürdüğü kare bitene kadar timed_wait, finish_frame, start_recording
//   end_frame:    gönder, close_frame
//   finish_frame: store_timings, sonra next_retired boşalana kadar kaynakları bırak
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

    // --- Komut listesi için ---

    // Eski tutamaç assert ile durur.
    [[nodiscard]] u32 index_of(BufferHandle buffer) const { return buffers_.index_of(buffer); }
    [[nodiscard]] u32 index_of(TextureHandle texture) const { return textures_.index_of(texture); }
    [[nodiscard]] u32 index_of(PipelineHandle pipeline) const { return pipelines_.index_of(pipeline); }
    [[nodiscard]] const BufferInfo& buffer_info(BufferHandle buffer) const { return buffer_info_[index_of(buffer)]; }
    [[nodiscard]] const TextureInfo& texture_info(TextureHandle texture) const {
        return texture_info_[index_of(texture)];
    }
    [[nodiscard]] u32 open_zone(const char* name);
    void close_zone(u32 zone);
    // Açık karede kaydedilmiş zaman damgası sayısı.
    [[nodiscard]] u32 query_count() const { return 2 + 2 * recording_[slot()].zone_count; }
    // Açık karenin yuvası, frames_in_flight'tan küçük.
    [[nodiscard]] u32 slot() const { return static_cast<u32>(frame_ % frames_in_flight); }

protected:
    DeviceBase() = default;
    ~DeviceBase() = default;

    // Tablolar için bellek ayırır. Yetmezse log yazar.
    [[nodiscard]] bool init_tables(Arena& storage);

    // Tablo doluysa log yazar ve geçersiz tutamaç döner, kurulmuş kaynağı arka uç bırakır.
    [[nodiscard]] BufferHandle add_buffer(const BufferInfo& added);
    [[nodiscard]] TextureHandle add_texture(const TextureInfo& added);
    [[nodiscard]] PipelineHandle add_pipeline();

    // Beklenecek kare, yoksa 0.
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

    // ticks karenin query_count() zaman damgası, yalnızca karede komut listesi alındıysa okunur.
    void store_timings(u64 finished, const u64* ticks, f64 ns_per_tick);
    void mark_commands_recorded() { recording_[slot()].has_commands = true; }
    void mark_presented() { ++presented_frames_; }
    // completed bitmiş son kare. Sıradaki kaynağın yerini boşaltır, false ise bırakılacak bir şey kalmadı.
    [[nodiscard]] bool next_retired(u64 completed, RetiredResource& resource);

    // Her thread'den.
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

    // Halka. Her yer en çok bir kez girer, bu yüzden taşmaz.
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
