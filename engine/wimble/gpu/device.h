#pragma once

#include "wimble/core/types.h"
#include "wimble/gpu/types.h"
#include "wimble/memory/arena.h"

namespace wimble::gpu {

// Device::begin_commands verir, end_frame'e kadar geçerlidir. Bir listeyi aynı anda tek thread kullanır.
//
// Geçişlerde önceki kullanım, kaynağın önceki kareler dahil son kullanımıdır. Yükleme belleği geçiş istemez.
// Kopyalar, geçişler ve GPU bölgeleri render pass'in dışında kaydedilir; çizim ve durumu pass'in içinde.
class CommandList {
public:
    virtual void copy_buffer(BufferHandle dest, u64 dest_offset, BufferHandle source, u64 source_offset,
                             u64 bytes) = 0;
    // dest'in başına, readback_layout düzeninde. source copy_source kullanımında olmalı.
    virtual void copy_texture_to_buffer(BufferHandle dest, TextureHandle source) = 0;
    // Listenin son komutu olmalı: kopya ekranı bekleyebilir, arkasından gelen iş de beklerdi. GPU süresine girmez.
    // Karede en çok bir kez. source copy_source kullanımında ve pencereye son bildirilen boyda olmalı.
    // Ekrana end_frame verir. Pencere o an görüntü kabul etmiyorsa kopya sessizce atlanabilir.
    virtual void copy_to_window(TextureHandle source) = 0;

    virtual void transition(BufferHandle buffer, BufferUse before, BufferUse after) = 0;
    virtual void transition(TextureHandle texture, TextureUse before, TextureUse after) = 0;

    // Viewport ve scissor'ı bütün hedefe ayarlar.
    virtual void begin_render_pass(const RenderPassDesc& pass) = 0;
    virtual void end_render_pass() = 0;

    virtual void set_viewport(const Viewport& viewport) = 0;
    virtual void set_scissor(const Scissor& scissor) = 0;
    virtual void set_pipeline(PipelineHandle pipeline) = 0;
    // Pipeline değişince korunur. bytes 4'ün katı, en çok max_push_bytes.
    virtual void set_push_constants(const void* data, u32 bytes) = 0;
    // İndeksler 32 bit, offset 4'ün katı.
    virtual void set_index_buffer(BufferHandle buffer, u64 offset) = 0;
    // İlk köşe ve ilk örnek bilerek yok: SV_VertexID ve SV_InstanceID onları DX12'de içermez, Vulkan'da içerir.
    virtual void draw(u32 vertex_count, u32 instance_count) = 0;
    virtual void draw_indexed(u32 index_count, u32 instance_count) = 0;

    // name kopyalanmaz, süreler okunana kadar yaşamalı. Dönen değer end_zone'a verilir.
    [[nodiscard]] virtual u32 begin_zone(const char* name) = 0;
    virtual void end_zone(u32 zone) = 0;

protected:
    CommandList() = default;
    ~CommandList() = default;
    CommandList(const CommandList&) = delete;
    CommandList& operator=(const CommandList&) = delete;
};

// allocate_upload dışındaki bütün çağrılar tek thread'den yapılır. Kaynak kurulamazsa log yazılır ve geçersiz
// tutamaç döner. Aygıt kaybı WIMBLE_CHECK ile durur.
class Device {
public:
    [[nodiscard]] virtual BufferHandle create_buffer(const BufferDesc& desc) = 0;
    [[nodiscard]] virtual TextureHandle create_texture(const TextureDesc& desc) = 0;
    [[nodiscard]] virtual PipelineHandle create_pipeline(const PipelineDesc& desc) = 0;
    // Tutamaç hemen geçersiz olur. Kaynak, onu kullanabilecek son kare GPU'da bitince silinir.
    virtual void destroy(BufferHandle buffer) = 0;
    virtual void destroy(TextureHandle texture) = 0;
    virtual void destroy(PipelineHandle pipeline) = 0;

    // bindless.hlsli'deki dizilerin indeksi. Yükleme belleğinin buffer'ı da okunabilir.
    [[nodiscard]] virtual u32 shader_index(BufferHandle buffer) const = 0;
    [[nodiscard]] virtual u32 shader_index(TextureHandle texture) const = 0;

    // Geri okuma buffer'ının içeriği. Onu yazan kare GPU'da bitmeden okunmaz.
    [[nodiscard]] virtual const void* readback_data(BufferHandle buffer) const = 0;

    // Açık karede, her thread'den. Bellek o kare için geçerlidir. alignment ikinin kuvveti, en çok 64 KB.
    // Buffer içi konum ona hizalıdır, işaretçi ise yalnızca 64 bayta kadar. Bölge dolarsa WIMBLE_CHECK.
    [[nodiscard]] virtual UploadAllocation allocate_upload(usize bytes, usize alignment = 16) = 0;

    // En eski kare GPU'da bitene kadar bekler.
    virtual void begin_frame() = 0;
    // Listeler alındıkları sırayla gönderilir. Şimdilik karede en çok bir tane alınır.
    [[nodiscard]] virtual CommandList& begin_commands() = 0;
    // Komutları gönderir, copy_to_window çağrıldıysa görüntüyü ekrana verir.
    virtual void end_frame() = 0;
    // Kareler arasında çağrılır, gönderilmiş her şey bitince döner.
    virtual void wait_idle() = 0;

    // Pencerenin yeni boyutu. Kareler arasında çağrılır ve wait_idle içerir. Boyut sıfır olamaz.
    virtual void resize_window(u32 width, u32 height) = 0;

    // Son begin_frame'in numarası, ilk kare 1.
    [[nodiscard]] virtual u64 frame() const = 0;
    // Ekrana verilmiş kareler, copy_to_window'un atlandığı kareler sayılmaz.
    [[nodiscard]] virtual u64 presented_frames() const = 0;
    // Son begin_frame'den beri GPU'yu ve ekranı beklemekle geçen süre.
    [[nodiscard]] virtual u64 wait_ns() const = 0;
    // Karenin sonucu okunmadıysa ya da üstüne yazıldıysa null. N. karenin begin_frame'inden sonra N - 2,
    // wait_idle'dan sonra son iki kare okunabilir.
    [[nodiscard]] virtual const GpuTimings* gpu_timings(u64 frame) const = 0;

    [[nodiscard]] virtual const AdapterInfo& info() const = 0;
    // Denetimli derlemede katman kuruluysa true.
    [[nodiscard]] virtual bool validation_enabled() const = 0;
    // Kurulumdan beri uyarı ve hatalar.
    [[nodiscard]] virtual u32 validation_message_count() const = 0;

    // GPU'yu bekler, her şeyi bırakır. Nesne bundan sonra yoktur. DeviceOwner çağırır.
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

    // Kurulamazsa nedenini loglar.
    [[nodiscard]] bool init(const DeviceDesc& desc);
    void destroy();

    [[nodiscard]] Device& operator*() const { return *device_; }
    [[nodiscard]] Device* operator->() const { return device_; }

private:
    Arena storage_;
    Device* device_ = nullptr;
};

} // namespace wimble::gpu
