#pragma once

#include "wimble/core/types.h"

namespace wimble::gpu {

enum class Api : u8 { dx12, vulkan };

constexpr const char* api_name(Api api) {
    return api == Api::dx12 ? "dx12" : "vulkan";
}

inline constexpr u32 frames_in_flight = 2;
inline constexpr u32 max_push_bytes = 128;
inline constexpr u32 max_gpu_zones = 32; // kare başına
inline constexpr u32 max_buffers = 4096;
inline constexpr u32 max_textures = 1024;
inline constexpr u32 max_pipelines = 256;

// --- Tutamaçlar ---

// Nesil 0 geçersizdir.
template <class Tag>
struct Handle {
    u32 index = 0;
    u32 generation = 0;

    [[nodiscard]] bool valid() const { return generation != 0; }
    bool operator==(const Handle&) const = default;
};

using BufferHandle = Handle<struct BufferTag>;
using TextureHandle = Handle<struct TextureTag>;
using PipelineHandle = Handle<struct PipelineTag>;

// --- Kaynaklar ---

enum class BufferMemory : u8 {
    gpu,      // kopya kaynağı ve hedefi, shader'da okunur, indeks buffer'ı olur
    readback, // yalnızca kopya hedefi, işlemciden okunur
};

struct BufferDesc {
    usize bytes;
    BufferMemory memory = BufferMemory::gpu;
    const char* name = "buffer"; // doğrulama mesajlarında görünür
};

enum class Format : u8 {
    none,
    rgba8_srgb,
    d32,
};

struct Color {
    f32 r = 0.0f;
    f32 g = 0.0f;
    f32 b = 0.0f;
    f32 a = 1.0f;
};

// rgba8_srgb çizim hedefi olur, shader'da okunur, kopyalanır. d32 yalnızca derinlik hedefi olur.
struct TextureDesc {
    u32 width;
    u32 height;
    Format format;
    // Doğrusal. Pass başına değil burada: ekran kartı temizlemeyi rengi baştan bilirse hızlandırıyor.
    // d32 her zaman 0'a, yani sonsuza temizlenir.
    Color clear_color = {};
    const char* name = "texture";
};

// Bütün kartlarda aynı satır düzeni: satırlar 256 bayta hizalı, üst satır önce.
struct ReadbackLayout {
    u32 row_bytes;
    usize bytes;
};

constexpr ReadbackLayout readback_layout(u32 width, u32 height) {
    const usize row_bytes = align_up(usize{width} * 4, 256);
    return {static_cast<u32>(row_bytes), row_bytes * height};
}

struct ShaderBytes {
    const u8* data = nullptr;
    usize bytes = 0;
};

template <usize count>
constexpr ShaderBytes shader_bytes(const u8 (&code)[count]) {
    return {code, count};
}

// Arka uç kendi biçimini seçer. Verinin hizalı olması gerekmez.
struct ShaderCode {
    ShaderBytes dxil;
    ShaderBytes spirv;
};

struct PipelineDesc {
    ShaderCode vertex;
    ShaderCode pixel;
    Format color_format = Format::rgba8_srgb;
    // Pipeline'ın kullanıldığı pass'inkiyle aynı olmalı, pass'te derinlik yoksa none.
    Format depth_format = Format::none;
    // Ters derinlik: büyük olan yakındır, geçen piksel derinliğini yazar.
    bool depth_test = false;
    // Ön yüzün köşeleri ekranda saat yönünün tersine dizilir.
    bool cull_back = true;
    const char* name = "pipeline";
};

// Shader'daki sampler dizisinin indeksleri, bindless.hlsli ile aynı.
enum class Sampler : u32 { linear_clamp, count };

// --- Komutlar ---

enum class BufferUse : u8 {
    copy_source,
    copy_dest,
    shader_read, // vertex ve pixel shader
    index_read,
    host_read, // geri okuma buffer'ına son yazmadan sonra
};

enum class TextureUse : u8 {
    // Yalnızca önceki kullanım: eski içerik atılır, ilk pass load ile başlayamaz. Kaynak aynı komut listesinde daha
    // önce kullanılmamış olmalı: DX12 bu geçişte beklemez, sırayı yalnızca listelerin gönderilme sırası sağlar.
    undefined,
    color_target,
    depth_target,
    shader_read, // vertex ve pixel shader
    copy_source,
};

enum class LoadOp : u8 { load, clear, discard };
enum class StoreOp : u8 { store, discard };

struct RenderTarget {
    TextureHandle texture;
    LoadOp load = LoadOp::clear;
    StoreOp store = StoreOp::store;
};

// Hedefler aynı boyda, color_target ve depth_target kullanımında olmalı.
struct RenderPassDesc {
    RenderTarget color;
    RenderTarget depth = {}; // texture geçersizse derinlik yok
};

// Piksel, sol üst köşeden.
struct Viewport {
    f32 x;
    f32 y;
    f32 width;
    f32 height;
};

struct Scissor {
    u32 x;
    u32 y;
    u32 width;
    u32 height;
};

// --- Aygıt ---

struct DeviceDesc {
    Api api = Api::dx12;
    u32 adapter = 0; // hızlıdan yavaşa sıralı, 0 en hızlısı
    usize upload_bytes = 16 * mib; // kare başına
    // Windows'ta HWND, null ise penceresiz. Pencere aygıttan uzun yaşar.
    void* window = nullptr;
    u32 window_width = 0;
    u32 window_height = 0;
    bool vsync = true;
};

struct AdapterInfo {
    char name[256]; // UTF-8
    char driver[64];
    u64 video_memory_bytes;
    bool ray_tracing;
    bool mesh_shaders;
};

// Yazma birleştirmeli bellek olabilir: yalnızca sırayla yazılır, okunmaz.
struct UploadAllocation {
    void* data;
    BufferHandle buffer;
    u64 offset; // buffer'ın başından
};

struct GpuZone {
    const char* name;
    u64 ns;
};

struct GpuTimings {
    u64 frame;
    u64 total_ns; // komutların başından sonuna, pencereye kopya hariç
    u32 zone_count;
    GpuZone zones[max_gpu_zones]; // başlama sırasıyla
};

} // namespace wimble::gpu
