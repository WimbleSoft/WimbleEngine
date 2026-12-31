#pragma once

#include "wimble/core/types.h"

namespace wimble::gpu {

enum class Api : u8 { dx12, vulkan };

constexpr const char* api_name(Api api) {
    return api == Api::dx12 ? "dx12" : "vulkan";
}

inline constexpr u32 frames_in_flight = 2;
inline constexpr u32 max_push_bytes = 128;
inline constexpr u32 max_gpu_zones = 32; // per frame
inline constexpr u32 max_buffers = 4096;
inline constexpr u32 max_textures = 1024;
inline constexpr u32 max_pipelines = 256;

// --- Handles ---

// Generation 0 is invalid.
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

// --- Resources ---

enum class BufferMemory : u8 {
    gpu,      // copy source and target, read in shaders, can be an index buffer
    readback, // only a copy target, read by the CPU
};

struct BufferDesc {
    usize bytes;
    BufferMemory memory = BufferMemory::gpu;
    const char* name = "buffer"; // shows up in validation messages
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

// rgba8_srgb can be a render target, read in shaders and copied. d32 can only be a depth target.
struct TextureDesc {
    u32 width;
    u32 height;
    Format format;
    // Linear. Here and not per pass: the graphics card clears faster if it knows the clear color up front.
    // d32 is always cleared to 0, that is to infinity.
    Color clear_color = {};
    const char* name = "texture";
};

// The same row layout on all cards: rows aligned to 256 bytes, top row first.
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

// The backend picks its own format. The data does not have to be aligned.
struct ShaderCode {
    ShaderBytes dxil;
    ShaderBytes spirv;
};

struct PipelineDesc {
    ShaderCode vertex;
    ShaderCode pixel;
    Format color_format = Format::rgba8_srgb;
    // Must be the same as in the pass the pipeline is used in, none if the pass has no depth.
    Format depth_format = Format::none;
    // Reversed depth: larger is nearer, a pixel that passes writes its depth.
    bool depth_test = false;
    // The vertices of a front face go counterclockwise on the screen.
    bool cull_back = true;
    const char* name = "pipeline";
};

// The indices of the sampler array in the shader, the same as in bindless.hlsli.
enum class Sampler : u32 { linear_clamp, count };

// --- Commands ---

enum class BufferUse : u8 {
    copy_source,
    copy_dest,
    shader_read, // vertex and pixel shader
    index_read,
    host_read, // after the last write to a readback buffer
};

enum class TextureUse : u8 {
    // Only as the previous use: the old contents are discarded and the first pass cannot start with load. The resource
    // must not have been used earlier in the same command list: DX12 does not wait in this transition, only the
    // submission order of the lists provides the order.
    undefined,
    color_target,
    depth_target,
    shader_read, // vertex and pixel shader
    copy_source,
};

enum class LoadOp : u8 { load, clear, discard };
enum class StoreOp : u8 { store, discard };

struct RenderTarget {
    TextureHandle texture;
    LoadOp load = LoadOp::clear;
    StoreOp store = StoreOp::store;
};

// The targets must have the same size and be in color_target and depth_target use.
struct RenderPassDesc {
    RenderTarget color;
    RenderTarget depth = {}; // no depth if the texture is invalid
};

// Pixels, from the top left corner.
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

// --- Device ---

struct DeviceDesc {
    Api api = Api::dx12;
    u32 adapter = 0; // sorted from fast to slow, 0 is the fastest
    usize upload_bytes = 16 * mib; // per frame
    // HWND on Windows, no window if null. The window outlives the device.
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

// Can be write-combined memory: only written in order, never read.
struct UploadAllocation {
    void* data;
    BufferHandle buffer;
    u64 offset; // from the start of the buffer
};

struct GpuZone {
    const char* name;
    u64 ns;
};

struct GpuTimings {
    u64 frame;
    u64 total_ns; // from the start to the end of the commands, excluding the copy to the window
    u32 zone_count;
    GpuZone zones[max_gpu_zones]; // in the order they started
};

} // namespace wimble::gpu
