#include "viewer/triangle_scene.h"

#include "shaders/triangle.ps.dxil.h"
#include "shaders/triangle.ps.spv.h"
#include "shaders/triangle.vs.dxil.h"
#include "shaders/triangle.vs.spv.h"

#include <cstring>

namespace wimble::viewer {

namespace {

struct Vertex {
    f32 position[2];
    f32 color[3];
};
static_assert(sizeof(Vertex) == 20, "triangle.vs.hlsl reads 20 bytes per vertex");

// Counterclockwise on the screen.
constexpr Vertex vertices[] = {
    {{0.0f, 0.8f}, {1.0f, 0.0f, 0.0f}},
    {{-0.8f, -0.8f}, {0.0f, 1.0f, 0.0f}},
    {{0.8f, -0.8f}, {0.0f, 0.0f, 1.0f}},
};

} // namespace

bool TriangleScene::init(gpu::Device& device) {
    device_ = &device;
    pipeline_ = device.create_pipeline({
        .vertex = {gpu::shader_bytes(triangle_vs_dxil), gpu::shader_bytes(triangle_vs_spv)},
        .pixel = {gpu::shader_bytes(triangle_ps_dxil), gpu::shader_bytes(triangle_ps_spv)},
        .name = "triangle",
    });
    vertices_ = device.create_buffer({.bytes = sizeof(vertices), .name = "triangle vertices"});
    return pipeline_.valid() && vertices_.valid();
}

bool TriangleScene::resize(u32, u32) {
    return true;
}

u64 TriangleScene::advance(u32, f32) {
    return 0;
}

u64 TriangleScene::record(gpu::CommandList& list, gpu::TextureHandle target) {
    if (!uploaded_) {
        const gpu::UploadAllocation upload = device_->allocate_upload(sizeof(vertices));
        std::memcpy(upload.data, vertices, sizeof(vertices));
        list.copy_buffer(vertices_, 0, upload.buffer, upload.offset, sizeof(vertices));
        list.transition(vertices_, gpu::BufferUse::copy_dest, gpu::BufferUse::shader_read);
        uploaded_ = true;
    }
    const u32 zone = list.begin_zone("triangle");
    list.begin_render_pass({.color = {.texture = target}});
    list.set_pipeline(pipeline_);
    const u32 vertex_buffer = device_->shader_index(vertices_);
    list.set_push_constants(&vertex_buffer, sizeof(vertex_buffer));
    list.draw(3, 1);
    list.end_render_pass();
    list.end_zone(zone);
    return 0;
}

} // namespace wimble::viewer
