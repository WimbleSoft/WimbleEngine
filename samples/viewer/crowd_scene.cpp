#include "viewer/crowd_scene.h"

#include "viewer/camera.h"
#include "viewer/person.h"
#include "wimble/core/platform.h"

#include "shaders/crowd.ps.dxil.h"
#include "shaders/crowd.ps.spv.h"
#include "shaders/crowd.vs.dxil.h"
#include "shaders/crowd.vs.spv.h"
#include "shaders/ground.ps.dxil.h"
#include "shaders/ground.ps.spv.h"
#include "shaders/ground.vs.dxil.h"
#include "shaders/ground.vs.spv.h"

#include <cstring>

namespace wimble::viewer {

namespace {

static_assert(sizeof(crowd::Transform) == 48 && sizeof(crowd::AgentId) == 4, "crowd.vs.hlsl reads these sizes");

constexpr usize upload_alignment = 64;
constexpr usize upload_count = 4; // ilk karedeki ayırmalar: dönüşümler, numaralar, köşeler, indeksler
constexpr usize upload_grain = 8; // chunk, yaklaşık 70 KB dönüşüm

// scene.hlsli ile birebir.
struct Push {
    f32 clip_rows[4][4];
    f32 camera_position[3];
    u32 vertex_buffer;
    f32 sky_color[3];
    u32 transform_buffer;
    u32 agent_buffer;
};
static_assert(sizeof(Push) == 100 && sizeof(Push) <= gpu::max_push_bytes);

} // namespace

usize CrowdScene::upload_bytes(u32 agent_count) {
    return agent_count * (sizeof(crowd::Transform) + sizeof(crowd::AgentId)) + sizeof(PersonMesh) +
           upload_count * upload_alignment;
}

bool CrowdScene::init(gpu::Device& device) {
    device_ = &device;
    crowd_pipeline_ = device.create_pipeline({
        .vertex = {gpu::shader_bytes(crowd_vs_dxil), gpu::shader_bytes(crowd_vs_spv)},
        .pixel = {gpu::shader_bytes(crowd_ps_dxil), gpu::shader_bytes(crowd_ps_spv)},
        .depth_format = gpu::Format::d32,
        .depth_test = true,
        .name = "crowd",
    });
    ground_pipeline_ = device.create_pipeline({
        .vertex = {gpu::shader_bytes(ground_vs_dxil), gpu::shader_bytes(ground_vs_spv)},
        .pixel = {gpu::shader_bytes(ground_ps_dxil), gpu::shader_bytes(ground_ps_spv)},
        .depth_format = gpu::Format::d32,
        .depth_test = true,
        .name = "ground",
    });
    vertices_ = device.create_buffer({.bytes = sizeof(PersonMesh::vertices), .name = "person vertices"});
    indices_ = device.create_buffer({.bytes = sizeof(PersonMesh::indices), .name = "person indices"});
    transforms_ = device.create_buffer({.bytes = agent_count_ * sizeof(crowd::Transform), .name = "crowd transforms"});
    agents_ = device.create_buffer({.bytes = agent_count_ * sizeof(crowd::AgentId), .name = "crowd agents"});
    if (!crowd_pipeline_.valid() || !ground_pipeline_.valid() || !vertices_.valid() || !indices_.valid() ||
        !transforms_.valid() || !agents_.valid()) {
        return false;
    }

    simulation_.init(*jobs_);
    simulation_.spawn(agent_count_);
    World& world = simulation_.world();
    upload_schedule_.init(world, *jobs_);
    const auto crowd_query = world.query<const crowd::AgentId, const crowd::Transform>();
    upload_schedule_.add_system(
        "upload", SystemAccess().read<crowd::AgentId, crowd::Transform>(), [this, crowd_query](SystemContext& context) {
            crowd::Transform* const transforms = upload_transforms_;
            crowd::AgentId* const agents = upload_agents_;
            context.parallel_for_each_chunk(
                crowd_query, upload_grain,
                [transforms, agents](const ChunkView& chunk, const crowd::AgentId* ids, const crowd::Transform* rows,
                                     Commands&) {
                    std::memcpy(transforms + chunk.first, rows, chunk.count * sizeof(crowd::Transform));
                    if (agents != nullptr) {
                        std::memcpy(agents + chunk.first, ids, chunk.count * sizeof(crowd::AgentId));
                    }
                });
        });
    upload_schedule_.build();
    return true;
}

bool CrowdScene::resize(u32 width, u32 height) {
    if (depth_.valid()) {
        device_->destroy(depth_);
    }
    depth_ = device_->create_texture(
        {.width = width, .height = height, .format = gpu::Format::d32, .name = "scene depth"});
    aspect_ = static_cast<f32>(width) / static_cast<f32>(height);
    return depth_.valid();
}

u64 CrowdScene::advance(u32 steps) {
    const u64 start = platform::now_ns();
    for (u32 i = 0; i < steps; ++i) {
        simulation_.step();
    }
    step_ += steps;
    return platform::now_ns() - start;
}

void CrowdScene::copy_mesh(gpu::CommandList& list) {
    const PersonMesh mesh = make_person_mesh();
    const gpu::UploadAllocation vertices = device_->allocate_upload(sizeof(mesh.vertices), upload_alignment);
    const gpu::UploadAllocation indices = device_->allocate_upload(sizeof(mesh.indices), upload_alignment);
    std::memcpy(vertices.data, mesh.vertices, sizeof(mesh.vertices));
    std::memcpy(indices.data, mesh.indices, sizeof(mesh.indices));
    list.copy_buffer(vertices_, 0, vertices.buffer, vertices.offset, sizeof(mesh.vertices));
    list.copy_buffer(indices_, 0, indices.buffer, indices.offset, sizeof(mesh.indices));
    list.transition(vertices_, gpu::BufferUse::copy_dest, gpu::BufferUse::shader_read);
    list.transition(indices_, gpu::BufferUse::copy_dest, gpu::BufferUse::index_read);
}

u64 CrowdScene::record(gpu::CommandList& list, gpu::TextureHandle target) {
    const usize transform_bytes = agent_count_ * sizeof(crowd::Transform);
    const usize agent_bytes = agent_count_ * sizeof(crowd::AgentId);

    const u64 upload_start = platform::now_ns();
    const gpu::UploadAllocation transforms = device_->allocate_upload(transform_bytes, upload_alignment);
    gpu::UploadAllocation agents{};
    if (!uploaded_) {
        agents = device_->allocate_upload(agent_bytes, upload_alignment);
    }
    upload_transforms_ = static_cast<crowd::Transform*>(transforms.data);
    upload_agents_ = static_cast<crowd::AgentId*>(agents.data);
    upload_schedule_.update();
    const u64 upload_ns = platform::now_ns() - upload_start;

    const u32 upload_zone = list.begin_zone("upload");
    if (uploaded_) {
        list.transition(transforms_, gpu::BufferUse::shader_read, gpu::BufferUse::copy_dest);
    } else {
        copy_mesh(list);
        list.copy_buffer(agents_, 0, agents.buffer, agents.offset, agent_bytes);
        list.transition(agents_, gpu::BufferUse::copy_dest, gpu::BufferUse::shader_read);
        uploaded_ = true;
    }
    list.copy_buffer(transforms_, 0, transforms.buffer, transforms.offset, transform_bytes);
    list.transition(transforms_, gpu::BufferUse::copy_dest, gpu::BufferUse::shader_read);
    list.end_zone(upload_zone);

    const Camera camera = crowd_camera(simulation_.side(), step_, aspect_);
    Push push{
        .clip_rows = {},
        .camera_position = {camera.position.x, camera.position.y, camera.position.z},
        .vertex_buffer = device_->shader_index(vertices_),
        .sky_color = {sky_color.r, sky_color.g, sky_color.b},
        .transform_buffer = device_->shader_index(transforms_),
        .agent_buffer = device_->shader_index(agents_),
    };
    std::memcpy(push.clip_rows, camera.clip_rows, sizeof(push.clip_rows));

    const u32 draw_zone = list.begin_zone("draw");
    list.transition(depth_, gpu::TextureUse::undefined, gpu::TextureUse::depth_target);
    list.begin_render_pass({
        .color = {.texture = target},
        .depth = {.texture = depth_, .store = gpu::StoreOp::discard},
    });
    list.set_push_constants(&push, sizeof(push));
    list.set_pipeline(crowd_pipeline_);
    list.set_index_buffer(indices_, 0);
    list.draw_indexed(person_index_count, agent_count_);
    // Zemin sonra: kalabalığın kapattığı pikseller boşuna boyanmaz.
    list.set_pipeline(ground_pipeline_);
    list.draw(6, 1);
    list.end_render_pass();
    list.end_zone(draw_zone);
    return upload_ns;
}

} // namespace wimble::viewer
