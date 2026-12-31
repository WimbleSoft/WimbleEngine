#include "crowd/simulation.h"
#include "gpu/gpu_support.h"
#include "memory/no_heap.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "viewer/camera.h"
#include "viewer/crowd_scene.h"
#include "viewer/person.h"

#include <cstring>
#include <vector>

using namespace wimble;
using test::Image;
using test::Pixel;
using viewer::CrowdScene;

namespace {

constexpr u32 agent_count = 2000;

// Forwards the calls to the real list and counts the indexed draws.
class CountingList final : public gpu::CommandList {
public:
    explicit CountingList(gpu::CommandList& list) : list_(&list) {}

    u32 indexed_draws = 0;
    u32 last_index_count = 0;
    u32 last_instance_count = 0;

    void copy_buffer(gpu::BufferHandle dest, u64 dest_offset, gpu::BufferHandle source, u64 source_offset,
                     u64 bytes) override {
        list_->copy_buffer(dest, dest_offset, source, source_offset, bytes);
    }
    void copy_texture_to_buffer(gpu::BufferHandle dest, gpu::TextureHandle source) override {
        list_->copy_texture_to_buffer(dest, source);
    }
    void copy_to_window(gpu::TextureHandle source) override { list_->copy_to_window(source); }
    void transition(gpu::BufferHandle buffer, gpu::BufferUse before, gpu::BufferUse after) override {
        list_->transition(buffer, before, after);
    }
    void transition(gpu::TextureHandle texture, gpu::TextureUse before, gpu::TextureUse after) override {
        list_->transition(texture, before, after);
    }
    void begin_render_pass(const gpu::RenderPassDesc& pass) override { list_->begin_render_pass(pass); }
    void end_render_pass() override { list_->end_render_pass(); }
    void set_viewport(const gpu::Viewport& viewport) override { list_->set_viewport(viewport); }
    void set_scissor(const gpu::Scissor& scissor) override { list_->set_scissor(scissor); }
    void set_pipeline(gpu::PipelineHandle pipeline) override { list_->set_pipeline(pipeline); }
    void set_push_constants(const void* data, u32 bytes) override { list_->set_push_constants(data, bytes); }
    void set_index_buffer(gpu::BufferHandle buffer, u64 offset) override { list_->set_index_buffer(buffer, offset); }
    void draw(u32 vertex_count, u32 instance_count) override { list_->draw(vertex_count, instance_count); }
    void draw_indexed(u32 index_count, u32 instance_count) override {
        ++indexed_draws;
        last_index_count = index_count;
        last_instance_count = instance_count;
        list_->draw_indexed(index_count, instance_count);
    }
    [[nodiscard]] u32 begin_zone(const char* name) override { return list_->begin_zone(name); }
    void end_zone(u32 zone) override { list_->end_zone(zone); }

private:
    gpu::CommandList* list_;
};

gpu::DeviceDesc device_desc(gpu::Api api, u32 agents, u32 adapter = 0) {
    return {.api = api, .adapter = adapter, .upload_bytes = CrowdScene::upload_bytes(agents)};
}

Image capture_scene(gpu::Device& device, CrowdScene& scene, gpu::TextureHandle target, u32 width, u32 height) {
    return test::capture(device, target, width, height, [&](gpu::CommandList& list) {
        list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
        (void)scene.record(list, target);
    });
}

void require_same_on_any_worker_count(gpu::Api api) {
    constexpr u32 width = 320;
    constexpr u32 height = 180;
    constexpr usize frames = 3;
    const test::GpuScope device(device_desc(api, agent_count));
    const gpu::TextureHandle target = test::create_color_target(*device, width, height, CrowdScene::sky_color);
    std::vector<Image> expected;
    for (const u32 workers : {1u, 4u, 32u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = workers});
        CrowdScene scene(*jobs, agent_count);
        REQUIRE(scene.init(*device));
        REQUIRE(scene.resize(width, height));
        for (usize frame = 0; frame < frames; ++frame) {
            (void)scene.advance(2, 1.0f);
            const Image image = capture_scene(*device, scene, target, width, height);
            const usize bytes = image.pixels.size() * sizeof(Pixel);
            if (workers == 1) {
                // An image that never changes would come out the same at every worker count.
                REQUIRE(frame == 0 ||
                        std::memcmp(image.pixels.data(), expected[frame - 1].pixels.data(), bytes) != 0);
                expected.push_back(image);
            } else {
                REQUIRE(std::memcmp(image.pixels.data(), expected[frame].pixels.data(), bytes) == 0);
            }
        }
    }
}

Image draw_crowd(gpu::Api api, u32 adapter, u32 width, u32 height) {
    const test::GpuScope device(device_desc(api, agent_count, adapter));
    const gpu::TextureHandle target = test::create_color_target(*device, width, height, CrowdScene::sky_color);
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    CrowdScene scene(*jobs, agent_count);
    REQUIRE(scene.init(*device));
    REQUIRE(scene.resize(width, height));
    (void)scene.advance(1, 1.0f);
    return capture_scene(*device, scene, target, width, height);
}

void require_same_on_both_apis(u32 adapter) {
    const Image dx12 = draw_crowd(gpu::Api::dx12, adapter, 640, 360);
    const Image vulkan = draw_crowd(gpu::Api::vulkan, adapter, 640, 360);
    // Sky at the top, ground and crowd at the bottom: two empty images would be the same too.
    constexpr gpu::Color sky = CrowdScene::sky_color;
    REQUIRE(test::is_near(dx12.at(320, 0), test::srgb_byte(sky.r), test::srgb_byte(sky.g), test::srgb_byte(sky.b), 1));
    REQUIRE_GT(test::largest_difference(dx12.at(320, 0), dx12.at(320, 350)), 20);
    test::require_similar(dx12, vulkan);
}

std::vector<crowd::Transform> world_transforms(crowd::Simulation& simulation) {
    std::vector<crowd::Transform> transforms(agent_count);
    World& world = simulation.world();
    world.for_each(world.query<const crowd::AgentId, const crowd::Transform>(),
                   [&transforms](Entity, const crowd::AgentId& id, const crowd::Transform& transform) {
                       transforms[id.value] = transform;
                   });
    return transforms;
}

} // namespace

TEST_CASE(crowd_scene_is_the_same_on_any_worker_count_dx12) {
    require_same_on_any_worker_count(gpu::Api::dx12);
}

TEST_CASE(crowd_scene_is_the_same_on_any_worker_count_vulkan) {
    require_same_on_any_worker_count(gpu::Api::vulkan);
}

TEST_CASE(crowd_scene_is_the_same_on_both_apis) {
    require_same_on_both_apis(0);
}

TEST_CASE(crowd_scene_is_drawn_by_the_second_adapter) {
    if (test::has_second_adapter()) {
        require_same_on_both_apis(1);
    }
}

TEST_CASE(crowd_scene_draws_the_agent_where_it_stands) {
    constexpr u32 width = 640;
    constexpr u32 height = 360;
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(device_desc(api, 1));
        const gpu::TextureHandle target = test::create_color_target(*device, width, height, CrowdScene::sky_color);
        test::JobScope jobs(JobSystemDesc{.worker_count = 1});
        CrowdScene scene(*jobs, 1);
        REQUIRE(scene.init(*device));
        REQUIRE(scene.resize(width, height));
        (void)scene.advance(1, 1.0f);
        const Image image = capture_scene(*device, scene, target, width, height);

        crowd::Transform transform{};
        World& world = scene.simulation().world();
        world.for_each(world.query<const crowd::Transform>(),
                       [&transform](Entity, const crowd::Transform& value) { transform = value; });
        const viewer::Camera camera = viewer::crowd_camera(
            scene.simulation().side(), 1, static_cast<f32>(width) / static_cast<f32>(height));

        // Of the pixels around the point, those clearly different from the empty ground in the same row. In the first
        // step the camera looks toward -X, a point that moves along Z in the world moves sideways on the screen.
        const auto count_people_pixels = [&](f32 offset_z) {
            const f32 point[4] = {transform.values[3], 0.9f, transform.values[11] + offset_z, 1.0f};
            f32 clip[4] = {};
            for (int i = 0; i < 4; ++i) {
                for (int j = 0; j < 4; ++j) {
                    clip[i] += camera.clip_rows[i][j] * point[j];
                }
            }
            const int x = static_cast<int>((clip[0] / clip[3] * 0.5f + 0.5f) * static_cast<f32>(width));
            const int y = static_cast<int>((0.5f - clip[1] / clip[3] * 0.5f) * static_cast<f32>(height));
            REQUIRE(x >= 10 && x + 10 < static_cast<int>(width) && y >= 10 && y + 10 < static_cast<int>(height));
            int count = 0;
            for (int row = y - 8; row <= y + 8; ++row) {
                const Pixel ground = image.at(width - 20, static_cast<u32>(row));
                for (int column = x - 4; column <= x + 4; ++column) {
                    const Pixel pixel = image.at(static_cast<u32>(column), static_cast<u32>(row));
                    count += test::largest_difference(pixel, ground) > 24 ? 1 : 0;
                }
            }
            return count;
        };
        REQUIRE_GT(count_people_pixels(0.0f), 10);
        REQUIRE_EQ(count_people_pixels(-4.0f), 0);
        REQUIRE_EQ(count_people_pixels(4.0f), 0);
    }
}

TEST_CASE(crowd_scene_sends_every_transform_to_the_gpu) {
    constexpr u32 size = 64;
    constexpr usize transform_bytes = agent_count * sizeof(crowd::Transform);
    constexpr usize agent_bytes = agent_count * sizeof(crowd::AgentId);
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(device_desc(api, agent_count));
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, CrowdScene::sky_color);
        const gpu::BufferHandle transforms =
            device->create_buffer({.bytes = transform_bytes, .memory = gpu::BufferMemory::readback});
        const gpu::BufferHandle agents =
            device->create_buffer({.bytes = agent_bytes, .memory = gpu::BufferMemory::readback});
        REQUIRE(transforms.valid() && agents.valid());
        test::JobScope jobs(JobSystemDesc{.worker_count = 4});
        CrowdScene scene(*jobs, agent_count);
        REQUIRE(scene.init(*device));
        REQUIRE(scene.resize(size, size));

        // The numbers go only in the first frame, the transforms in every frame: the last frame is read.
        constexpr int frames = 3;
        for (int frame = 1; frame <= frames; ++frame) {
            (void)scene.advance(1, 1.0f);
            device->begin_frame();
            CountingList list(device->begin_commands());
            list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
            (void)scene.record(list, target);
            REQUIRE_EQ(list.indexed_draws, 1);
            REQUIRE_EQ(list.last_index_count, viewer::person_index_count);
            REQUIRE_EQ(list.last_instance_count, agent_count);
            if (frame == frames) {
                const auto read_back = [&list](gpu::BufferHandle dest, gpu::BufferHandle source, usize bytes) {
                    list.transition(source, gpu::BufferUse::shader_read, gpu::BufferUse::copy_source);
                    list.copy_buffer(dest, 0, source, 0, bytes);
                    list.transition(source, gpu::BufferUse::copy_source, gpu::BufferUse::shader_read);
                    list.transition(dest, gpu::BufferUse::copy_dest, gpu::BufferUse::host_read);
                };
                read_back(transforms, scene.transform_buffer(), transform_bytes);
                read_back(agents, scene.agent_buffer(), agent_bytes);
            }
            device->end_frame();
        }
        device->wait_idle();

        const std::vector<crowd::Transform> expected = world_transforms(scene.simulation());
        const auto* const drawn = static_cast<const crowd::Transform*>(device->readback_data(transforms));
        const auto* const ids = static_cast<const crowd::AgentId*>(device->readback_data(agents));
        std::vector<bool> seen(agent_count);
        for (u32 i = 0; i < agent_count; ++i) {
            const u32 id = ids[i].value;
            REQUIRE_LT(id, agent_count);
            REQUIRE(!seen[id]);
            seen[id] = true;
            REQUIRE(std::memcmp(&drawn[i], &expected[id], sizeof(crowd::Transform)) == 0);
        }
    }
}

TEST_CASE(crowd_scene_frames_do_not_touch_the_heap) {
    constexpr u32 size = 64;
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(device_desc(api, agent_count));
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, CrowdScene::sky_color);
        test::JobScope jobs(JobSystemDesc{.worker_count = 4});
        CrowdScene scene(*jobs, agent_count);
        REQUIRE(scene.init(*device));
        REQUIRE(scene.resize(size, size));
        const auto run_frames = [&](int count) {
            for (int i = 0; i < count; ++i) {
                (void)scene.advance(1, 1.0f);
                device->begin_frame();
                gpu::CommandList& list = device->begin_commands();
                list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
                (void)scene.record(list, target);
                device->end_frame();
            }
            return true;
        };
        run_frames(60);
        test::require_no_heap([&] { return run_frames(60); });
    }
}
