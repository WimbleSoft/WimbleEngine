#include "gpu/gpu_support.h"
#include "memory/no_heap.h"
#include "support/test.h"
#include "wimble/gpu/device.h"
#include "wimble/gpu/upload_region.h"
#include "wimble/memory/budget.h"

#include "shaders/test_fullscreen.vs.dxil.h"
#include "shaders/test_fullscreen.vs.spv.h"
#include "shaders/test_pulled.vs.dxil.h"
#include "shaders/test_pulled.vs.spv.h"
#include "shaders/test_push.ps.dxil.h"
#include "shaders/test_push.ps.spv.h"
#include "shaders/test_texture.ps.dxil.h"
#include "shaders/test_texture.ps.spv.h"
#include "shaders/triangle.ps.dxil.h"
#include "shaders/triangle.ps.spv.h"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <string_view>
#include <thread>
#include <vector>

using namespace wimble;
using test::Image;
using test::Pixel;
using test::TestVertex;

namespace {

constexpr u32 size = 64;
constexpr gpu::Color background{0.0f, 0.0f, 0.0f, 1.0f};

struct PulledPush {
    u32 vertex_buffers[2];
};

gpu::PipelineHandle create_pulled_pipeline(gpu::Device& device, bool depth, bool cull_back) {
    const gpu::PipelineHandle pipeline = device.create_pipeline({
        .vertex = {gpu::shader_bytes(test_pulled_vs_dxil), gpu::shader_bytes(test_pulled_vs_spv)},
        .pixel = {gpu::shader_bytes(triangle_ps_dxil), gpu::shader_bytes(triangle_ps_spv)},
        .depth_format = depth ? gpu::Format::d32 : gpu::Format::none,
        .depth_test = depth,
        .cull_back = cull_back,
        .name = "test pulled",
    });
    REQUIRE(pipeline.valid());
    return pipeline;
}

void begin_color_pass(gpu::CommandList& list, gpu::TextureHandle target) {
    list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
    list.begin_render_pass({.color = {.texture = target}});
}

void draw_pulled(gpu::CommandList& list, const gpu::Device& device, gpu::PipelineHandle pipeline,
                 gpu::BufferHandle first, gpu::BufferHandle second, u32 instance_count) {
    const PulledPush push{{device.shader_index(first), device.shader_index(second)}};
    list.set_pipeline(pipeline);
    list.set_push_constants(&push, sizeof(push));
    list.draw(3, instance_count);
}

// The vertices are counterclockwise on the screen: top, bottom left, bottom right.
std::vector<TestVertex> make_triangle(f32 center_x, f32 half_width, f32 depth, f32 r, f32 g, f32 b) {
    return {
        {{center_x, 0.8f, depth}, {r, g, b}},
        {{center_x - half_width, -0.8f, depth}, {r, g, b}},
        {{center_x + half_width, -0.8f, depth}, {r, g, b}},
    };
}

gpu::BufferHandle create_vertices(gpu::Device& device, const std::vector<TestVertex>& vertices) {
    return test::create_filled_buffer(device, vertices.data(), vertices.size() * sizeof(TestVertex));
}

bool is_background(Pixel pixel) {
    return test::is_near(pixel, 0, 0, 0, 0);
}

} // namespace

TEST_CASE(gpu_device_is_created_and_destroyed_twice) {
    for (const gpu::Api api : test::gpu_apis) {
        for (int turn = 0; turn < 2; ++turn) {
            {
                const test::GpuScope device(gpu::DeviceDesc{.api = api});
                REQUIRE_GT(std::string_view(device->info().name).size(), 0);
                REQUIRE_GT(std::string_view(device->info().driver).size(), 0);
                REQUIRE_EQ(device->frame(), 0);
                REQUIRE_GT(memory_usage(MemoryTag::gpu).current, 0);
            }
            REQUIRE_EQ(memory_usage(MemoryTag::gpu).current, 0);
        }
    }
}

TEST_CASE(gpu_missing_adapter_is_refused) {
    for (const gpu::Api api : test::gpu_apis) {
        gpu::DeviceOwner device;
        REQUIRE(!device.init({.api = api, .adapter = 1000}));
        REQUIRE_EQ(memory_usage(MemoryTag::gpu).current, 0);
        // The same object can be initialized afterwards.
        REQUIRE(device.init({.api = api}));
    }
}

TEST_CASE(gpu_clear_color_is_srgb_encoded) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        // The row does not fit 256 bytes exactly, so the row alignment of the readback is tried too.
        constexpr u32 width = 37;
        constexpr u32 height = 21;
        const gpu::TextureHandle target =
            test::create_color_target(*device, width, height, {0.2f, 1.0f, 0.02f, 1.0f});
        const Image image = test::capture(*device, target, width, height, [&](gpu::CommandList& list) {
            begin_color_pass(list, target);
            list.end_render_pass();
        });
        const int red = test::srgb_byte(0.2);
        const int blue = test::srgb_byte(0.02);
        // It would be 51 if it were not encoded.
        REQUIRE_GT(red, 100);
        for (const Pixel pixel : image.pixels) {
            REQUIRE(test::is_near(pixel, red, 255, blue, 1));
        }
    }
}

TEST_CASE(gpu_buffer_copies_keep_every_byte) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        constexpr usize bytes = 100'000;
        constexpr usize offset = 256;
        std::vector<u8> source(bytes);
        for (usize i = 0; i < bytes; ++i) {
            source[i] = static_cast<u8>((i * 131) ^ (i >> 8));
        }
        const gpu::BufferHandle middle = device->create_buffer({.bytes = bytes + offset});
        const gpu::BufferHandle readback =
            device->create_buffer({.bytes = bytes, .memory = gpu::BufferMemory::readback});
        REQUIRE(middle.valid() && readback.valid());

        device->begin_frame();
        gpu::CommandList& list = device->begin_commands();
        // The start of the upload region must be in use so that the returned position is not zero.
        const gpu::UploadAllocation first = device->allocate_upload(10);
        const gpu::UploadAllocation upload = device->allocate_upload(bytes, 256);
        REQUIRE_EQ(first.offset, 0);
        REQUIRE_EQ(upload.offset, 256);
        std::memcpy(upload.data, source.data(), bytes);
        list.copy_buffer(middle, offset, upload.buffer, upload.offset, bytes);
        list.transition(middle, gpu::BufferUse::copy_dest, gpu::BufferUse::copy_source);
        list.copy_buffer(readback, 0, middle, offset, bytes);
        list.transition(readback, gpu::BufferUse::copy_dest, gpu::BufferUse::host_read);
        device->end_frame();
        device->wait_idle();
        REQUIRE(std::memcmp(device->readback_data(readback), source.data(), bytes) == 0);
    }
}

TEST_CASE(gpu_one_draw_reads_two_buffers_by_index) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, background);
        const gpu::PipelineHandle pipeline = create_pulled_pipeline(*device, false, true);
        const gpu::BufferHandle left = create_vertices(*device, make_triangle(-0.5f, 0.4f, 0.0f, 0.0f, 1.0f, 0.0f));
        const gpu::BufferHandle right = create_vertices(*device, make_triangle(0.5f, 0.4f, 0.0f, 0.0f, 0.0f, 1.0f));
        const Image image = test::capture(*device, target, size, size, [&](gpu::CommandList& list) {
            begin_color_pass(list, target);
            draw_pulled(list, *device, pipeline, left, right, 2);
            list.end_render_pass();
        });
        REQUIRE(test::is_near(image.at(16, 40), 0, 255, 0, 0));
        REQUIRE(test::is_near(image.at(48, 40), 0, 0, 255, 0));
        REQUIRE(is_background(image.at(32, 40)));
    }
}

TEST_CASE(gpu_target_is_read_as_a_texture) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle first = test::create_color_target(*device, size, size, {0.1f, 0.3f, 0.7f, 1.0f});
        const gpu::TextureHandle second = test::create_color_target(*device, size, size, background);
        const gpu::PipelineHandle draw = create_pulled_pipeline(*device, false, true);
        const gpu::PipelineHandle sample = device->create_pipeline({
            .vertex = {gpu::shader_bytes(test_fullscreen_vs_dxil), gpu::shader_bytes(test_fullscreen_vs_spv)},
            .pixel = {gpu::shader_bytes(test_texture_ps_dxil), gpu::shader_bytes(test_texture_ps_spv)},
            .name = "test texture",
        });
        REQUIRE(sample.valid());
        const gpu::BufferHandle vertices =
            create_vertices(*device, make_triangle(-0.3f, 0.5f, 0.0f, 1.0f, 0.5f, 0.0f));

        const Image drawn = test::capture(*device, first, size, size, [&](gpu::CommandList& list) {
            begin_color_pass(list, first);
            draw_pulled(list, *device, draw, vertices, vertices, 1);
            list.end_render_pass();
        });
        // Drawn and read in the same frame, the transition itself is tried too.
        const Image sampled = test::capture(*device, second, size, size, [&](gpu::CommandList& list) {
            begin_color_pass(list, first);
            draw_pulled(list, *device, draw, vertices, vertices, 1);
            list.end_render_pass();
            list.transition(first, gpu::TextureUse::color_target, gpu::TextureUse::shader_read);
            begin_color_pass(list, second);
            const u32 texture_index = device->shader_index(first);
            list.set_pipeline(sample);
            list.set_push_constants(&texture_index, sizeof(texture_index));
            list.draw(3, 1);
            list.end_render_pass();
        });
        REQUIRE(test::is_near(drawn.at(22, 40), 255, test::srgb_byte(0.5), 0, 1));
        for (usize i = 0; i < drawn.pixels.size(); ++i) {
            const Pixel expected = drawn.pixels[i];
            REQUIRE(test::is_near(sampled.pixels[i], expected.r, expected.g, expected.b, 1));
        }
    }
}

TEST_CASE(gpu_push_constants_reach_the_last_byte) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, background);
        const gpu::PipelineHandle pipeline = device->create_pipeline({
            .vertex = {gpu::shader_bytes(test_fullscreen_vs_dxil), gpu::shader_bytes(test_fullscreen_vs_spv)},
            .pixel = {gpu::shader_bytes(test_push_ps_dxil), gpu::shader_bytes(test_push_ps_spv)},
            .name = "test push",
        });
        REQUIRE(pipeline.valid());
        // The color of a stripe is the bits of its number. The last byte is in the alpha of the last one.
        f32 colors[8][4];
        static_assert(sizeof(colors) == gpu::max_push_bytes);
        for (u32 i = 0; i < 8; ++i) {
            for (u32 channel = 0; channel < 3; ++channel) {
                colors[i][channel] = ((i >> channel) & 1) != 0 ? 1.0f : 0.0f;
            }
            colors[i][3] = 1.0f;
        }
        const Image image = test::capture(*device, target, size, size, [&](gpu::CommandList& list) {
            begin_color_pass(list, target);
            list.set_pipeline(pipeline);
            list.set_push_constants(colors, sizeof(colors));
            list.draw(3, 1);
            list.end_render_pass();
        });
        for (u32 y = 0; y < size; ++y) {
            for (u32 x = 0; x < size; ++x) {
                const u32 i = x / (size / 8);
                const int r = (i & 1) != 0 ? 255 : 0;
                const int g = (i & 2) != 0 ? 255 : 0;
                const int b = (i & 4) != 0 ? 255 : 0;
                REQUIRE(test::is_near(image.at(x, y), r, g, b, 0));
            }
        }
    }
}

TEST_CASE(gpu_loaded_target_keeps_the_previous_pass) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, {0.0f, 0.0f, 1.0f, 1.0f});
        const gpu::PipelineHandle pipeline = create_pulled_pipeline(*device, false, true);
        const gpu::BufferHandle left = create_vertices(*device, make_triangle(-0.5f, 0.4f, 0.0f, 0.0f, 1.0f, 0.0f));
        const gpu::BufferHandle right = create_vertices(*device, make_triangle(0.5f, 0.4f, 0.0f, 1.0f, 0.0f, 0.0f));
        const Image image = test::capture(*device, target, size, size, [&](gpu::CommandList& list) {
            begin_color_pass(list, target);
            draw_pulled(list, *device, pipeline, left, left, 1);
            list.end_render_pass();
            list.transition(target, gpu::TextureUse::color_target, gpu::TextureUse::shader_read);
            list.transition(target, gpu::TextureUse::shader_read, gpu::TextureUse::color_target);
            list.begin_render_pass({.color = {.texture = target, .load = gpu::LoadOp::load}});
            draw_pulled(list, *device, pipeline, right, right, 1);
            list.end_render_pass();
        });
        REQUIRE(test::is_near(image.at(16, 40), 0, 255, 0, 0));
        REQUIRE(test::is_near(image.at(48, 40), 255, 0, 0, 0));
        REQUIRE(test::is_near(image.at(32, 40), 0, 0, 255, 0));
    }
}

TEST_CASE(gpu_reversed_depth_keeps_the_nearest) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, background);
        const gpu::TextureHandle depth =
            device->create_texture({.width = size, .height = size, .format = gpu::Format::d32});
        REQUIRE(depth.valid());
        const gpu::PipelineHandle pipeline = create_pulled_pipeline(*device, true, true);
        const gpu::BufferHandle near_red = create_vertices(*device, make_triangle(0.0f, 0.3f, 0.8f, 1.0f, 0.0f, 0.0f));
        const gpu::BufferHandle far_green =
            create_vertices(*device, make_triangle(0.0f, 0.9f, 0.2f, 0.0f, 1.0f, 0.0f));
        for (const bool near_first : {true, false}) {
            const Image image = test::capture(*device, target, size, size, [&](gpu::CommandList& list) {
                list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
                list.transition(depth, gpu::TextureUse::undefined, gpu::TextureUse::depth_target);
                list.begin_render_pass({
                    .color = {.texture = target},
                    .depth = {.texture = depth, .store = gpu::StoreOp::discard},
                });
                draw_pulled(list, *device, pipeline, near_first ? near_red : far_green,
                            near_first ? far_green : near_red, 2);
                list.end_render_pass();
            });
            REQUIRE(test::is_near(image.at(32, 50), 255, 0, 0, 0));
            REQUIRE(test::is_near(image.at(14, 50), 0, 255, 0, 0));
            REQUIRE(is_background(image.at(2, 10)));
        }
    }
}

TEST_CASE(gpu_back_faces_are_culled) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, background);
        std::vector<TestVertex> vertices = make_triangle(0.0f, 0.8f, 0.0f, 1.0f, 1.0f, 1.0f);
        std::swap(vertices[1], vertices[2]);
        const gpu::BufferHandle clockwise = create_vertices(*device, vertices);
        for (const bool cull_back : {true, false}) {
            const gpu::PipelineHandle pipeline = create_pulled_pipeline(*device, false, cull_back);
            const Image image = test::capture(*device, target, size, size, [&](gpu::CommandList& list) {
                begin_color_pass(list, target);
                draw_pulled(list, *device, pipeline, clockwise, clockwise, 1);
                list.end_render_pass();
            });
            if (cull_back) {
                REQUIRE(std::all_of(image.pixels.begin(), image.pixels.end(), is_background));
            } else {
                REQUIRE(test::is_near(image.at(32, 40), 255, 255, 255, 0));
            }
        }
    }
}

TEST_CASE(gpu_indexed_draw_stays_in_viewport_and_scissor) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, background);
        const gpu::PipelineHandle pipeline = create_pulled_pipeline(*device, false, true);
        const std::vector<TestVertex> corners = {
            {{-1.0f, -1.0f, 0.0f}, {1.0f, 1.0f, 0.0f}},
            {{1.0f, -1.0f, 0.0f}, {1.0f, 1.0f, 0.0f}},
            {{1.0f, 1.0f, 0.0f}, {1.0f, 1.0f, 0.0f}},
            {{-1.0f, 1.0f, 0.0f}, {1.0f, 1.0f, 0.0f}},
        };
        const gpu::BufferHandle vertices = create_vertices(*device, corners);
        // The first index is skipped, if the start position were ignored the quad would be broken.
        const u32 index_data[] = {99, 0, 1, 2, 0, 2, 3};
        const gpu::BufferHandle indices = test::create_filled_buffer(*device, index_data, sizeof(index_data));
        const Image image = test::capture(*device, target, size, size, [&](gpu::CommandList& list) {
            list.transition(indices, gpu::BufferUse::shader_read, gpu::BufferUse::index_read);
            begin_color_pass(list, target);
            constexpr f32 full = static_cast<f32>(size);
            list.set_viewport({full / 2.0f, 0.0f, full / 2.0f, full});
            list.set_scissor({0, 0, size, size / 2});
            list.set_pipeline(pipeline);
            const PulledPush push{{device->shader_index(vertices), device->shader_index(vertices)}};
            list.set_push_constants(&push, sizeof(push));
            list.set_index_buffer(indices, sizeof(u32));
            list.draw_indexed(6, 1);
            list.end_render_pass();
        });
        for (u32 y = 0; y < size; ++y) {
            for (u32 x = 0; x < size; ++x) {
                const bool inside = x >= size / 2 && y < size / 2;
                REQUIRE(inside ? test::is_near(image.at(x, y), 255, 255, 0, 0) : is_background(image.at(x, y)));
            }
        }
    }
}

TEST_CASE(gpu_resources_destroyed_in_flight_stay_usable_by_that_frame) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::PipelineHandle pipeline = create_pulled_pipeline(*device, false, true);
        const std::vector<TestVertex> green = make_triangle(0.0f, 0.8f, 0.0f, 0.0f, 1.0f, 0.0f);
        const usize bytes = green.size() * sizeof(TestVertex);
        const gpu::BufferHandle readback = device->create_buffer(
            {.bytes = gpu::readback_layout(size, size).bytes, .memory = gpu::BufferMemory::readback});
        REQUIRE(readback.valid());

        std::vector<gpu::BufferHandle> seen;
        bool index_reused = false;
        for (int i = 0; i < 12; ++i) {
            device->begin_frame();
            gpu::CommandList& list = device->begin_commands();
            const gpu::BufferHandle vertices = device->create_buffer({.bytes = bytes});
            const gpu::TextureHandle target = test::create_color_target(*device, size, size, background);
            REQUIRE(vertices.valid());
            for (const gpu::BufferHandle old : seen) {
                REQUIRE(old != vertices);
                index_reused = index_reused || old.index == vertices.index;
            }
            seen.push_back(vertices);

            const gpu::UploadAllocation upload = device->allocate_upload(bytes);
            std::memcpy(upload.data, green.data(), bytes);
            list.copy_buffer(vertices, 0, upload.buffer, upload.offset, bytes);
            list.transition(vertices, gpu::BufferUse::copy_dest, gpu::BufferUse::shader_read);
            begin_color_pass(list, target);
            draw_pulled(list, *device, pipeline, vertices, vertices, 1);
            list.end_render_pass();
            list.transition(target, gpu::TextureUse::color_target, gpu::TextureUse::copy_source);
            if (i != 0) {
                list.transition(readback, gpu::BufferUse::host_read, gpu::BufferUse::copy_dest);
            }
            test::copy_image(list, readback, target);
            device->destroy(vertices);
            device->destroy(target);
            device->end_frame();
        }
        REQUIRE(index_reused);
        device->wait_idle();
        REQUIRE(test::is_near(test::read_image(*device, readback, size, size).at(32, 40), 0, 255, 0, 0));
    }
}

TEST_CASE(gpu_zones_are_measured_two_frames_later) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle target = test::create_color_target(*device, 1024, 1024, background);
        const gpu::PipelineHandle pipeline = create_pulled_pipeline(*device, false, true);
        const gpu::BufferHandle vertices = create_vertices(*device, make_triangle(0.0f, 0.9f, 0.0f, 1.0f, 1.0f, 1.0f));
        device->wait_idle();
        const u64 measured = device->frame() + 1;
        for (int i = 0; i < 3; ++i) {
            device->begin_frame();
            REQUIRE_EQ(device->gpu_timings(measured) != nullptr, i == 2);
            gpu::CommandList& list = device->begin_commands();
            const u32 outer = list.begin_zone("outer");
            const u32 inner = list.begin_zone("inner");
            begin_color_pass(list, target);
            draw_pulled(list, *device, pipeline, vertices, vertices, 100);
            list.end_render_pass();
            list.end_zone(inner);
            list.end_zone(outer);
            device->end_frame();
        }
        const gpu::GpuTimings* const timings = device->gpu_timings(measured);
        REQUIRE(timings != nullptr);
        REQUIRE_EQ(timings->zone_count, 2);
        REQUIRE_EQ(std::string_view(timings->zones[0].name), std::string_view("outer"));
        REQUIRE_EQ(std::string_view(timings->zones[1].name), std::string_view("inner"));
        REQUIRE_GT(timings->zones[1].ns, 0);
        REQUIRE_GE(timings->zones[0].ns, timings->zones[1].ns);
        REQUIRE_GE(timings->total_ns, timings->zones[0].ns);

        device->wait_idle();
        REQUIRE(device->gpu_timings(measured) == nullptr);
        REQUIRE(device->gpu_timings(measured + 1) != nullptr);
        REQUIRE(device->gpu_timings(measured + 2) != nullptr);
    }
}

TEST_CASE(gpu_sixteen_zones_fit_in_a_frame) {
    constexpr const char* names[] = {"0", "1", "2",  "3",  "4",  "5",  "6",  "7",
                                     "8", "9", "10", "11", "12", "13", "14", "15"};
    constexpr u32 count = 16;
    static_assert(std::size(names) == count && count <= gpu::max_gpu_zones);
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle target = test::create_color_target(*device, 1024, 1024, background);
        const gpu::PipelineHandle pipeline = create_pulled_pipeline(*device, false, true);
        const gpu::BufferHandle vertices = create_vertices(*device, make_triangle(0.0f, 0.9f, 0.0f, 1.0f, 1.0f, 1.0f));
        device->begin_frame();
        gpu::CommandList& list = device->begin_commands();
        // Nested: all of them cover the same draw, the outer cannot be shorter than the inner.
        u32 zones[count];
        for (u32 i = 0; i < count; ++i) {
            zones[i] = list.begin_zone(names[i]);
        }
        begin_color_pass(list, target);
        draw_pulled(list, *device, pipeline, vertices, vertices, 100);
        list.end_render_pass();
        for (u32 i = count; i > 0; --i) {
            list.end_zone(zones[i - 1]);
        }
        device->end_frame();
        device->wait_idle();
        const gpu::GpuTimings* const timings = device->gpu_timings(device->frame());
        REQUIRE(timings != nullptr);
        REQUIRE_EQ(timings->zone_count, count);
        u64 outer = timings->total_ns;
        for (u32 i = 0; i < count; ++i) {
            REQUIRE_EQ(std::string_view(timings->zones[i].name), std::string_view(names[i]));
            REQUIRE_LE(timings->zones[i].ns, outer);
            outer = timings->zones[i].ns;
        }
        REQUIRE_GT(outer, 0);
    }
}

TEST_CASE(gpu_frames_do_not_touch_the_heap) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, background);
        const gpu::PipelineHandle pipeline = create_pulled_pipeline(*device, false, true);
        const std::vector<TestVertex> source = make_triangle(0.0f, 0.8f, 0.0f, 1.0f, 1.0f, 1.0f);
        const usize bytes = source.size() * sizeof(TestVertex);
        const gpu::BufferHandle vertices = create_vertices(*device, source);
        const auto run_frames = [&](int count) {
            for (int i = 0; i < count; ++i) {
                device->begin_frame();
                gpu::CommandList& list = device->begin_commands();
                const u32 zone = list.begin_zone("frame");
                const gpu::UploadAllocation upload = device->allocate_upload(bytes);
                std::memcpy(upload.data, source.data(), bytes);
                list.transition(vertices, gpu::BufferUse::shader_read, gpu::BufferUse::copy_dest);
                list.copy_buffer(vertices, 0, upload.buffer, upload.offset, bytes);
                list.transition(vertices, gpu::BufferUse::copy_dest, gpu::BufferUse::shader_read);
                begin_color_pass(list, target);
                draw_pulled(list, *device, pipeline, vertices, vertices, 1);
                list.end_render_pass();
                list.end_zone(zone);
                device->end_frame();
            }
            return true;
        };
        run_frames(60);
        test::require_no_heap([&] { return run_frames(60); });
    }
}

TEST_CASE(gpu_upload_region_serves_many_threads) {
    constexpr u32 thread_count = 8;
    constexpr u32 allocations = 2000;
    constexpr usize capacity = usize{thread_count} * allocations * 64;
    std::vector<u8> memory(capacity);
    gpu::UploadRegion region;
    region.init({{{0, 1}, memory.data()}, {{1, 1}, memory.data()}}, capacity);
    region.begin_frame(1);

    struct Range {
        u64 begin;
        u64 end;
    };
    std::vector<std::vector<Range>> ranges(thread_count);
    std::vector<std::thread> threads;
    for (u32 t = 0; t < thread_count; ++t) {
        threads.emplace_back([&region, &memory, &list = ranges[t], t] {
            for (u32 i = 0; i < allocations; ++i) {
                const usize bytes = 1 + (i * 7 + t) % 48;
                const gpu::UploadAllocation upload = region.allocate(bytes, 16);
                REQUIRE_EQ(upload.offset % 16, 0);
                REQUIRE_EQ(upload.buffer.index, 1);
                REQUIRE(upload.data == memory.data() + upload.offset);
                list.push_back({upload.offset, upload.offset + bytes});
            }
        });
    }
    for (std::thread& thread : threads) {
        thread.join();
    }
    std::vector<Range> all;
    for (const std::vector<Range>& part : ranges) {
        all.insert(all.end(), part.begin(), part.end());
    }
    std::sort(all.begin(), all.end(), [](const Range& a, const Range& b) { return a.begin < b.begin; });
    for (usize i = 1; i < all.size(); ++i) {
        REQUIRE_LE(all[i - 1].end, all[i].begin);
    }

    region.begin_frame(0);
    const gpu::UploadAllocation restarted = region.allocate(1, 16);
    REQUIRE_EQ(restarted.offset, 0);
    REQUIRE_EQ(restarted.buffer.index, 0);
}

CHILD_CASE(gpu_upload_region_overflow) {
    std::vector<u8> memory(1024);
    gpu::UploadRegion region;
    region.init({{{0, 1}, memory.data()}, {{1, 1}, memory.data()}}, memory.size());
    region.begin_frame(0);
    // A request that fits exactly passes.
    REQUIRE_EQ(region.allocate(1000, 16).offset, 0);
    REQUIRE_EQ(region.allocate(16, 16).offset, 1008);
    (void)region.allocate(1, 1);
}

TEST_CASE(gpu_full_upload_region_stops) {
    test::require_child_stops("gpu_upload_region_overflow", "gpu upload region is full");
}

#if defined(WIMBLE_ASSERTS)

static void use_stale_handle(gpu::Api api) {
    gpu::DeviceOwner device;
    REQUIRE(device.init({.api = api}));
    const gpu::BufferHandle old = device->create_buffer({.bytes = 64});
    device->destroy(old);
    device->wait_idle();
    const gpu::BufferHandle reused = device->create_buffer({.bytes = 64});
    REQUIRE_EQ(reused.index, old.index);
    REQUIRE_EQ(device->shader_index(reused), old.index);
    (void)device->shader_index(old);
}

CHILD_CASE(gpu_dx12_stale_handle) {
    use_stale_handle(gpu::Api::dx12);
}

CHILD_CASE(gpu_vulkan_stale_handle) {
    use_stale_handle(gpu::Api::vulkan);
}

TEST_CASE(gpu_stale_handle_stops) {
    test::require_child_stops("gpu_dx12_stale_handle", "stale gpu handle");
    test::require_child_stops("gpu_vulkan_stale_handle", "stale gpu handle");
}

#endif
