#include "gpu/gpu_support.h"
#include "support/test.h"
#include "viewer/triangle_scene.h"

using namespace wimble;
using test::Image;
using test::Pixel;

namespace {

Image draw_triangle_scene(gpu::Api api, u32 adapter, u32 width, u32 height) {
    const test::GpuScope device(gpu::DeviceDesc{.api = api, .adapter = adapter});
    const gpu::TextureHandle target = test::create_color_target(*device, width, height, {0.02f, 0.03f, 0.05f, 1.0f});
    viewer::TriangleScene scene;
    REQUIRE(scene.init(*device));
    return test::capture(*device, target, width, height, [&](gpu::CommandList& list) {
        list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
        REQUIRE_EQ(scene.record(list, target), 0);
    });
}

void require_same_on_both_apis(u32 adapter) {
    const Image dx12 = draw_triangle_scene(gpu::Api::dx12, adapter, 1280, 720);
    const Image vulkan = draw_triangle_scene(gpu::Api::vulkan, adapter, 1280, 720);
    // Two empty images would be the same too.
    REQUIRE_GT(test::largest_difference(dx12.at(640, 450), dx12.at(0, 0)), 50);
    test::require_similar(dx12, vulkan);
}

void require_expected_pixels(u32 adapter) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api, .adapter = adapter});
        constexpr u32 size = 64;
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, {0.0f, 0.0f, 0.0f, 1.0f});
        viewer::TriangleScene scene;
        REQUIRE(scene.init(*device));

        // The first frame also uploads the vertices, the second only draws.
        for (int turn = 0; turn < 2; ++turn) {
            REQUIRE_EQ(scene.advance(1, 1.0f), 0);
            const Image image = test::capture(*device, target, size, size, [&](gpu::CommandList& list) {
                list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
                REQUIRE_EQ(scene.record(list, target), 0);
            });

            // The vertices in pixels: top (32, 6.4), bottom left (6.4, 57.6), bottom right (57.6, 57.6).
            const Pixel top = image.at(32, 9);
            REQUIRE(top.r > 200 && top.g < 100 && top.b < 100);
            const Pixel left = image.at(8, 56);
            REQUIRE(left.g > 200 && left.r < 100 && left.b < 100);
            const Pixel right = image.at(55, 56);
            REQUIRE(right.b > 200 && right.r < 100 && right.g < 100);
            const int third = test::srgb_byte(1.0 / 3.0);
            REQUIRE(test::is_near(image.at(32, 40), third, third, third, 6));

            const u32 outside[][2] = {{0, 0}, {63, 0}, {0, 63}, {63, 63}, {32, 4}, {32, 60}, {4, 56}, {59, 56},
                                      {8, 30}, {55, 30}};
            for (const auto& [x, y] : outside) {
                REQUIRE(test::is_near(image.at(x, y), 0, 0, 0, 0));
            }
        }
    }
}

} // namespace

TEST_CASE(gpu_triangle_scene_is_the_same_on_both_apis) {
    require_same_on_both_apis(0);
}

TEST_CASE(gpu_triangle_scene_draws_the_expected_pixels) {
    require_expected_pixels(0);
}

TEST_CASE(gpu_triangle_scene_is_drawn_by_the_second_adapter) {
    if (test::has_second_adapter()) {
        require_same_on_both_apis(1);
        require_expected_pixels(1);
    }
}
