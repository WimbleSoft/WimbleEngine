#include "gpu/gpu_support.h"
#include "support/test.h"
#include "viewer/triangle_scene.h"

using namespace wimble;
using test::Image;
using test::Pixel;

TEST_CASE(gpu_triangle_scene_draws_the_expected_pixels) {
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(gpu::DeviceDesc{.api = api});
        constexpr u32 size = 64;
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, {0.0f, 0.0f, 0.0f, 1.0f});
        viewer::TriangleScene scene;
        REQUIRE(scene.init(*device));

        // İlk kare köşeleri de yükler, ikincisi yalnızca çizer.
        for (int turn = 0; turn < 2; ++turn) {
            REQUIRE_EQ(scene.advance(1), 0);
            const Image image = test::capture(*device, target, size, size, [&](gpu::CommandList& list) {
                list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
                REQUIRE_EQ(scene.record(list, target), 0);
            });

            // Köşeler piksel olarak: üst (32; 6,4), sol alt (6,4; 57,6), sağ alt (57,6; 57,6).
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
