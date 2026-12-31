#include "gpu/gpu_support.h"
#include "support/test.h"
#include "wimble/window/window.h"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

using namespace wimble;

namespace {

void present_frames(gpu::Device& device, gpu::TextureHandle target, int count) {
    for (int i = 0; i < count; ++i) {
        device.begin_frame();
        gpu::CommandList& list = device.begin_commands();
        list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
        list.begin_render_pass({.color = {.texture = target}});
        list.end_render_pass();
        list.transition(target, gpu::TextureUse::color_target, gpu::TextureUse::copy_source);
        list.copy_to_window(target);
        device.end_frame();
    }
}

} // namespace

TEST_CASE(gpu_hidden_window_is_presented_and_resized) {
    enable_dpi_awareness();
    for (const gpu::Api api : test::gpu_apis) {
        for (const bool vsync : {true, false}) {
            Window window;
            REQUIRE(window.open({.title = "wimble test", .size = {320, 200}, .visible = false}));
            const WindowSize small_size = window.size();
            const test::GpuScope device(gpu::DeviceDesc{
                .api = api,
                .window = window.native_handle(),
                .window_width = small_size.width,
                .window_height = small_size.height,
                .vsync = vsync,
            });
            const gpu::TextureHandle first =
                test::create_color_target(*device, small_size.width, small_size.height, {0.2f, 0.4f, 0.6f, 1.0f});
            present_frames(*device, first, 5);
            const u64 presented_small = device->presented_frames();
            REQUIRE_GT(presented_small, 0);

            REQUIRE(SetWindowPos(static_cast<HWND>(window.native_handle()), nullptr, 0, 0, 700, 500,
                                 SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE) != 0);
            REQUIRE(window.poll_events().resized);
            const WindowSize large_size = window.size();
            REQUIRE_GT(large_size.width, small_size.width);
            // The old target is released while the last frames are on the GPU.
            device->destroy(first);
            device->resize_window(large_size.width, large_size.height);
            const gpu::TextureHandle second =
                test::create_color_target(*device, large_size.width, large_size.height, {0.6f, 0.4f, 0.2f, 1.0f});
            present_frames(*device, second, 5);
            REQUIRE_GT(device->presented_frames(), presented_small);
        }
    }
}
