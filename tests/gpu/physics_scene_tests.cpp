#include "gpu/gpu_support.h"
#include "memory/no_heap.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "viewer/camera.h"
#include "viewer/physics_scene.h"

#include <cmath>
#include <cstring>
#include <vector>

using namespace wimble;
using test::Image;
using viewer::BoxInstance;
using viewer::PhysicsScene;

namespace {

// In slow builds one ninth of S1: two columns, two rows. The instances are still written by more than one worker.
constexpr u32 pyramids = test::slow_divisor == 1 ? PhysicsScene::pyramid_count : 4;
constexpr u32 pyramid_boxes = pyramids * PhysicsScene::boxes_per_pyramid;

gpu::DeviceDesc device_desc(gpu::Api api, u32 adapter = 0) {
    return {.api = api, .adapter = adapter, .upload_bytes = PhysicsScene::upload_bytes()};
}

void record_scene(gpu::CommandList& list, PhysicsScene& scene, gpu::TextureHandle target) {
    list.transition(target, gpu::TextureUse::undefined, gpu::TextureUse::color_target);
    (void)scene.record(list, target);
}

// Draws the scene and reads one of the instances that go to the graphics card.
BoxInstance draw_and_read(gpu::Device& device, PhysicsScene& scene, gpu::TextureHandle target, u32 box) {
    const gpu::BufferHandle readback =
        device.create_buffer({.bytes = sizeof(BoxInstance), .memory = gpu::BufferMemory::readback});
    REQUIRE(readback.valid());
    device.begin_frame();
    gpu::CommandList& list = device.begin_commands();
    record_scene(list, scene, target);
    const gpu::BufferHandle source = scene.instance_buffer();
    list.transition(source, gpu::BufferUse::shader_read, gpu::BufferUse::copy_source);
    list.copy_buffer(readback, 0, source, box * sizeof(BoxInstance), sizeof(BoxInstance));
    list.transition(source, gpu::BufferUse::copy_source, gpu::BufferUse::shader_read);
    list.transition(readback, gpu::BufferUse::copy_dest, gpu::BufferUse::host_read);
    device.end_frame();
    device.wait_idle();
    BoxInstance instance;
    std::memcpy(&instance, device.readback_data(readback), sizeof(instance));
    device.destroy(readback);
    return instance;
}

Image draw_physics(gpu::Api api, u32 adapter) {
    constexpr u32 width = 640;
    constexpr u32 height = 360;
    const test::GpuScope device(device_desc(api, adapter));
    const gpu::TextureHandle target = test::create_color_target(*device, width, height, PhysicsScene::sky_color);
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    PhysicsScene scene(*jobs, pyramids);
    REQUIRE(scene.init(*device));
    REQUIRE(scene.resize(width, height));
    (void)scene.advance(3, 1.0f);
    return test::capture(*device, target, width, height,
                         [&](gpu::CommandList& list) { record_scene(list, scene, target); });
}

void require_same_on_both_apis(u32 adapter) {
    const Image dx12 = draw_physics(gpu::Api::dx12, adapter);
    const Image vulkan = draw_physics(gpu::Api::vulkan, adapter);
    // Sky at the top, pyramids in the middle, ground at the bottom: two empty images would be the same too.
    constexpr gpu::Color sky = PhysicsScene::sky_color;
    REQUIRE(test::is_near(dx12.at(320, 0), test::srgb_byte(sky.r), test::srgb_byte(sky.g), test::srgb_byte(sky.b), 1));
    REQUIRE_GT(test::largest_difference(dx12.at(320, 0), dx12.at(320, 350)), 20);
    // In the scene with two columns the exact middle of the image falls between the pyramids, then a box of the one at
    // the front right is looked at.
    constexpr u32 box_x = test::slow_divisor == 1 ? 320 : 344;
    constexpr u32 box_y = test::slow_divisor == 1 ? 180 : 186;
    REQUIRE_GT(test::largest_difference(dx12.at(box_x, box_y), dx12.at(320, 350)), 20);
    test::require_similar(dx12, vulkan);
}

} // namespace

TEST_CASE(colliding_boxes_glow) {
    const test::GpuScope device(device_desc(gpu::Api::dx12));
    const gpu::TextureHandle target = test::create_color_target(*device, 64, 64, PhysicsScene::sky_color);
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    PhysicsScene scene(*jobs, pyramids);
    REQUIRE(scene.init(*device));
    REQUIRE(scene.resize(64, 64));
    const auto brightest = [&](u32 count) {
        u32 best = 0;
        for (u32 box = 1; box < count; ++box) {
            best = scene.glow(box) > scene.glow(best) ? box : best;
        }
        return best;
    };
    // In slow builds the thrown boxes are not waited for, the box at the top of the last pyramid hits the ones below.
    constexpr bool waits_for_throw = test::slow_divisor == 1;
    (void)scene.advance(waits_for_throw ? PhysicsScene::throw_step : 10, 1.0f);
    REQUIRE_EQ(draw_and_read(*device, scene, target, 0).color >> 24, 0u);
    REQUIRE_LT(scene.glow(brightest(pyramid_boxes)), 0.01f);

    constexpr u32 boxes = pyramid_boxes + (waits_for_throw ? samples::physics::thrown_box_count : 0);
    if constexpr (!waits_for_throw) {
        scene.world().set_velocity({pyramid_boxes, 1}, {0.0f, -10.0f, 0.0f}, {});
    }
    u32 hit = 0;
    for (u32 i = 0; i < 90 && scene.glow(hit) < 0.5f; ++i) {
        (void)scene.advance(1, 1.0f);
        hit = brightest(boxes);
    }
    const f32 glow = scene.glow(hit);
    REQUIRE_GE(glow, 0.5f);
    const u32 drawn = draw_and_read(*device, scene, target, hit).color >> 24;
    REQUIRE_EQ(drawn, static_cast<u32>(glow * 255.0f + 0.5f));
}

TEST_CASE(interpolation_takes_the_short_way) {
    const f32 half_angle = 0.4f;
    physics::BodyState from{{100'000.0, 2.0, 3.0}, {0.0f, 0.0f, 0.0f, 1.0f}, {}, {}};
    // 0.8 radians around Z, with a quaternion of opposite sign.
    physics::BodyState to{{100'001.0, 4.0, 3.0}, {0.0f, 0.0f, -std::sin(half_angle), -std::cos(half_angle)}, {}, {}};
    const viewer::BodyPlace middle = viewer::interpolate(from, to, 0.5f);
    REQUIRE_EQ(middle.position.x, 100'000.5);
    REQUIRE_EQ(middle.position.y, 3.0);
    REQUIRE_LE(std::abs(std::abs(middle.rotation.z) - std::sin(0.5f * half_angle)), 1e-6f);
    REQUIRE_LE(std::abs(std::abs(middle.rotation.w) - std::cos(0.5f * half_angle)), 1e-6f);
    REQUIRE_GT(middle.rotation.z * middle.rotation.w, 0.0f);

    const viewer::BodyPlace start = viewer::interpolate(from, to, 0.0f);
    REQUIRE_EQ(start.position.x, from.position.x);
    REQUIRE_LE(std::abs(start.rotation.w - 1.0f), 1e-6f);
    const viewer::BodyPlace end = viewer::interpolate(from, to, 1.0f);
    REQUIRE_EQ(end.position.x, to.position.x);
    REQUIRE_LE(std::abs(end.rotation.z - std::sin(half_angle)), 1e-6f);
}

TEST_CASE(interpolation_is_between_steps) {
    constexpr u32 size = 64;
    constexpr u32 top_box = pyramid_boxes - 1;
    constexpr physics::BodyId top{top_box + 1, 1};
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(device_desc(api));
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, PhysicsScene::sky_color);
        test::JobScope jobs(JobSystemDesc{.worker_count = 4});
        PhysicsScene scene(*jobs, pyramids);
        REQUIRE(scene.init(*device));
        REQUIRE(scene.resize(size, size));
        (void)scene.advance(1, 1.0f);
        // The box at the top shoots up and turns, nobody touches it.
        scene.world().set_velocity(top, {6.0f, 6.0f, 0.0f}, {0.0f, 0.0f, 3.0f});
        (void)scene.advance(1, 0.25f);
        const physics::BodyState before = scene.world().previous_state(top);
        const physics::BodyState after = scene.world().state(top);
        REQUIRE_GT(after.position.x - before.position.x, 0.05);

        f32 last_turn = -1.0f;
        for (const f32 alpha : {0.0f, 0.25f, 0.75f, 1.0f}) {
            // Only the ratio changes, without taking a step.
            (void)scene.advance(0, alpha);
            const BoxInstance drawn = draw_and_read(*device, scene, target, top_box);
            const viewer::Camera camera = scene.camera();
            const f64 x = static_cast<f64>(drawn.rows[0][3]) + static_cast<f64>(camera.position.x);
            const f64 y = static_cast<f64>(drawn.rows[1][3]) + static_cast<f64>(camera.position.y);
            const f64 part = static_cast<f64>(alpha);
            REQUIRE_LE(std::abs(x - (before.position.x + (after.position.x - before.position.x) * part)), 1e-4);
            REQUIRE_LE(std::abs(y - (before.position.y + (after.position.y - before.position.y) * part)), 1e-4);
            // The sine of the rotation grows in order too.
            REQUIRE_GT(drawn.rows[1][0], last_turn);
            last_turn = drawn.rows[1][0];
            REQUIRE_EQ(drawn.half_size[0], 0.5f);
        }
        const f32 full_turn = 2.0f * after.rotation.z * after.rotation.w;
        REQUIRE_GT(full_turn, 0.02f);
        REQUIRE_LE(std::abs(last_turn - full_turn), 1e-3f);
    }
}

TEST_CASE(physics_scene_is_the_same_on_both_apis) {
    require_same_on_both_apis(0);
}

TEST_CASE(physics_scene_is_drawn_by_the_second_adapter) {
    if (test::has_second_adapter()) {
        require_same_on_both_apis(1);
    }
}

TEST_CASE(physics_scene_frames_do_not_touch_the_heap) {
    constexpr u32 size = 64;
    // In a fast build the measured frames include the step in which the boxes coming from the side are created.
    constexpr u32 warmup_frames = test::slow_divisor == 1 ? PhysicsScene::throw_step - 10 : 10;
    constexpr u32 measured_frames = test::slow_divisor == 1 ? 20 : 10;
    for (const gpu::Api api : test::gpu_apis) {
        const test::GpuScope device(device_desc(api));
        const gpu::TextureHandle target = test::create_color_target(*device, size, size, PhysicsScene::sky_color);
        test::JobScope jobs(JobSystemDesc{.worker_count = 4});
        PhysicsScene scene(*jobs, pyramids);
        REQUIRE(scene.init(*device));
        REQUIRE(scene.resize(size, size));
        const auto run_frames = [&](u32 count) {
            for (u32 i = 0; i < count; ++i) {
                (void)scene.advance(1, 0.5f);
                device->begin_frame();
                record_scene(device->begin_commands(), scene, target);
                device->end_frame();
            }
            return scene.step_summary().manifolds != 0;
        };
        REQUIRE(run_frames(warmup_frames));
        test::require_no_heap([&] { return run_frames(measured_frames); });
        constexpr u32 expected = test::slow_divisor == 1 ? PhysicsScene::max_box_count : pyramid_boxes;
        REQUIRE_EQ(scene.step_summary().moving_bodies, expected);
    }
}

TEST_CASE(physics_camera_sees_every_pyramid) {
    // The box S1 covers: six columns 12 m apart, six rows 3 m apart.
    for (const f32 aspect : {21.0f / 9.0f, 16.0f / 9.0f, 4.0f / 3.0f, 1.0f, 0.5f}) {
        for (f64 time = 0.0; time < 14'400.0; time += 450.0) {
            const viewer::Camera camera = viewer::physics_camera(time, aspect);
            for (u32 corner = 0; corner < 8; ++corner) {
                const f32 point[4] = {(corner & 1) != 0 ? 35.0f : -35.0f, (corner & 2) != 0 ? 10.0f : 0.0f,
                                      (corner & 4) != 0 ? 8.0f : -8.0f, 1.0f};
                f32 clip[4] = {};
                for (int i = 0; i < 4; ++i) {
                    for (int j = 0; j < 4; ++j) {
                        clip[i] += camera.clip_rows[i][j] * point[j];
                    }
                }
                REQUIRE_GT(clip[3], 1.0f);
                REQUIRE_LT(std::abs(clip[0]), clip[3]);
                REQUIRE_LT(std::abs(clip[1]), clip[3]);
            }
            const viewer::Camera next = viewer::physics_camera(time + 1.0, aspect);
            const f32 moved = std::hypot(next.position.x - camera.position.x, next.position.z - camera.position.z);
            REQUIRE_GT(moved, 0.0f);
            REQUIRE_LT(moved, 0.1f);
        }
    }
}
