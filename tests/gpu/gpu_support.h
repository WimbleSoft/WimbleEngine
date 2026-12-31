#pragma once

#include "support/test.h"
#include "wimble/gpu/device.h"

#include <cstdio>
#include <vector>

namespace wimble::test {

// All GPU tests loop over this list.
inline constexpr gpu::Api gpu_apis[] = {gpu::Api::dx12, gpu::Api::vulkan};

// A device open for the whole test. On exit it also checks that the validation layer stayed silent.
class GpuScope {
public:
    explicit GpuScope(const gpu::DeviceDesc& desc) {
        REQUIRE(owner_.init(desc));
#if defined(WIMBLE_ASSERTS)
        REQUIRE(owner_->validation_enabled());
#endif
    }
    ~GpuScope() {
        owner_->wait_idle();
        if (owner_->validation_enabled()) {
            REQUIRE_EQ(owner_->validation_message_count(), 0);
        } else {
            std::printf("       skipped: no validation layer in this build, gpu messages are not checked\n");
        }
    }
    GpuScope(const GpuScope&) = delete;
    GpuScope& operator=(const GpuScope&) = delete;

    gpu::Device& operator*() const { return *owner_; }
    gpu::Device* operator->() const { return &*owner_; }

private:
    gpu::DeviceOwner owner_;
};

// If the machine has a second card, checks by its name that both APIs open it. If not, prints that the test was
// skipped.
[[nodiscard]] bool has_second_adapter();

struct Pixel {
    u8 r;
    u8 g;
    u8 b;
    u8 a;
};

struct Image {
    u32 width;
    u32 height;
    std::vector<Pixel> pixels; // top row first

    [[nodiscard]] Pixel at(u32 x, u32 y) const { return pixels[usize{y} * width + x]; }
};

// The vertex of test_pulled.vs.hlsl.
struct TestVertex {
    f32 position[3];
    f32 color[3];
};

[[nodiscard]] gpu::TextureHandle create_color_target(gpu::Device& device, u32 width, u32 height,
                                                     gpu::Color clear_color = {});
// Copies to GPU memory in its own frame and leaves it in shader_read use.
[[nodiscard]] gpu::BufferHandle create_filled_buffer(gpu::Device& device, const void* data, usize bytes);

// Copies a target in copy_source use to an empty buffer. When the frame is done it is read with read_image.
void copy_image(gpu::CommandList& list, gpu::BufferHandle readback, gpu::TextureHandle target);
[[nodiscard]] Image read_image(gpu::Device& device, gpu::BufferHandle readback, u32 width, u32 height);

// record leaves the target in color_target use, on return the target is in copy_source.
template <class Record>
[[nodiscard]] Image capture(gpu::Device& device, gpu::TextureHandle target, u32 width, u32 height,
                            const Record& record) {
    const usize readback_bytes = gpu::readback_layout(width, height).bytes;
    const gpu::BufferHandle readback =
        device.create_buffer({.bytes = readback_bytes, .memory = gpu::BufferMemory::readback});
    REQUIRE(readback.valid());
    device.begin_frame();
    gpu::CommandList& list = device.begin_commands();
    record(list);
    list.transition(target, gpu::TextureUse::color_target, gpu::TextureUse::copy_source);
    copy_image(list, readback, target);
    device.end_frame();
    device.wait_idle();
    const Image image = read_image(device, readback, width, height);
    device.destroy(readback);
    return image;
}

// The sRGB byte of a linear value.
[[nodiscard]] int srgb_byte(f64 linear);
[[nodiscard]] bool is_near(Pixel pixel, int r, int g, int b, int tolerance);
// The largest of the channel differences.
[[nodiscard]] int largest_difference(Pixel a, Pixel b);
// The contract: in at least 99.9% of the pixels the channel difference is at most 2.
void require_similar(const Image& a, const Image& b);

} // namespace wimble::test
