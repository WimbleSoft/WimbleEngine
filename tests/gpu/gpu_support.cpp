#include "gpu/gpu_support.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace wimble::test {

gpu::TextureHandle create_color_target(gpu::Device& device, u32 width, u32 height, gpu::Color clear_color) {
    const gpu::TextureHandle target = device.create_texture(
        {.width = width, .height = height, .format = gpu::Format::rgba8_srgb, .clear_color = clear_color});
    REQUIRE(target.valid());
    return target;
}

gpu::BufferHandle create_filled_buffer(gpu::Device& device, const void* data, usize bytes) {
    const gpu::BufferHandle buffer = device.create_buffer({.bytes = bytes});
    REQUIRE(buffer.valid());
    device.begin_frame();
    gpu::CommandList& list = device.begin_commands();
    const gpu::UploadAllocation upload = device.allocate_upload(bytes);
    std::memcpy(upload.data, data, bytes);
    list.copy_buffer(buffer, 0, upload.buffer, upload.offset, bytes);
    list.transition(buffer, gpu::BufferUse::copy_dest, gpu::BufferUse::shader_read);
    device.end_frame();
    return buffer;
}

void copy_image(gpu::CommandList& list, gpu::BufferHandle readback, gpu::TextureHandle target) {
    list.copy_texture_to_buffer(readback, target);
    list.transition(readback, gpu::BufferUse::copy_dest, gpu::BufferUse::host_read);
}

Image read_image(gpu::Device& device, gpu::BufferHandle readback, u32 width, u32 height) {
    const u8* const bytes = static_cast<const u8*>(device.readback_data(readback));
    const usize row_bytes = gpu::readback_layout(width, height).row_bytes;
    Image image{width, height, std::vector<Pixel>(usize{width} * height)};
    for (usize y = 0; y < height; ++y) {
        std::memcpy(image.pixels.data() + y * width, bytes + y * row_bytes, width * sizeof(Pixel));
    }
    return image;
}

int srgb_byte(f64 linear) {
    const f64 encoded = linear <= 0.0031308 ? linear * 12.92 : 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
    return static_cast<int>(std::lround(encoded * 255.0));
}

bool is_near(Pixel pixel, int r, int g, int b, int tolerance) {
    return std::abs(pixel.r - r) <= tolerance && std::abs(pixel.g - g) <= tolerance &&
           std::abs(pixel.b - b) <= tolerance && pixel.a == 255;
}

int largest_difference(Pixel a, Pixel b) {
    return std::max({std::abs(a.r - b.r), std::abs(a.g - b.g), std::abs(a.b - b.b), std::abs(a.a - b.a)});
}

void require_similar(const Image& a, const Image& b) {
    REQUIRE_EQ(a.pixels.size(), b.pixels.size());
    usize different = 0;
    for (usize i = 0; i < a.pixels.size(); ++i) {
        different += largest_difference(a.pixels[i], b.pixels[i]) > 2 ? 1 : 0;
    }
    REQUIRE_LE(different * 1000, a.pixels.size());
}

} // namespace wimble::test
