#pragma once

#include "support/test.h"
#include "wimble/gpu/device.h"

#include <cstdio>
#include <vector>

namespace wimble::test {

// Bütün GPU testleri bu listede döner.
inline constexpr gpu::Api gpu_apis[] = {gpu::Api::dx12, gpu::Api::vulkan};

// Test boyunca açık bir aygıt. Çıkışta doğrulama katmanının sustuğunu da denetler.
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

// Makinede ikinci kart varsa iki API'nin de onu açtığını adından denetler. Yoksa testin atlandığını yazar.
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
    std::vector<Pixel> pixels; // üst satır önce

    [[nodiscard]] Pixel at(u32 x, u32 y) const { return pixels[usize{y} * width + x]; }
};

// test_pulled.vs.hlsl'in köşesi.
struct TestVertex {
    f32 position[3];
    f32 color[3];
};

[[nodiscard]] gpu::TextureHandle create_color_target(gpu::Device& device, u32 width, u32 height,
                                                     gpu::Color clear_color = {});
// Kendi karesinde GPU belleğine kopyalar ve shader_read kullanımında bırakır.
[[nodiscard]] gpu::BufferHandle create_filled_buffer(gpu::Device& device, const void* data, usize bytes);

// copy_source kullanımındaki hedefi boş bir buffer'a kopyalar. Kare bitince read_image ile okunur.
void copy_image(gpu::CommandList& list, gpu::BufferHandle readback, gpu::TextureHandle target);
[[nodiscard]] Image read_image(gpu::Device& device, gpu::BufferHandle readback, u32 width, u32 height);

// record hedefi color_target kullanımında bırakır, dönüşte hedef copy_source'tadır.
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

// Doğrusal değerin sRGB baytı.
[[nodiscard]] int srgb_byte(f64 linear);
[[nodiscard]] bool is_near(Pixel pixel, int r, int g, int b, int tolerance);
// Kanal farklarının en büyüğü.
[[nodiscard]] int largest_difference(Pixel a, Pixel b);
// Sözleşme: piksellerin en az %99,9'unda kanal farkı en çok 2.
void require_similar(const Image& a, const Image& b);

} // namespace wimble::test
