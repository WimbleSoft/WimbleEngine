#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

namespace wimble {

enum class PngFormat : u8 { rgb8, rgba8 };

struct PngImage {
    const void* pixels; // üst satır önce
    u32 width;
    u32 height;
    usize row_bytes; // iki satırın başı arasındaki uzaklık
    PngFormat format;
};

// write_png'nin scratch'ten alacağı bellek, dosyanın boyutuyla aynı. Görüntü 2 GB'ı aşarsa 0.
[[nodiscard]] usize png_file_bytes(u32 width, u32 height, PngFormat format);

// Sıkıştırmadan yazar. Dosyanın tamamı önce scratch'te kurulur (piksellerden biraz büyük), arena çıkışta geri sarılır.
// Bellek yetmezse, görüntü 2 GB'ı aşarsa ya da dosya yazılamazsa log yazar ve false döner.
[[nodiscard]] bool write_png(const char* path, const PngImage& image, Arena& scratch);

} // namespace wimble
