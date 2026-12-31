#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

namespace wimble {

enum class PngFormat : u8 { rgb8, rgba8 };

struct PngImage {
    const void* pixels; // top row first
    u32 width;
    u32 height;
    usize row_bytes; // distance between the starts of two rows
    PngFormat format;
};

// The memory write_png will take from scratch, the same as the size of the file. 0 if the image exceeds 2 GB.
[[nodiscard]] usize png_file_bytes(u32 width, u32 height, PngFormat format);

// Writes without compression. The whole file is first built in scratch (a little larger than the pixels), the arena is
// rewound on exit. If memory runs out, the image exceeds 2 GB or the file cannot be written, logs and returns false.
[[nodiscard]] bool write_png(const char* path, const PngImage& image, Arena& scratch);

} // namespace wimble
