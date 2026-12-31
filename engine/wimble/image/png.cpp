#include "wimble/image/png.h"

#include "wimble/core/assert.h"
#include "wimble/core/file.h"
#include "wimble/core/log.h"

#include <cstring>

namespace wimble {

namespace {

constexpr usize max_block_bytes = 65535;
constexpr usize block_header_bytes = 5;
constexpr usize zlib_header_bytes = 2;
constexpr usize adler_bytes = 4;
constexpr usize chunk_overhead = 12; // length, type, CRC
constexpr usize ihdr_bytes = 13;
constexpr usize max_chunk_bytes = 0x7FFFFFFF;
constexpr u8 signature[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};

struct CrcTable {
    u32 entries[256];
};

constexpr CrcTable make_crc_table() {
    CrcTable table{};
    for (u32 i = 0; i < 256; ++i) {
        u32 value = i;
        for (int bit = 0; bit < 8; ++bit) {
            value = (value & 1) != 0 ? 0xEDB88320u ^ (value >> 1) : value >> 1;
        }
        table.entries[i] = value;
    }
    return table;
}

constexpr CrcTable crc_table = make_crc_table();

u32 crc32(const u8* data, usize bytes) {
    u32 crc = 0xFFFFFFFFu;
    for (usize i = 0; i < bytes; ++i) {
        crc = crc_table.entries[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
    }
    return ~crc;
}

struct Adler32 {
    u32 a = 1;
    u32 b = 0;

    void add(const u8* data, usize bytes) {
        while (bytes != 0) {
            // The longest piece that fits in 32 bits without taking the modulus.
            const usize part = bytes < 5552 ? bytes : 5552;
            for (usize i = 0; i < part; ++i) {
                a += data[i];
                b += a;
            }
            a %= 65521;
            b %= 65521;
            data += part;
            bytes -= part;
        }
    }

    [[nodiscard]] u32 value() const { return (b << 16) | a; }
};

u8* put_u32(u8* out, u32 value) {
    out[0] = static_cast<u8>(value >> 24);
    out[1] = static_cast<u8>(value >> 16);
    out[2] = static_cast<u8>(value >> 8);
    out[3] = static_cast<u8>(value);
    return out + 4;
}

// The returned address is the chunk's data.
u8* begin_chunk(u8* out, const char* type, usize bytes) {
    out = put_u32(out, static_cast<u32>(bytes));
    std::memcpy(out, type, 4);
    return out + 4;
}

// The CRC covers the type field too.
u8* end_chunk(u8* data, usize bytes) {
    return put_u32(data + bytes, crc32(data - 4, bytes + 4));
}

// Splits the bytes into uncompressed deflate blocks. The total length is known up front.
struct StoredWriter {
    u8* out;
    usize total_left;
    usize block_left = 0;
    Adler32 adler;

    void add(const u8* data, usize bytes) {
        adler.add(data, bytes);
        while (bytes != 0) {
            if (block_left == 0) {
                begin_block();
            }
            const usize part = bytes < block_left ? bytes : block_left;
            std::memcpy(out, data, part);
            out += part;
            data += part;
            bytes -= part;
            block_left -= part;
            total_left -= part;
        }
    }

    void begin_block() {
        block_left = total_left < max_block_bytes ? total_left : max_block_bytes;
        const u32 length = static_cast<u32>(block_left);
        out[0] = static_cast<u8>(block_left == total_left ? 1 : 0); // last block
        out[1] = static_cast<u8>(length);
        out[2] = static_cast<u8>(length >> 8);
        out[3] = static_cast<u8>(~length);
        out[4] = static_cast<u8>(~length >> 8);
        out += block_header_bytes;
    }
};

usize pixel_bytes(PngFormat format) {
    return format == PngFormat::rgba8 ? 4 : 3;
}

// The pixels together with the filter bytes.
usize raw_size(u32 width, u32 height, PngFormat format) {
    return (1 + usize{width} * pixel_bytes(format)) * height;
}

usize idat_size(usize raw_bytes) {
    const usize block_count = (raw_bytes + max_block_bytes - 1) / max_block_bytes;
    return zlib_header_bytes + raw_bytes + block_count * block_header_bytes + adler_bytes;
}

} // namespace

usize png_file_bytes(u32 width, u32 height, PngFormat format) {
    WIMBLE_ASSERT(width != 0 && height != 0);
    if (1 + usize{width} * pixel_bytes(format) > max_chunk_bytes / height) {
        return 0;
    }
    const usize idat_bytes = idat_size(raw_size(width, height, format));
    return idat_bytes > max_chunk_bytes ? 0 : sizeof(signature) + 3 * chunk_overhead + ihdr_bytes + idat_bytes;
}

bool write_png(const char* path, const PngImage& image, Arena& scratch) {
    const bool has_alpha = image.format == PngFormat::rgba8;
    const usize pixel_row_bytes = image.width * pixel_bytes(image.format);
    WIMBLE_ASSERT(image.row_bytes >= pixel_row_bytes);

    const usize file_bytes = png_file_bytes(image.width, image.height, image.format);
    if (file_bytes == 0) {
        log_error("png: %ux%u is too large", image.width, image.height);
        return false;
    }
    const usize raw_bytes = raw_size(image.width, image.height, image.format);
    const usize idat_bytes = idat_size(raw_bytes);

    const ArenaMark mark = scratch.mark();
    u8* const file = scratch.alloc_array<u8>(file_bytes);
    if (file == nullptr) {
        log_error("png: scratch arena has no room for %zu bytes", file_bytes);
        return false;
    }

    std::memcpy(file, signature, sizeof(signature));
    u8* const ihdr = begin_chunk(file + sizeof(signature), "IHDR", ihdr_bytes);
    put_u32(ihdr, image.width);
    put_u32(ihdr + 4, image.height);
    ihdr[8] = 8;                                 // bits per channel
    ihdr[9] = static_cast<u8>(has_alpha ? 6 : 2); // color type
    ihdr[10] = 0;                                // deflate
    ihdr[11] = 0;                                // filter per row
    ihdr[12] = 0;                                // not interlaced

    u8* const idat = begin_chunk(end_chunk(ihdr, ihdr_bytes), "IDAT", idat_bytes);
    idat[0] = 0x78;
    idat[1] = 0x01;
    StoredWriter writer{.out = idat + zlib_header_bytes, .total_left = raw_bytes};
    const u8* row = static_cast<const u8*>(image.pixels);
    for (u32 y = 0; y < image.height; ++y) {
        const u8 no_filter = 0;
        writer.add(&no_filter, 1);
        writer.add(row, pixel_row_bytes);
        row += image.row_bytes;
    }
    put_u32(writer.out, writer.adler.value());

    u8* const iend = begin_chunk(end_chunk(idat, idat_bytes), "IEND", 0);
    const u8* const end = end_chunk(iend, 0);
    WIMBLE_ASSERT(end == file + file_bytes);

    const bool written = write_file(path, file, file_bytes);
    scratch.rewind(mark);
    if (!written) {
        log_error("png: cannot write %s", path);
    }
    return written;
}

} // namespace wimble
