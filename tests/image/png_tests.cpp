#include "support/test.h"
#include "wimble/image/png.h"
#include "wimble/memory/arena.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

using namespace wimble;

namespace {

using Bytes = std::vector<u8>;

std::string temporary_path() {
    char path[L_tmpnam];
    REQUIRE(std::tmpnam(path) != nullptr);
    return path;
}

Bytes read_and_remove(const std::string& path) {
    std::FILE* const file = std::fopen(path.c_str(), "rb");
    REQUIRE(file != nullptr);
    Bytes bytes;
    u8 buffer[4096];
    for (usize count = std::fread(buffer, 1, sizeof(buffer), file); count != 0;
         count = std::fread(buffer, 1, sizeof(buffer), file)) {
        bytes.insert(bytes.end(), buffer, buffer + count);
    }
    std::fclose(file);
    std::remove(path.c_str());
    return bytes;
}

Bytes write_and_read(const PngImage& image) {
    Arena scratch;
    REQUIRE(scratch.init({.tag = MemoryTag::tests, .reserve_bytes = 16 * mib}));
    const std::string path = temporary_path();
    REQUIRE(write_png(path.c_str(), image, scratch));
    REQUIRE_EQ(scratch.used(), 0);
    return read_and_remove(path);
}

// The bit by bit form from the definition, independent of the engine's table-based computation.
u32 slow_crc32(const u8* data, usize bytes) {
    u32 crc = 0xFFFFFFFFu;
    for (usize i = 0; i < bytes; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1) != 0 ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
        }
    }
    return ~crc;
}

u32 slow_adler32(const u8* data, usize bytes) {
    u32 a = 1;
    u32 b = 0;
    for (usize i = 0; i < bytes; ++i) {
        a = (a + data[i]) % 65521;
        b = (b + a) % 65521;
    }
    return b * 65536 + a;
}

u32 read_u32(const Bytes& bytes, usize at) {
    REQUIRE_LE(at + 4, bytes.size());
    return (u32{bytes[at]} << 24) | (u32{bytes[at + 1]} << 16) | (u32{bytes[at + 2]} << 8) | u32{bytes[at + 3]};
}

struct Decoded {
    u32 width = 0;
    u32 height = 0;
    u32 channels = 0;
    usize block_count = 0;
    Bytes pixels; // the rows are contiguous
};

// Reads only uncompressed blocks and unfiltered rows.
Decoded decode(const Bytes& file) {
    Decoded result;
    Bytes zlib;
    usize at = 8;
    for (bool ended = false; !ended;) {
        const usize length = read_u32(file, at);
        REQUIRE_LE(at + 12 + length, file.size());
        const std::string type(reinterpret_cast<const char*>(file.data()) + at + 4, 4);
        const usize data = at + 8;
        REQUIRE_EQ(read_u32(file, data + length), slow_crc32(file.data() + at + 4, length + 4));
        if (type == "IHDR") {
            REQUIRE_EQ(length, 13);
            result.width = read_u32(file, data);
            result.height = read_u32(file, data + 4);
            REQUIRE_EQ(file[data + 8], 8);
            REQUIRE(file[data + 9] == 2 || file[data + 9] == 6);
            result.channels = file[data + 9] == 6 ? 4 : 3;
        } else if (type == "IDAT") {
            zlib.insert(zlib.end(), file.data() + data, file.data() + data + length);
        } else {
            REQUIRE_EQ(type, "IEND");
            ended = true;
        }
        at = data + length + 4;
    }
    REQUIRE_EQ(at, file.size());

    Bytes raw;
    usize in = 2;
    for (bool last = false; !last;) {
        REQUIRE_LE(in + 5, zlib.size());
        REQUIRE_LE(zlib[in], 1); // block type 0
        last = zlib[in] == 1;
        const u32 length = zlib[in + 1] + zlib[in + 2] * 256u;
        const u32 inverse = zlib[in + 3] + zlib[in + 4] * 256u;
        REQUIRE_EQ(length + inverse, 65535);
        REQUIRE_LE(in + 5 + length, zlib.size());
        raw.insert(raw.end(), zlib.data() + in + 5, zlib.data() + in + 5 + length);
        in += 5 + usize{length};
        ++result.block_count;
    }
    REQUIRE_EQ(in + 4, zlib.size());
    REQUIRE_EQ(read_u32(zlib, in), slow_adler32(raw.data(), raw.size()));

    const usize row_bytes = usize{result.width} * result.channels;
    REQUIRE_EQ(raw.size(), (row_bytes + 1) * result.height);
    for (u32 y = 0; y < result.height; ++y) {
        const u8* const row = raw.data() + y * (row_bytes + 1);
        REQUIRE_EQ(row[0], 0);
        result.pixels.insert(result.pixels.end(), row + 1, row + 1 + row_bytes);
    }
    return result;
}

// The padding at the end of a row is 0xEE, if it leaks into the file the pixels shift.
void require_round_trip(u32 width, u32 height, PngFormat format, usize padding, usize block_count) {
    const u32 channels = format == PngFormat::rgba8 ? 4 : 3;
    const usize pixel_bytes = usize{width} * channels;
    const usize row_bytes = pixel_bytes + padding;
    Bytes source(row_bytes * height, 0xEE);
    Bytes expected;
    for (u32 y = 0; y < height; ++y) {
        for (usize x = 0; x < pixel_bytes; ++x) {
            const u8 value = static_cast<u8>((x * 7 + usize{y} * 31) % 251);
            source[y * row_bytes + x] = value;
            expected.push_back(value);
        }
    }
    const Decoded decoded = decode(write_and_read(
        {.pixels = source.data(), .width = width, .height = height, .row_bytes = row_bytes, .format = format}));
    REQUIRE_EQ(decoded.width, width);
    REQUIRE_EQ(decoded.height, height);
    REQUIRE_EQ(decoded.channels, channels);
    REQUIRE_EQ(decoded.block_count, block_count);
    REQUIRE(decoded.pixels == expected);
}

} // namespace

TEST_CASE(png_test_checksums_match_published_values) {
    constexpr std::string_view digits = "123456789";
    constexpr std::string_view name = "Wikipedia";
    REQUIRE_EQ(slow_crc32(reinterpret_cast<const u8*>(digits.data()), digits.size()), 0xCBF43926u);
    REQUIRE_EQ(slow_adler32(reinterpret_cast<const u8*>(name.data()), name.size()), 0x11E60398u);
}

TEST_CASE(png_red_pixel_has_known_bytes) {
    const u8 red[] = {0xFF, 0x00, 0x00};
    const Bytes file =
        write_and_read({.pixels = red, .width = 1, .height = 1, .row_bytes = 3, .format = PngFormat::rgb8});
    const u8 head[] = {
        0x89, 'P',  'N',  'G',  0x0D, 0x0A, 0x1A, 0x0A,                         // signature
        0x00, 0x00, 0x00, 0x0D, 'I',  'H',  'D',  'R',                          //
        0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x08, 0x02, 0x00, 0x00, 0x00, // 1x1, 8 bit RGB
        0x90, 0x77, 0x53, 0xDE,                                                 // CRC
        0x00, 0x00, 0x00, 0x0F, 'I',  'D',  'A',  'T',                          //
        0x78, 0x01,                                                             // zlib
        0x01, 0x04, 0x00, 0xFB, 0xFF,                                           // last block, 4 bytes
        0x00, 0xFF, 0x00, 0x00,                                                 // filter, pixels
        0x03, 0x01, 0x01, 0x00,                                                 // Adler
    };
    const u8 tail[] = {0x00, 0x00, 0x00, 0x00, 'I', 'E', 'N', 'D', 0xAE, 0x42, 0x60, 0x82};
    REQUIRE_EQ(file.size(), sizeof(head) + 4 + sizeof(tail));
    REQUIRE(std::memcmp(file.data(), head, sizeof(head)) == 0);
    REQUIRE_EQ(read_u32(file, sizeof(head)), slow_crc32(file.data() + 37, 4 + 15));
    REQUIRE(std::memcmp(file.data() + sizeof(head) + 4, tail, sizeof(tail)) == 0);
}

TEST_CASE(png_rgba_header_has_known_crc) {
    const u8 pixel[] = {1, 2, 3, 4};
    const Bytes file =
        write_and_read({.pixels = pixel, .width = 1, .height = 1, .row_bytes = 4, .format = PngFormat::rgba8});
    REQUIRE_EQ(file[25], 6);
    REQUIRE_EQ(read_u32(file, 29), 0x1F15C489u);
}

TEST_CASE(png_pixels_survive_with_row_padding) {
    require_round_trip(5, 3, PngFormat::rgb8, 0, 1);
    require_round_trip(5, 3, PngFormat::rgb8, 7, 1);
    require_round_trip(5, 3, PngFormat::rgba8, 236, 1);
}

TEST_CASE(png_splits_data_into_blocks) {
    // A row is 4369 bytes with the filter byte: 15 rows make exactly one block.
    require_round_trip(1456, 15, PngFormat::rgb8, 0, 1);
    require_round_trip(1456, 16, PngFormat::rgb8, 0, 2);
    require_round_trip(1456, 30, PngFormat::rgb8, 0, 2);
    // A single row spreads over several blocks.
    require_round_trip(40'000, 2, PngFormat::rgba8, 64, 5);
}

TEST_CASE(png_fails_cleanly) {
    const Bytes pixels(64 * 64 * 4, 0x80);
    const PngImage image{
        .pixels = pixels.data(), .width = 64, .height = 64, .row_bytes = 64 * 4, .format = PngFormat::rgba8};
    const std::string path = temporary_path();

    Arena small;
    REQUIRE(small.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * kib}));
    REQUIRE(small.alloc(60 * kib) != nullptr);
    const usize used = small.used();
    REQUIRE(!write_png(path.c_str(), image, small));
    REQUIRE_EQ(small.used(), used);

    // Inside a folder that does not exist.
    Arena scratch;
    REQUIRE(scratch.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    REQUIRE(!write_png((path + "/image.png").c_str(), image, scratch));
    REQUIRE_EQ(scratch.used(), 0);
}

TEST_CASE(png_file_size_is_known_in_advance) {
    const Bytes pixels(1456 * 16 * 4, 0x80);
    for (const u32 height : {1u, 16u}) {
        const Bytes file = write_and_read({.pixels = pixels.data(),
                                           .width = 1456,
                                           .height = height,
                                           .row_bytes = 1456 * 4,
                                           .format = PngFormat::rgba8});
        REQUIRE_EQ(png_file_bytes(1456, height, PngFormat::rgba8), file.size());
    }
    REQUIRE_EQ(png_file_bytes(40'000, 40'000, PngFormat::rgba8), 0);
}

CHILD_CASE(png_too_large) {
    const u8 pixel[4] = {};
    Arena scratch;
    REQUIRE(scratch.init({.tag = MemoryTag::tests, .reserve_bytes = mib}));
    // Rejected without looking at the pixels.
    REQUIRE(!write_png(temporary_path().c_str(),
                       {.pixels = pixel,
                        .width = 40'000,
                        .height = 40'000,
                        .row_bytes = 160'000,
                        .format = PngFormat::rgba8},
                       scratch));
}

TEST_CASE(png_too_large_is_refused_by_its_size) {
    // A narrow arena would reject it too, only the message tells the reason apart.
    const test::ChildResult result = test::run_child("png_too_large");
    REQUIRE_EQ(result.exit_code, 0);
    REQUIRE(result.error.find("40000x40000 is too large") != std::string::npos);
}
