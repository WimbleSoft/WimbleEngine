#include "wimble/core/file.h"

#include <cstdio>

namespace wimble {

bool write_file(const char* path, const void* data, usize bytes) {
    std::FILE* const file = std::fopen(path, "wb");
    if (file == nullptr) {
        return false;
    }
    const bool written = std::fwrite(data, 1, bytes, file) == bytes;
    // Tamponda kalan son parça kapanışta yazılır, onun hatası da sayılır.
    return std::fclose(file) == 0 && written;
}

} // namespace wimble
