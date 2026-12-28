#include "wimble/physics/sort.h"

#include <cstring>

namespace wimble::physics {

namespace {

constexpr u32 key_bytes = 8;

void insertion_sort(u64* keys, u32 count, u32 shift) {
    for (u32 i = 1; i < count; ++i) {
        const u64 key = keys[i];
        u32 slot = i;
        while (slot > 0 && (keys[slot - 1] >> shift) > (key >> shift)) {
            keys[slot] = keys[slot - 1];
            --slot;
        }
        keys[slot] = key;
    }
}

} // namespace

void sort_keys(u64* keys, u64* scratch, u32 count, u32 first_byte) {
    if (count <= 32) {
        insertion_sort(keys, count, first_byte * 8);
        return;
    }

    u32 counts[key_bytes][256] = {};
    for (u32 i = 0; i < count; ++i) {
        for (u32 byte = first_byte; byte < key_bytes; ++byte) {
            ++counts[byte][(keys[i] >> (byte * 8)) & 0xFF];
        }
    }

    u64* source = keys;
    u64* target = scratch;
    for (u32 byte = first_byte; byte < key_bytes; ++byte) {
        const u32 shift = byte * 8;
        u32(&buckets)[256] = counts[byte];
        if (buckets[(source[0] >> shift) & 0xFF] == count) {
            continue; // bu bayt bütün anahtarlarda aynı
        }
        u32 next = 0;
        for (u32& bucket : buckets) {
            const u32 size = bucket;
            bucket = next;
            next += size;
        }
        for (u32 i = 0; i < count; ++i) {
            const u64 key = source[i];
            target[buckets[(key >> shift) & 0xFF]++] = key;
        }
        u64* const kept = source;
        source = target;
        target = kept;
    }
    if (source != keys) {
        std::memcpy(keys, source, count * sizeof(u64));
    }
}

} // namespace wimble::physics
