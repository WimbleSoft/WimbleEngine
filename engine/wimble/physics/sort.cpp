#include "wimble/physics/sort.h"

#include "wimble/core/assert.h"

#include <cstring>

namespace wimble::physics {

namespace {

constexpr u32 key_bytes = 8;
// Sorting one part takes about 10 us: large next to a synchronization, small enough to fit in L1.
constexpr u32 chunk_keys = 1024;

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

// Writes the range [begin, end) of the merge of a and b. The start is found with a binary search: how many of the first
// begin items of the result come from a is known without writing the ones before.
void merge_part(const u64* a, u32 a_count, const u64* b, u32 b_count, u64* out, u32 begin, u32 end) {
    u32 lower = begin > b_count ? begin - b_count : 0;
    u32 upper = begin < a_count ? begin : a_count;
    while (lower < upper) {
        const u32 middle = (lower + upper) / 2;
        if (a[middle] <= b[begin - 1 - middle]) {
            lower = middle + 1;
        } else {
            upper = middle;
        }
    }
    u32 from_a = lower;
    u32 from_b = begin - lower;
    for (u32 i = begin; i < end; ++i) {
        const bool take_a = from_b == b_count || (from_a < a_count && a[from_a] <= b[from_b]);
        out[i] = take_a ? a[from_a++] : b[from_b++];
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
            continue; // this byte is the same in all keys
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

void KeySort::add_stages(StageRunner& runner, u64* keys, u64* scratch, u32 count) {
    u32 rounds = 0;
    for (u32 run = chunk_keys; run < count; run *= 2) {
        ++rounds;
    }
    WIMBLE_CHECK(rounds < max_stages, "%u keys are too many to sort", count);
    keys_ = keys;
    scratch_ = scratch;
    // Each round writes to the other array, the last one must land on keys.
    chunks_go_to_scratch_ = rounds % 2 != 0;
    runner.add(&KeySort::sort_chunks, this, count, chunk_keys);

    u64* from = chunks_go_to_scratch_ ? scratch : keys;
    u64* to = chunks_go_to_scratch_ ? keys : scratch;
    for (u32 round = 0; round < rounds; ++round) {
        merges_[round] = {from, to, count, chunk_keys << round};
        runner.add(&KeySort::merge_runs, &merges_[round], count, chunk_keys);
        u64* const kept = from;
        from = to;
        to = kept;
    }
}

void KeySort::sort_chunks(void* context, u32 begin, u32 end, u32) {
    const KeySort& sort = *static_cast<const KeySort*>(context);
    for (u32 first = begin; first < end; first += chunk_keys) {
        const u32 size = end - first < chunk_keys ? end - first : chunk_keys;
        sort_keys(sort.keys_ + first, sort.scratch_ + first, size, 0);
        if (sort.chunks_go_to_scratch_) {
            std::memcpy(sort.scratch_ + first, sort.keys_ + first, size * sizeof(u64));
        }
    }
}

// [begin, end) is the part of the result to be written.
void KeySort::merge_runs(void* context, u32 begin, u32 end, u32) {
    const Merge& merge = *static_cast<const Merge*>(context);
    while (begin < end) {
        const u32 first = begin - begin % (2 * merge.run);
        const u32 left = merge.count - first;
        const u32 a_count = left < merge.run ? left : merge.run;
        const u32 b_count = left - a_count < merge.run ? left - a_count : merge.run;
        const u32 pair_end = first + a_count + b_count;
        const u32 stop = end < pair_end ? end : pair_end;
        merge_part(merge.from + first, a_count, merge.from + first + a_count, b_count, merge.to + first, begin - first,
                   stop - first);
        begin = stop;
    }
}

} // namespace wimble::physics
