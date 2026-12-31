#pragma once

#include "wimble/core/types.h"
#include "wimble/physics/stages.h"

namespace wimble::physics {

// From small to large, stable. The lowest first_byte bytes of the key are not compared. scratch has length count too.
void sort_keys(u64* keys, u64* scratch, u32 count, u32 first_byte);

// Sorting with all workers: parts of fixed length are sorted separately, then merged two by two. This object, keys and
// scratch must live until the stages are done.
class KeySort {
public:
    static constexpr u32 max_stages = 24;

    // When the stages are done keys is sorted.
    void add_stages(StageRunner& runner, u64* keys, u64* scratch, u32 count);

private:
    struct Merge {
        const u64* from;
        u64* to;
        u32 count;
        u32 run; // length of the sorted parts in from
    };

    static void sort_chunks(void* context, u32 begin, u32 end, u32 worker);
    static void merge_runs(void* context, u32 begin, u32 end, u32 worker);

    u64* keys_ = nullptr;
    u64* scratch_ = nullptr;
    bool chunks_go_to_scratch_ = false;
    Merge merges_[max_stages - 1] = {};
};

} // namespace wimble::physics
