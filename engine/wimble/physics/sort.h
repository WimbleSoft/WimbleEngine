#pragma once

#include "wimble/core/types.h"
#include "wimble/physics/stages.h"

namespace wimble::physics {

// Küçükten büyüğe, kararlı. Anahtarın alttaki first_byte baytı karşılaştırılmaz. scratch da count uzunluğundadır.
void sort_keys(u64* keys, u64* scratch, u32 count, u32 first_byte);

// Bütün worker'larla sıralama: sabit boylu parçalar ayrı ayrı sıralanır, sonra ikişer ikişer birleştirilir.
// Aşamalar bitene kadar bu nesne, keys ve scratch yaşamalı.
class KeySort {
public:
    static constexpr u32 max_stages = 24;

    // Aşamalar bitince keys sıralıdır.
    void add_stages(StageRunner& runner, u64* keys, u64* scratch, u32 count);

private:
    struct Merge {
        const u64* from;
        u64* to;
        u32 count;
        u32 run; // from içindeki sıralı parçaların boyu
    };

    static void sort_chunks(void* context, u32 begin, u32 end, u32 worker);
    static void merge_runs(void* context, u32 begin, u32 end, u32 worker);

    u64* keys_ = nullptr;
    u64* scratch_ = nullptr;
    bool chunks_go_to_scratch_ = false;
    Merge merges_[max_stages - 1] = {};
};

} // namespace wimble::physics
