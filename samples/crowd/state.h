#pragma once

#include "wimble/core/types.h"

namespace wimble::crowd {

// Durum dosyasındaki ajan kaydı, docs/godot-karsilastirma.md.
struct StateRecord {
    f32 x;
    f32 z;
    f32 goal_x;
    f32 goal_z;
    u32 goal_count;
};
static_assert(sizeof(StateRecord) == 20);

struct StateComparison {
    usize deviating; // x ya da z'de 1 mm'den fazla sapan ajanlar
    f64 max_deviation; // metre, x ve z ayrı ayrı. Sayı olmayan konumda sonsuz.
    usize goal_mismatches; // hedef sayacı ya da hedef noktası farklı ajanlar
    bool valid;
};

// count sıfır olamaz.
[[nodiscard]] StateComparison compare_states(const StateRecord* a, const StateRecord* b, usize count);

} // namespace wimble::crowd
