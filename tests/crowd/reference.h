#pragma once

#include "wimble/core/types.h"

#include <vector>

namespace wimble::test {

struct ReferenceAgent {
    f32 x = 0;
    f32 z = 0;
    f32 velocity_x = 0;
    f32 velocity_z = 0;
    f32 goal_x = 0;
    f32 goal_z = 0;
    u32 goal_count = 0;
    f32 pref_speed = 0;
    f32 matrix[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
};

// docs/asama-1.md içindeki sahnenin düz yazımı: tek thread, ECS yok. samples/crowd ile ortak tek kodu rastgele sayı
// üretecidir. Hızlı olması değil, sözleşmeyle satır satır karşılaştırılabilmesi önemli.
struct ReferenceCrowd {
    explicit ReferenceCrowd(u32 count);

    void step();

    f32 side;
    std::vector<ReferenceAgent> agents; // sıra ajan numarasıdır
};

} // namespace wimble::test
