#pragma once

#include "wimble/core/types.h"

namespace wimble {

// ECS'teki konum bileşeni. Gövdesi olan entity'de yalnızca fizik köprüsü yazar.
struct Pose {
    f64 position[3];
    f32 rotation[4]; // Quat sırası: x, y, z, w
};

} // namespace wimble
