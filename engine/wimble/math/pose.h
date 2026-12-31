#pragma once

#include "wimble/core/types.h"

namespace wimble {

// The position component in the ECS. On an entity with a body only the physics bridge writes it.
struct Pose {
    f64 position[3];
    f32 rotation[4]; // Quat order: x, y, z, w
};

} // namespace wimble
