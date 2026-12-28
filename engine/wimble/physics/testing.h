#pragma once

#include "wimble/physics/world.h"

namespace wimble::physics {

// Yalnızca testler için.
struct WorldTesting {
    // Çözücü düz float[8] ile çalışır. Sonuç AVX2'ninkiyle bit bit aynı olmalı.
    static void use_reference_solver(World& world) { world.reference_solver_ = true; }
};

} // namespace wimble::physics
