#pragma once

#include "wimble/physics/stages.h"
#include "wimble/physics/world.h"

namespace wimble::physics {

// Yalnızca testler için.
struct WorldTesting {
    // Çözücü düz float[8] ile çalışır. Sonuç AVX2'ninkiyle bit bit aynı olmalı.
    static void use_reference_solver(World& world) { world.reference_solver_ = true; }
    // Gövdenin temaslarının tuttuğu renkler.
    [[nodiscard]] static u32 body_colors(const World& world, u32 body) { return world.contacts_.body_colors_[body]; }
    // Son adımda çifti aranan şekiller.
    [[nodiscard]] static u32 searched_shapes(const World& world) { return world.searched_count_; }
    // Gruplar son adımın başındaki eklemleri gösterir.
    [[nodiscard]] static const JointSet& joints(const World& world) { return world.joints_; }
};

struct StageTesting {
    static constexpr u64 ticket_limit = StageRunner::ticket_limit;
    // Sonraki run'ın ilk bileti. run'lar arasında çağrılır ve bilet küçültülmez.
    static void set_next_ticket(StageRunner& runner, u64 ticket) { runner.first_ticket_ = ticket; }
};

} // namespace wimble::physics
