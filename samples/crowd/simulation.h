#pragma once

#include "crowd/components.h"
#include "crowd/grid.h"
#include "wimble/core/types.h"
#include "wimble/ecs/schedule.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"

namespace wimble::crowd {

// docs/asama-1.md içindeki kalabalık sahnesi. Sonuç, kaç worker olursa olsun bit bit aynıdır.
class Simulation {
public:
    static constexpr u32 system_count = 3;
    static constexpr const char* system_names[system_count] = {"grid", "steer", "move"};
    // Bu sayıya kadar 2 * N, float32'de yuvarlanmaz.
    static constexpr u32 max_agents = 1u << 23;

    // Ajan sayısına bağlı her şey spawn'da kurulur: karşılaştırma, bellek tabanını ikisinin arasında okur.
    // jobs bundan uzun yaşamalı.
    void init(JobSystem& jobs);
    // Bir kez.
    void spawn(u32 agent_count);

    // jobs'un bir worker'ından.
    void step();

    // Alanın kenarı, metre. spawn'dan sonra.
    [[nodiscard]] f32 side() const { return side_; }

    // Son adımın süreleri, system < system_count.
    [[nodiscard]] SystemTimes system_times(u32 system) const;

    // Konum, hız, hedef ve hedef sayacının bitleri, ajan numarası sırasıyla.
    [[nodiscard]] u64 digest();
    // StateRecord dizisi, ajan numarası sırasıyla. Dosya yazılamazsa false.
    [[nodiscard]] bool write_state(const char* path);

    // Adımların arasında. Ajan eklenip silinemez.
    [[nodiscard]] World& world() { return world_; }

private:
    Arena storage_;
    Grid grid_;
    World world_;
    Schedule schedule_;
    SystemId systems_[system_count] = {};
    u32 agent_count_ = 0;
    f32 side_ = 0.0f;
};

} // namespace wimble::crowd
