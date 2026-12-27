#pragma once

#include "crowd_model.h"
#include "state_file.h"

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/string.hpp>

#include <vector>

namespace crowd_bench {

// nodes_cpp sürümünün ajanı. Konumu düğümün position'ıdır, başka yerde saklanmaz.
class CrowdAgent : public godot::Node3D {
    GDCLASS(CrowdAgent, godot::Node3D)

public:
    // grid ajandan uzun yaşamalı.
    void setup(const Grid& grid, u32 agent, f32 side);

    // 2-7. adımlar.
    void _physics_process(double delta) override;

    [[nodiscard]] Vec2 ground_position() const;
    [[nodiscard]] StateRecord record() const;

protected:
    static void _bind_methods() {}

private:
    const Grid* grid_ = nullptr;
    Vec2 velocity_{};
    Vec2 goal_{};
    f32 preferred_speed_ = 0.0f;
    f32 side_ = 0.0f;
    u32 agent_ = 0;
    u32 goal_count_ = 0;
};

// Adımın başında bütün ajanlardan önce konumları kopyalar ve ızgarayı kurar.
class CrowdNodes : public godot::Node {
    GDCLASS(CrowdNodes, godot::Node)

public:
    // Bir kez, sahneye eklenmeden önce.
    void setup(int64_t agent_count);
    bool write_state(const godot::String& path) const;

    void _physics_process(double delta) override;

protected:
    static void _bind_methods();

private:
    Grid grid_;
    std::vector<CrowdAgent*> agents_; // sıra ajan numarasıdır, sahibi sahne ağacı
    std::vector<Vec2> positions_;
};

} // namespace crowd_bench
