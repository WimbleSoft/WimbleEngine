#pragma once

#include "crowd_model.h"

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/variant/string.hpp>

#include <vector>

namespace crowd_bench {

// servers_cpp sürümü: düz diziler ve Godot'nun WorkerThreadPool'u.
class CrowdServers : public godot::Node {
    GDCLASS(CrowdServers, godot::Node)

public:
    // Bir kez. thread_count 1 ise havuz hiç kullanılmaz.
    void setup(int64_t agent_count, int64_t thread_count);
    bool write_state(const godot::String& path) const;
    // Son adımın havuza verilmeyen kısmı.
    int64_t serial_ns() const { return serial_ns_; }

    void _physics_process(double delta) override;

protected:
    static void _bind_methods();

private:
    struct Matrix {
        f32 values[12]; // 3x4, satır satır
    };

    // Phase'i [0, count) için çalıştırır, bitince döner.
    template <void (CrowdServers::*Phase)(u32)>
    void run(u32 count);

    [[nodiscard]] u32 part_size(u32 part) const;
    void count_part(u32 part);
    void scatter_part(u32 part);
    void sort_band(u32 band);
    void update_block(u32 block);

    godot::WorkerThreadPool* pool_ = nullptr; // tek thread'de null
    Grid grid_;
    std::vector<Vec2> positions_;
    std::vector<Vec2> velocities_;
    std::vector<Vec2> goals_;
    std::vector<u32> goal_counts_;
    std::vector<f32> preferred_speeds_;
    std::vector<Matrix> matrices_;
    f32 side_ = 0.0f;
    u32 agent_count_ = 0;
    u32 block_count_ = 0;
    u32 part_agents_ = 0;
    u32 part_count_ = 0;
    u64 pooled_ns_ = 0;
    int64_t serial_ns_ = 0;
};

} // namespace crowd_bench
