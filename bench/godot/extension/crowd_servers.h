#pragma once

#include "crowd_model.h"

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/variant/string.hpp>

#include <vector>

namespace crowd_bench {

// The servers_cpp version: flat arrays and Godot's WorkerThreadPool.
class CrowdServers : public godot::Node {
    GDCLASS(CrowdServers, godot::Node)

public:
    // Once. If thread_count is 1 the pool is never used.
    void setup(int64_t agent_count, int64_t thread_count);
    bool write_state(const godot::String& path) const;
    // The part of the last step that was not given to the pool.
    int64_t serial_ns() const { return serial_ns_; }

    void _physics_process(double delta) override;

protected:
    static void _bind_methods();

private:
    struct Matrix {
        f32 values[12]; // 3x4, row by row
    };

    // Runs Phase for [0, count) and returns when it is done.
    template <void (CrowdServers::*Phase)(u32)>
    void run(u32 count);

    [[nodiscard]] u32 part_size(u32 part) const;
    void count_part(u32 part);
    void scatter_part(u32 part);
    void sort_band(u32 band);
    void update_block(u32 block);

    godot::WorkerThreadPool* pool_ = nullptr; // null on a single thread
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
