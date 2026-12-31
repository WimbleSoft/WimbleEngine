#pragma once

#include "crowd/components.h"
#include "crowd/simulation.h"
#include "viewer/scene.h"
#include "viewer/scene_push.h"
#include "wimble/ecs/schedule.h"
#include "wimble/jobs/job_system.h"

namespace wimble::viewer {

// The crowd of stage 1. The transforms are written to upload memory by the workers every frame, then copied to GPU
// memory and drawn with a single instanced draw. The instance order is the order of the agents in the world, it does
// not depend on the worker count.
class CrowdScene final : public Scene {
public:
    // The target must be cleared to this color.
    static constexpr gpu::Color sky_color = outdoor_sky_color;

    // The device's upload region per frame must be at least this large.
    [[nodiscard]] static usize upload_bytes(u32 agent_count);

    // jobs must outlive this. advance and record are called from one of its workers.
    CrowdScene(JobSystem& jobs, u32 agent_count) : jobs_(&jobs), agent_count_(agent_count) {}

    [[nodiscard]] bool init(gpu::Device& device) override;
    [[nodiscard]] bool resize(u32 width, u32 height) override;
    [[nodiscard]] u32 max_steps() const override { return 4; }
    [[nodiscard]] u64 advance(u32 steps, f32 alpha) override;
    [[nodiscard]] u64 record(gpu::CommandList& list, gpu::TextureHandle target) override;

    [[nodiscard]] crowd::Simulation& simulation() { return simulation_; }
    // Arrays of crowd::Transform and crowd::AgentId in instance order, in shader_read use between frames.
    [[nodiscard]] gpu::BufferHandle transform_buffer() const { return transforms_; }
    [[nodiscard]] gpu::BufferHandle agent_buffer() const { return agents_; }

private:
    void copy_mesh(gpu::CommandList& list);

    JobSystem* jobs_;
    u32 agent_count_;
    crowd::Simulation simulation_;
    // The only system that reads the simulation's world. It must be destroyed before the world, so it comes after it.
    Schedule upload_schedule_;
    // The targets of the system in this frame. Agent numbers do not change, they are written only in the first frame,
    // then it is null.
    crowd::Transform* upload_transforms_ = nullptr;
    crowd::AgentId* upload_agents_ = nullptr;

    gpu::Device* device_ = nullptr;
    gpu::PipelineHandle crowd_pipeline_;
    gpu::PipelineHandle ground_pipeline_;
    gpu::BufferHandle vertices_;
    gpu::BufferHandle indices_;
    gpu::BufferHandle transforms_;
    gpu::BufferHandle agents_;
    gpu::TextureHandle depth_;
    f32 aspect_ = 1.0f;
    u64 step_ = 0;
    bool uploaded_ = false;
};

} // namespace wimble::viewer
