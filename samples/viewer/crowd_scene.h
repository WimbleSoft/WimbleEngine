#pragma once

#include "crowd/components.h"
#include "crowd/simulation.h"
#include "viewer/scene.h"
#include "viewer/scene_push.h"
#include "wimble/ecs/schedule.h"
#include "wimble/jobs/job_system.h"

namespace wimble::viewer {

// 1. aşamanın kalabalığı. Dönüşümler her kare worker'larla yükleme belleğine yazılır, sonra GPU belleğine kopyalanır
// ve tek bir örnekli çizimle çizilir. Örnek sırası ajanların dünyadaki sırasıdır, worker sayısına bağlı değildir.
class CrowdScene final : public Scene {
public:
    // Hedef bu renge temizlenmeli.
    static constexpr gpu::Color sky_color = outdoor_sky_color;

    // Aygıtın kare başına yükleme bölgesi en az bu kadar olmalı.
    [[nodiscard]] static usize upload_bytes(u32 agent_count);

    // jobs bundan uzun yaşamalı. advance ve record onun bir worker'ından çağrılır.
    CrowdScene(JobSystem& jobs, u32 agent_count) : jobs_(&jobs), agent_count_(agent_count) {}

    [[nodiscard]] bool init(gpu::Device& device) override;
    [[nodiscard]] bool resize(u32 width, u32 height) override;
    [[nodiscard]] u32 max_steps() const override { return 4; }
    [[nodiscard]] u64 advance(u32 steps, f32 alpha) override;
    [[nodiscard]] u64 record(gpu::CommandList& list, gpu::TextureHandle target) override;

    [[nodiscard]] crowd::Simulation& simulation() { return simulation_; }
    // Örnek sırasıyla crowd::Transform ve crowd::AgentId dizileri, kareler arasında shader_read kullanımında.
    [[nodiscard]] gpu::BufferHandle transform_buffer() const { return transforms_; }
    [[nodiscard]] gpu::BufferHandle agent_buffer() const { return agents_; }

private:
    void copy_mesh(gpu::CommandList& list);

    JobSystem* jobs_;
    u32 agent_count_;
    crowd::Simulation simulation_;
    // Simülasyonun dünyasını okuyan tek sistem. Dünyadan önce yok edilmeli, bu yüzden ondan sonra durur.
    Schedule upload_schedule_;
    // Sistemin bu karedeki hedefleri. Ajan numaraları değişmez, yalnızca ilk karede yazılır, sonra null.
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
