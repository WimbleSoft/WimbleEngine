#pragma once

#include "physics/scenes.h"
#include "viewer/camera.h"
#include "viewer/scene.h"
#include "viewer/scene_push.h"
#include "wimble/jobs/job_system.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/ecs/world.h"
#include "wimble/physics/types.h"
#include "wimble/physics/world.h"
#include "wimble/physics_ecs/bridge.h"

namespace wimble::viewer {

// box.vs.hlsl bu düzeni okur.
struct BoxInstance {
    f32 rows[3][4]; // gövdeden kameraya göre dünyaya
    f32 half_size[3];
    u32 color; // 0xPPBBGGRR, doğrusal rengin karekökü ve çarpışma parıltısı
};
static_assert(sizeof(BoxInstance) == 64, "box.vs.hlsl reads 64 bytes per instance");

struct BodyPlace {
    DVec3 position;
    Quat rotation;
};

// alpha 0'da from, 1'de to. Dönüş kısa yoldan gider.
[[nodiscard]] BodyPlace interpolate(const physics::BodyState& from, const physics::BodyState& to, f32 alpha);

// S1'in piramitleri, 60 adım sonra yandan gelen dört ağır kutu onları yıkar. Kutular son iki adımın arasında çizilir.
// Örnek sırası gövde numarasıdır, zemin sayılmaz. Cisimler entity'dir, çarpışan kutu impulsla orantılı parlar ve söner.
class PhysicsScene final : public Scene {
public:
    static constexpr gpu::Color sky_color = outdoor_sky_color; // hedef bu renge temizlenmeli
    static constexpr u32 pyramid_count = 36;
    static constexpr u32 pyramid_base = 10;
    static constexpr u32 boxes_per_pyramid = pyramid_base * (pyramid_base + 1) / 2;
    static constexpr u32 pyramid_box_count = pyramid_count * boxes_per_pyramid;
    static constexpr u32 max_box_count = pyramid_box_count + ::samples::physics::thrown_box_count;
    static constexpr u32 throw_step = 60;

    // Son adımlar, en çok 60. Hiç adım atılmadıysa hepsi sıfır.
    struct StepSummary {
        u64 average_ns;
        u64 worst_ns;
        u32 moving_bodies;
        u32 manifolds; // temas noktası olan yüzeyler
    };

    // Aygıtın kare başına yükleme bölgesi en az bu kadar olmalı.
    [[nodiscard]] static usize upload_bytes();

    // jobs bundan uzun yaşamalı. advance ve record onun bir worker'ından çağrılır. pyramids en çok pyramid_count,
    // daha azı yavaş derlemelerin testleri için.
    explicit PhysicsScene(JobSystem& jobs, u32 pyramids = pyramid_count) : jobs_(&jobs), pyramids_(pyramids) {}

    [[nodiscard]] bool init(gpu::Device& device) override;
    [[nodiscard]] bool resize(u32 width, u32 height) override;
    [[nodiscard]] u32 max_steps() const override { return 2; }
    [[nodiscard]] u64 advance(u32 steps, f32 alpha) override;
    [[nodiscard]] u64 record(gpu::CommandList& list, gpu::TextureHandle target) override;

    [[nodiscard]] StepSummary step_summary() const;
    [[nodiscard]] physics::World& world() { return world_; }
    // Kutunun parıltısı, 0-1.
    [[nodiscard]] f32 glow(u32 box) { return entities_.get<BoxLook>(boxes_[box]).glow; }
    [[nodiscard]] Camera camera() const;
    // BoxInstance dizisi, kareler arasında shader_read kullanımında.
    [[nodiscard]] gpu::BufferHandle instance_buffer() const { return instances_; }

private:
    static constexpr u32 summary_steps = 60;

    struct BoxLook {
        f32 glow;
        f32 half_size;
        u32 color;
    };

    [[nodiscard]] ::samples::physics::BodySink sink();
    void spawn(const physics::BodyDesc& source);
    void update_glow();
    void write_instances(void* target, const DVec3& origin);

    JobSystem* jobs_;
    u32 pyramids_;
    physics::World world_;
    wimble::World entities_;
    physics_ecs::Bridge bridge_;
    Query<BoxLook> looks_;
    Entity boxes_[max_box_count]; // örnek sırasıyla
    physics::ShapeDesc shapes_[3]; // zemin, piramit kutusu, atılan kutu
    u32 shape_count_ = 0;
    u32 box_count_ = 0;
    u64 step_ = 0;
    f32 alpha_ = 1.0f;
    u64 step_ns_[summary_steps] = {}; // halka

    gpu::Device* device_ = nullptr;
    gpu::PipelineHandle box_pipeline_;
    gpu::PipelineHandle ground_pipeline_;
    gpu::BufferHandle instances_;
    gpu::TextureHandle depth_;
    f32 aspect_ = 1.0f;
    bool uploaded_ = false;
};

} // namespace wimble::viewer
