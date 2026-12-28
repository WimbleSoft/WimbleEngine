#pragma once

#include "physics/scene_file.h"

#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

#include <vector>

// Sahne dosyasının Wimble tarafı.
namespace samples::physics {

inline constexpr const char* scene_names[] = {"S1", "S2", "S3", "S4"};

// Karşılaştırmanın sahnesi, 600 adım. Ad scene_names'ten değilse false.
[[nodiscard]] bool make_scene(const char* name, SceneData& scene);

// Sahneden kurulmuş dünya. Yalnızca sahnenin sığacağı kadar bellek, uyku kapalı.
class SceneWorld {
public:
    // Kurulamayan sahnede nedenini stderr'e yazar ve false döner. jobs'un bir worker'ından, bir kez çağrılır.
    [[nodiscard]] bool init(const SceneData& scene, wimble::JobSystem& jobs, wimble::u32 substeps);

    [[nodiscard]] wimble::physics::World& world() { return world_; }
    // Bütün gövdelerin şimdiki yerini, step numaralı kare olarak ekler.
    void append_frame(wimble::u32 step, RecordData& record) const;

private:
    [[nodiscard]] bool cook_geometries(const SceneData& scene);
    [[nodiscard]] bool place_height_field(const SceneData& scene, const physics_scene::Body& body);
    void add_body(const SceneData& scene, const physics_scene::Body& body);
    void add_joint(const physics_scene::Joint& joint);

    wimble::Arena geometry_; // dünyadan sonra yok olmalı
    wimble::physics::World world_;
    // Geometri başına, türüne göre biri dolu.
    std::vector<const wimble::physics::Hull*> hulls_;
    std::vector<const wimble::physics::TriangleMesh*> meshes_;
    std::vector<wimble::physics::BodyId> bodies_; // karolara dönüşen yükseklik haritasında geçersiz
    std::vector<physics_scene::Pose> first_poses_;
};

} // namespace samples::physics
