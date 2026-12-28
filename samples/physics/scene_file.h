#pragma once

#include "physics/scene_format.h"

#include <cstdint>
#include <vector>

// Sahne ve kayıt dosyalarının bellekteki hali. Hakem de bunu kullandığı için fizik motoruna bağlı değildir.
namespace samples::physics {

// header'daki sayılar yalnızca dosyada geçerlidir: write_scene ve read_scene onları tablolardan doldurur.
struct SceneData {
    physics_scene::SceneHeader header{};
    std::vector<physics_scene::Material> materials;
    std::vector<physics_scene::Geometry> geometries;
    std::vector<physics_scene::Shape> shapes;
    std::vector<physics_scene::Body> bodies;
    std::vector<physics_scene::Joint> joints;
    std::vector<float> vertices; // nokta başına üç
    std::vector<std::uint32_t> indices;
    std::vector<float> heights;
};

struct RecordData {
    physics_scene::RecordHeader header{}; // sayıları için SceneData'daki kural geçerli, body_count hariç
    std::vector<std::uint64_t> step_ns;
    std::vector<physics_scene::Pose> poses; // kare kare
    std::vector<std::uint32_t> frame_steps;
};

// Bütün tabloların özeti.
[[nodiscard]] std::uint64_t scene_content_id(const SceneData& scene);

// Hepsi başarısızlıkta nedenini stderr'e yazar ve false döner. Okunan dosyanın bütün numaraları denetlenmiştir.
[[nodiscard]] bool write_scene(const char* path, const SceneData& scene);
[[nodiscard]] bool read_scene(const char* path, SceneData& scene);
[[nodiscard]] bool write_record(const char* path, const RecordData& record);
[[nodiscard]] bool read_record(const char* path, RecordData& record);

} // namespace samples::physics
