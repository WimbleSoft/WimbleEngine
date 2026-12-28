#pragma once

#include <cstdint>

// Fizik karşılaştırmasının iki dosyası: sahne ve kayıt. Bu başlık Unreal modülüne de aynen girer, bu yüzden motorun
// hiçbir başlığını kullanmaz.
//
// Küçük uçlu, yapılar bellekteki gibi yazılır. Birimler metre, kilogram, saniye, radyan; sağ elli eksenler, Y yukarı.
// Quaternion sırası x, y, z, w. Tablolar arka arkaya durur ve dosyadaki yerleri hizalı olmayabilir: memcpy ile okunmalı.
namespace physics_scene {

inline constexpr std::uint32_t scene_magic = 0x43535057; // "WPSC"
inline constexpr std::uint32_t record_magic = 0x43525057; // "WPRC"
inline constexpr std::uint32_t format_version = 1;

// --- Sahne dosyası ---
//
// SceneHeader, Material[], Geometry[], Shape[], Body[], Joint[], köşeler float[3][], üçgen numaraları uint32[],
// yükseklikler float[]. Dosyanın sonunda başka bayt olmaz.
//
// Temasın sürtünmesi iki malzemeninkinin çarpımının karekökü, sekmesi büyük olanıdır. Uyku kapalıdır. Eklemin iki
// gövdesi birbiriyle çarpışmaz, aynı ragdoll'un ekli olmayan parçaları çarpışır.

struct SceneHeader {
    std::uint32_t magic;
    std::uint32_t version;
    std::uint64_t content_id; // tabloların özeti, kayda aynen kopyalanır
    char name[16]; // "S1", sonu sıfır
    double step_seconds;
    std::uint32_t step_count;
    float gravity; // -Y yönünde
    std::uint32_t material_count;
    std::uint32_t geometry_count;
    std::uint32_t shape_count;
    std::uint32_t body_count;
    std::uint32_t joint_count;
    std::uint32_t vertex_count;
    std::uint32_t index_count;
    std::uint32_t height_count;
};
static_assert(sizeof(SceneHeader) == 80);

struct Material {
    float friction;
    float restitution;
};
static_assert(sizeof(Material) == 8);

enum GeometryKind : std::uint32_t {
    geometry_sphere, // radius
    geometry_capsule, // radius, half_height: silindir kısmının yarısı, Y ekseninde
    geometry_box, // half_extents
    geometry_hull, // vertices: saran dışbükey gövde. Hepsi köşe olmayabilir
    geometry_mesh, // vertices ve indices: üçgen başına üç numara (first_vertex'e göre), önden saatin tersine
    // heights: [z * samples_x + x], yeri (x * cell_size, yükseklik, z * cell_size). Hücrenin köşegeni (x, z) ile
    // (x + 1, z + 1) arasındadır. Altı doludur.
    geometry_height_field,
};

// Birçok gövde aynı geometriyi kullanır, motorlar da onu bir kez kurup paylaşmalı.
struct Geometry {
    std::uint32_t kind;
    float radius;
    float half_height;
    float half_extents[3];
    std::uint32_t first_vertex;
    std::uint32_t vertex_count;
    std::uint32_t first_index;
    std::uint32_t index_count;
    std::uint32_t first_height;
    std::uint32_t samples_x;
    std::uint32_t samples_z;
    float cell_size;
};
static_assert(sizeof(Geometry) == 56);

struct Shape {
    std::uint32_t geometry;
    std::uint32_t material;
    float density;
    float offset[3]; // gövdenin kökünde
    float rotation[4];
};
static_assert(sizeof(Shape) == 40);

enum BodyType : std::uint32_t { body_fixed, body_kinematic, body_dynamic };

enum BodyFlags : std::uint32_t {
    body_track_drift = 1, // hakem bu gövdenin yatay kaymasını ölçer
    // Yalnızca Wimble okur: hızlıyken sabit cisimlere karşı süpürülmez, ucuza gelir. Chaos'ta karşılığı CCD'nin o
    // gövdede kapalı olmasıdır.
    body_no_sweep = 2,
};

struct Body {
    std::uint32_t type;
    std::uint32_t flags;
    double position[3]; // kök, ağırlık merkezi değil
    float rotation[4];
    float velocity[3]; // hareketli gövdede ağırlık merkezinin, kinematikte kökün
    float angular_velocity[3]; // dünya eksenlerinde. Kinematikte sabittir, gövde hep bu hızla döner
    // Şekillerin yoğunluğundan hesaplanmış değerler, hareketli olmayanda 0. İki motor da bunları kullanmalı.
    float mass;
    float center[3]; // ağırlık merkezi, kökte
    float inertia[6]; // ağırlık merkezinde, gövdenin eksenlerinde: xx, yy, zz, xy, yz, zx
    std::uint32_t first_shape;
    std::uint32_t shape_count;
};
static_assert(sizeof(Body) == 120);

enum JointKind : std::uint32_t { joint_spherical, joint_hinge };

// Bağlantı noktaları ve çerçeveler gövdelerin kökünde. Açılar iki çerçevenin farkından ölçülür, üst üsteyken 0'dır.
struct Joint {
    std::uint32_t kind;
    std::uint32_t body_a;
    std::uint32_t body_b;
    float anchor_a[3];
    float anchor_b[3];
    float frame_a[4];
    float frame_b[4];
    float cone; // küresel: iki Y ekseninin arasındaki en büyük açı
    float twist; // küresel: Y çevresinde iki yöne en büyük dönüş
    float lower; // menteşe: B'nin A'ya göre Y çevresindeki açısı
    float upper;
    float friction_torque; // N m
};
static_assert(sizeof(Joint) == 88);

// --- Kayıt dosyası ---
//
// RecordHeader, adım süreleri uint64[step_count] (ns), Pose[frame_count][body_count], karelerin adımları
// uint32[frame_count]. Sonunda başka bayt olmaz. Karenin adımı k, k. adım bittikten sonraki durumdur, ilki 1. Adımlar
// artan sırada. Hakem son 2 saniyenin ve ondan önceki adımın hepsini ister; eklem ölçüsü için bütün adımlar yazılmalı.

struct RecordHeader {
    std::uint32_t magic;
    std::uint32_t version;
    std::uint64_t content_id; // sahneninki
    char engine[16]; // sonu sıfır
    char settings[64]; // sonu sıfır
    std::uint32_t body_count; // sabitler dahil, sahnedeki sırayla
    std::uint32_t step_count;
    std::uint32_t frame_count;
    std::uint32_t thread_count;
    std::uint32_t rounds; // adım süresi kaç turun ortancası
    std::uint32_t pace_hz; // 0 ise adımlar art arda
};
static_assert(sizeof(RecordHeader) == 120);

struct Pose {
    double position[3]; // gövdenin kökü
    float rotation[4];
};
static_assert(sizeof(Pose) == 40);

} // namespace physics_scene
