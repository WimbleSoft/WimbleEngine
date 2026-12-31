#pragma once

#include "wimble/core/types.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"

// Birimler metre, kilogram, saniye, radyan. Y yukarı.
namespace wimble::physics {

struct Hull;
struct TriangleMesh;
struct Terrain;
struct Tile;

inline constexpr f32 step_dt = 1.0f / 60.0f;
// Temas bu uzaklıkta kurulur, dinlenme mesafesi 0'dır.
inline constexpr f32 contact_margin = 0.02f;
inline constexpr u32 max_shapes_per_body = 32;
inline constexpr f64 max_body_position = 1e7; // m, her eksende
inline constexpr f32 max_shape_size = 1000.0f; // m, şeklin kökünden en uzak noktasına ve gövdenin kökünden şekle
inline constexpr u32 no_index = 0xFFFFFFFF;

// generation 0 geçersiz.
struct BodyId {
    u32 index = 0;
    u32 generation = 0;
};

enum class BodyType : u8 { fixed, kinematic, dynamic };
enum class ShapeType : u8 { sphere, capsule, hull, mesh, terrain }; // terrain yalnızca karonun içinde, gövdeye verilmez

inline constexpr u32 max_materials = 255; // numaralar 0-254, arazi hücresinde 255 delik demektir

// Değen iki malzemenin değerinden temasınki. İkisinin kuralı farklıysa listede sonra gelen kazanır: geometrik ortalama <
// ortalama < en küçük < çarpım < en büyük. Son dördü Unreal'ın sırasıdır. Varsayılan sürtünme kuralı en alttadır ki
// bilerek seçilen her kural onu geçsin.
enum class MaterialCombine : u8 { geometric_mean, average, minimum, multiply, maximum };

// World::set_material ile dünyanın tablosuna yazılır, şekil yalnızca numarasını taşır.
struct Material {
    f32 friction = 0.6f;
    f32 restitution = 0.0f;
    MaterialCombine friction_combine = MaterialCombine::geometric_mean;
    MaterialCombine restitution_combine = MaterialCombine::maximum;
};

struct ShapeDesc {
    ShapeType type = ShapeType::hull;
    Vec3 offset{};
    Quat rotation{0.0f, 0.0f, 0.0f, 1.0f};
    f32 radius = 0.0f; // küre ve kapsül
    f32 half_height = 0.0f; // kapsülün silindir kısmının yarısı, kendi Y ekseninde
    const Hull* hull = nullptr; // kopyalanmaz, gövde silinene kadar yaşamalı
    const TriangleMesh* mesh = nullptr; // o da kopyalanmaz, yalnızca sabit gövdede
    f32 density = 1000.0f;
    u8 material = 0; // tablodaki numara. Üçgenleri malzeme taşıyan modelde onlarınki geçerlidir
};

struct BodyDesc {
    BodyType type = BodyType::dynamic;
    DVec3 position{};
    Quat rotation{0.0f, 0.0f, 0.0f, 1.0f};
    // Hareketli gövdede ağırlık merkezinin, kinematik gövdede kökün hızı.
    Vec3 velocity{};
    Vec3 angular_velocity{};
    const ShapeDesc* shapes = nullptr;
    u32 shape_count = 0;
    u64 user = 0; // kayıtlarda aynen döner. Köprü buraya entity'yi yazar
    bool debris = false; // moloz: hareketli sayısı 2.000'i aşınca daha kolay uyur
    // Bir adımda kendisi ya da dönüşüyle bir şekli, iç yarıçapının yarısından ya da 10 cm'den çok giden hareketli gövde
    // sabit cisimlerin ve karoların içinden geçemez. Ragdoll'un kolu gibi, gövdesine bağlı olduğu için gerekmeyen parçada kapatılır.
    bool sweeps = true;
};

// generation 0 geçersiz.
struct JointId {
    u32 index = 0;
    u32 generation = 0;
};

// Eklemin iki cismi birbiriyle çarpışmaz. Bağlantı noktası ve çerçeve gövdenin kökünde ve eksenlerindedir, eklem iki
// noktayı üst üste tutar. Açılar çerçevelerin birbirine göre duruşundan ölçülür, üst üsteyken hepsi 0'dır.
// Sürtünme torku N m.

// Omuz, kalça: bütün yönlere döner. Kemik, çerçevenin Y eksenidir.
struct SphericalDesc {
    BodyId a;
    BodyId b;
    Vec3 anchor_a{};
    Vec3 anchor_b{};
    Quat frame_a{0.0f, 0.0f, 0.0f, 1.0f};
    Quat frame_b{0.0f, 0.0f, 0.0f, 1.0f};
    f32 cone = 3.14159265f; // iki Y ekseninin arasındaki en büyük açı, pi ise sınırsız
    f32 twist = 3.14159265f; // Y çevresinde iki yöne en büyük dönüş, pi ise sınırsız
    f32 friction_torque = 0.0f;
};

// Diz, dirsek: yalnızca çerçevenin Y ekseni çevresinde döner.
struct HingeDesc {
    BodyId a;
    BodyId b;
    Vec3 anchor_a{};
    Vec3 anchor_b{};
    Quat frame_a{0.0f, 0.0f, 0.0f, 1.0f};
    Quat frame_b{0.0f, 0.0f, 0.0f, 1.0f};
    f32 lower = -3.14159265f; // B'nin A'ya göre açısı, [-pi, pi]. Aralık tam turu kaplıyorsa sınırsız
    f32 upper = 3.14159265f;
    f32 friction_torque = 0.0f;
};

struct WorldDesc {
    u32 max_bodies = 32768;
    u32 max_awake = 4096; // kinematikler dahil. Doluyken uyandırılan grup, yer açılana kadar sabit davranır
    u32 max_shapes = 65536;
    u32 max_pairs = 98304; // birbirine yakın şekil çiftleri, uyuyanlarınki dahil
    u32 max_manifolds = 65536; // yalnızca değen çiftlerin yüzeyleri, uyuyanlarınki dahil
    u32 max_joints = 8192;
    u32 substeps = 4;
    f32 gravity = 9.81f;
    bool allow_sleep = true;
    // Zemin karolardan gelir: ağırlık merkezinin altındaki karo yüklü değilse hareketli gövde olduğu yerde bekler.
    bool has_tiles = false;
};

struct BodyState {
    DVec3 position; // gövdenin kökü
    Quat rotation;
    Vec3 velocity;
    Vec3 angular_velocity;
};

// Son adımın ölçümü.
struct StepStats {
    u64 total_ns;
    u64 tree_ns; // ağaçlar ve aşamaların dışında kalan her şey
    u64 pairs_ns; // çift arama ve yeni çiftlerin kaydı
    u64 contacts_ns;
    u64 colors_ns; // biten çiftler, renkler ve çözücünün aşama listesi
    u64 prepare_ns; // ilk alt adımın hız ilerletmesi ve warm start'ı dahil
    u64 joints_ns; // eklemlerin hazırlanması dahil
    u64 solve_ns; // temaslar ve gövdelerin ilerletilmesi
    u64 finish_ns;
    u64 events_ns; // çarpışma ve sürtünme kayıtları
    u64 sleep_ns; // grupların bulunması, uyutma ve uyandırma
    u64 serial_ns; // toplamın hep tek çekirdekte geçen kısmı; taşma kümesi ve küçük renkler gibi, boyu yüzünden tek
                   // parça kalan aşamalar hariç
    u64 yields; // uzun bekleyen worker'ların işletim sistemine yol vermesi
    u32 colors; // boş olmayan, taşma kümesi hariç
    u32 overflow_manifolds; // renk bulamayan, tek çekirdekte çözülenler
    // Çözücüde ya da yüzey havuzunda yer olmadığı için, sonraki adımda yeniden denenir. Hareketsiz cisimle olanlar en
    // son düşer.
    u32 dropped_manifolds;
    u32 awake_bodies; // adımın sonunda, kinematikler dahil
    u32 sleeping_bodies;
    u32 joints; // uyanık cisimlerin
    u32 moved_shapes; // büyütülmüş kutusundan çıkanlar
    u32 pairs; // en az bir gövdesi uyanık
    u32 new_pairs;
    u32 ended_pairs;
    u32 dropped_pairs; // bu adımda yer olmadığı için kurulmayan ya da çıkarılan, sonraki adımlarda sırayla aranır
    u32 manifolds; // temas noktası olan yüzeyler, bu adımda uyananlarınki hariç
    u32 reused_manifolds;
    u32 late_manifolds; // adımın ortasında, yolundan sapan cisimler için kurulanlar; manifolds'a girmez
    u32 points;
    u32 swept_bodies; // hızlı olduğu için süpürülenler
    u32 lifted_bodies; // merkezi bu adımda araziyi yukarıdan aşağı geçip geri alınanlar
};

} // namespace wimble::physics
