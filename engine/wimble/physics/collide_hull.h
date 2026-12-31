#pragma once

#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/mesh.h"

// İki gövdenin teması. Bütün hesap A'nın ekseninde: rotation ve position, B'nin A'ya göre duruşudur.
namespace wimble::physics {

struct FaceQuery {
    f32 separation;
    u32 face;
};
struct EdgeQuery {
    f32 separation;
    u32 edge_a;
    u32 edge_b;
};

// Bakılmayan ya da bulunmayan eksenin uzaklığı.
inline constexpr f32 no_separation = -1e30f;

// Ayıran eksenler: A'nın yüzleri, B'nin yüzleri, kenar çiftleri. Eksi uzaklık iç içeliktir.
struct HullSeparation {
    FaceQuery face_a;
    FaceQuery face_b;
    EdgeQuery edge;
};

// margin'den uzak bir eksen bulununca kalanlara bakmaz.
[[nodiscard]] HullSeparation find_separation(const Hull& a, const Hull& b, const Quat& rotation, const Vec3& position,
                                             f32 margin);

// face_a, face_b ve edge ayrık çiftin ekseni, sonraki hesapta önce o denenir. reference_b: temas B'nin yüzüne göre
// kuruldu. touching_*: değen çiftin ekseni, yalnızca araması pahalı gövdelerde. mesh: A üçgen modeldir, a ve b
// yüzey sayılarıdır (ContactPair).
enum class SatAxis : u8 { none, face_a, face_b, edge, reference_b, touching_a, touching_b, touching_edge, mesh };
struct SatCache {
    SatAxis axis = SatAxis::none;
    u8 a = 0;
    u8 b = 0;
};

// Kimliğinde bu bit olan nokta, çaprazlaşan iki kenarın arasındadır.
inline constexpr u32 edge_point_id = 1u << 19;

struct HullContactPoint {
    Vec3 on_a; // A'nın ekseninde
    Vec3 on_b; // B'nin ekseninde
    f32 separation;
    u32 id; // noktayı oluşturan kenarlar, cisimler az oynayınca değişmez
};
struct HullContact {
    Vec3 normal; // A'dan B'ye, A'nın ekseninde
    f32 separation; // seçilen eksende
    u32 point_count;
    HullContactPoint points[4];
    u32 triangles[4]; // noktanın üçgeni, yalnızca collide_mesh ve collide_terrain yazar
};

// contact_margin'e kadar temas kurar. reach daha uzaksa, değen yüzeyde boş kalan yerlere o uzaklığa kadar olan noktalar
// da girer.
[[nodiscard]] HullContact collide_hulls(const Hull& a, const Hull& b, const Quat& rotation, const Vec3& position,
                                        SatCache& cache, f32 reach = contact_margin);

// collide_hulls'un ayrık bulduğu çiftin ekseni, A'dan B'ye bakan birim vektör. cache ayrık bir eksen tutmuyorsa sıfır.
[[nodiscard]] Vec3 separating_axis(const Hull& a, const Hull& b, const Quat& rotation, const SatCache& cache);

// Bir gövdeyi bir modelin üçgenleriyle sırayla dener. Üçgen A'dır.
class TriangleHullCollider {
public:
    // rotation ve position, gövdenin modele göre duruşu.
    TriangleHullCollider(const Hull& hull, const Mat3& rotation, const Vec3& position);
    // Noktasız temasın separation'ı gerçek uzaklığı aşmaz. beyond dönerse temas komşu üçgenindir.
    NormalUse collide(const TriangleView& triangle, u32 number, HullContact& contact);

private:
    const Hull& hull_;
    Mat3 rotation_;
    Vec3 position_;
    alignas(64) f32 points_[3][Hull::vertex_capacity]; // gövdenin köşeleri, modelin ekseninde
    Hull triangle_; // yalnızca ön yüzü olan, alansız kalınlıkta gövde
};

} // namespace wimble::physics
