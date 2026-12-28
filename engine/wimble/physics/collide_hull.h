#pragma once

#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/hull.h"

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

// İlk üçü ayrık çiftin ekseni, sonraki hesapta önce o denenir. reference_b: temas B'nin yüzüne göre kuruldu.
enum class SatAxis : u8 { none, face_a, face_b, edge, reference_b };
struct SatCache {
    SatAxis axis = SatAxis::none;
    u8 a = 0;
    u8 b = 0;
};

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
};

// contact_margin'e kadar temas kurar.
[[nodiscard]] HullContact collide_hulls(const Hull& a, const Hull& b, const Quat& rotation, const Vec3& position,
                                        SatCache& cache);

} // namespace wimble::physics
