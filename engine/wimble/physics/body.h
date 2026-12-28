#pragma once

#include "wimble/core/simd.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/types.h"

namespace wimble::physics {

// Konum kaydı. Üç kopyası vardır, gövde numarasıyla dizinlenir.
struct alignas(64) BodyRecord {
    DVec3 position; // hareketli gövdede ağırlık merkezi, öbürlerinde kök
    Quat rotation;
    Vec3 velocity;
    Vec3 angular_velocity;
};
static_assert(sizeof(BodyRecord) == 64);

// Adım içinde her hareketli gövdenin çalışma kopyası. 0. yuva sabit dünyadır, yazılmaz.
// İlk yarıyı temas çözücüsü, ikinci yarıyı yalnızca konum ilerletme yazar: temas tek sekizliyi geri yazar.
struct alignas(64) SolverBody {
    Vec3 velocity;
    Vec3 angular_velocity;
    f32 gravity; // ivme, kinematik gövdede 0
    f32 unused_0;
    Vec3 delta_position; // adımın başından beri
    f32 unused_1;
    Quat delta_rotation;
};
static_assert(sizeof(SolverBody) == 64);

// Çözücü gövdesiyle aynı numarada. Hareketli değilse hepsi 0.
struct alignas(simd_alignment) BodyInertia {
    f32 inverse_mass;
    f32 inverse_inertia[6]; // xx, yy, zz, xy, xz, yz, dünya eksenlerinde, adımın başında
    f32 unused;
};
static_assert(sizeof(BodyInertia) == 32);

// Adım boyunca değişmeyenler. İlk sekiz float tek sekizli olarak okunur.
struct alignas(64) Body {
    f32 inverse_mass; // hareketli değilse 0
    f32 inverse_inertia[6]; // xx, yy, zz, xy, xz, yz, gövdenin eksenlerinde
    u32 generation; // tekse gövde yaşıyor
    u32 first_shape;
    Vec3 center; // kayıttaki konumun köke göre yeri
    BodyType type;
    bool gyroscopic; // asal eylemsizlikleri birbirinden belirgin biçimde farklı
    bool debris; // kalabalıkta daha kolay uyur
    bool suspended : 1; // bu adımda altında karo yok, yerinde durur; hızı kayıtta kalır
    bool sweeps : 1; // hızlıyken sabit dünyaya karşı süpürülür
    u32 first_joint; // eklem numarası * 2 + taraf ya da no_index
    u32 joint_colors; // hareketli gövdenin eklemlerinin tuttuğu renkler
    f32 radius; // kayıttaki konumdan en uzak noktasına
};
static_assert(sizeof(Body) == 64);

// Kendi Y eksenindeki doğru parçasının çevresi. Kürede half_height 0'dır.
struct RoundShape {
    f32 radius;
    f32 half_height;
};

struct alignas(64) Shape {
    union {
        const Hull* hull; // type hull ise
        const TriangleMesh* mesh; // type mesh ise
        const Terrain* terrain; // type terrain ise
        RoundShape round; // değilse
    };
    Vec3 offset; // kayıttaki konuma göre
    Quat rotation;
    u32 body;
    u32 next; // gövdenin sonraki şekli ya da no_index
    f32 radius; // kayıttaki konumdan en uzak noktaya
    u8 material = 0; // tablodaki numara
    ShapeType type = ShapeType::hull;
};
static_assert(sizeof(Shape) == 64);

// Üçgenlerden oluşan, birden çok temas yüzeyi olabilen sabit şekil.
[[nodiscard]] inline bool is_made_of_triangles(const Shape& shape) {
    return shape.type == ShapeType::mesh || shape.type == ShapeType::terrain;
}

} // namespace wimble::physics
