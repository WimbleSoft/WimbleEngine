#pragma once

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
struct alignas(64) SolverBody {
    static constexpr u32 has_gravity = 1;

    Vec3 velocity;
    Vec3 angular_velocity;
    Vec3 delta_position; // adımın başından beri
    u32 flags;
    Quat delta_rotation;
};
static_assert(sizeof(SolverBody) == 64);

// Adım boyunca değişmeyenler.
struct alignas(64) Body {
    u32 generation; // tekse gövde yaşıyor
    u32 awake_index; // sabit gövdede no_index
    u32 first_shape;
    f32 inverse_mass; // hareketli değilse 0
    f32 inverse_inertia[6]; // xx, yy, zz, xy, xz, yz, gövdenin eksenlerinde
    Vec3 center; // kayıttaki konumun köke göre yeri
    BodyType type;
};
static_assert(sizeof(Body) == 64);

struct alignas(64) Shape {
    const Hull* hull;
    Vec3 offset; // kayıttaki konuma göre
    Quat rotation;
    u32 body;
    u32 next; // gövdenin sonraki şekli ya da no_index
    f32 radius; // kayıttaki konumdan en uzak noktaya
    Material material;
};
static_assert(sizeof(Shape) == 64);

} // namespace wimble::physics
