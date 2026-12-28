#pragma once

#include "wimble/core/types.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/hull.h"

// Dönmeden, düz bir yolda giden nokta ya da dışbükey cismin tek bir şekle ilk değdiği yer. Hesap 64 bitte: 200 m'lik
// zeminle 5 cm'lik kol arasında 32 bit milimetreyi tutmaz.
namespace wimble::physics {

// Noktaların kabuğu, çevresinde radius kadar payla: kürede bir, kapsülde iki nokta, gövdede köşeler.
struct Caster {
    DVec3 start; // dünyada
    DVec3 direction; // birim
    f64 length;
    u32 point_count;
    f64 radius;
    DVec3 center; // üçgenin hangi yanında olduğuna buradan bakılır; bu ve sonrakiler start'a göre
    DVec3 lower; // yarıçapla birlikte
    DVec3 upper;
    // Hızlı cismin denetimi: başlarken radius'tan yakın olan yüzeye yarı yolda durur. Üstünde kayan cisim takılmaz,
    // sokulan da hiç geçemez.
    bool shrinks;
    DVec3 points[Hull::vertex_capacity];
};

// Yarıçap 0 ise ışın. direction birim olmalı.
[[nodiscard]] Caster cast_sphere(const DVec3& start, const DVec3& direction, f64 length, f64 radius);
// type küre, kapsül ya da gövde. Yarıçaplar şekildeki, rotation birim olmalı.
[[nodiscard]] Caster cast_shape(ShapeType type, const RoundShape& round, const Hull* hull, const DVec3& start,
                                const Quat& rotation, const DVec3& direction, f64 length);

struct SurfaceHit {
    f64 distance;
    DVec3 position; // dünyada, şeklin yüzeyinde
    DVec3 normal; // şekilden dışarı; içeride başladıysa yönün tersi
    u32 triangle; // üçgenlerden oluşan şekilde
};

// limit'ten uzak olmayan ilk değme. Şeklin içinde başlayan 0 uzaklıkta değer. Üçgenler tek yüzlüdür: yalnızca önden
// gelen değer. record, şeklin gövdesininki.
[[nodiscard]] bool cast(const Caster& caster, const Shape& shape, const BodyRecord& record, f64 limit,
                        SurfaceHit& hit);
// caster durduğu yerde şekle değiyor mu. Üçgenlerin iki yüzü de sayılır, modelin içi boştur.
[[nodiscard]] bool is_touching(const Caster& caster, const Shape& shape, const BodyRecord& record);

} // namespace wimble::physics
