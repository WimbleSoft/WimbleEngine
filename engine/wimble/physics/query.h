#pragma once

#include "wimble/core/types.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/types.h"

// World'ün sorguları. Adım sürmezken her thread'den aynı anda çağrılabilir, dünyayı değiştirmez, bellek ayırmazlar.
namespace wimble::physics {

// mask: hangi türden gövdelere bakılacağı. Karolar sabittir.
inline constexpr u32 query_fixed = 1u << static_cast<u32>(BodyType::fixed);
inline constexpr u32 query_kinematic = 1u << static_cast<u32>(BodyType::kinematic);
inline constexpr u32 query_dynamic = 1u << static_cast<u32>(BodyType::dynamic);
inline constexpr u32 query_all = query_fixed | query_kinematic | query_dynamic;

// Bundan uzağı aranmaz, sonsuz da buna iner.
inline constexpr f32 max_query_distance = 1e6f;

// Yön birim olmak zorunda değil, uzaklık hep metredir. Yönü sıfır, uzaklığı eksi ya da bir sayısı NaN olan sorgu
// hiçbir şeye değmez.
struct Ray {
    DVec3 origin{};
    Vec3 direction{};
    f32 max_distance = max_query_distance;
    u32 mask = query_all;
};

// Küre, kapsül ya da gövde. Kapsül kendi Y eksenindedir. Gövde sorgu bitene kadar yaşamalı.
struct QueryShape {
    ShapeType type = ShapeType::sphere;
    f32 radius = 0.0f;
    f32 half_height = 0.0f;
    const Hull* hull = nullptr;
    Quat rotation{0.0f, 0.0f, 0.0f, 1.0f};
};

struct SweepQuery {
    QueryShape shape;
    DVec3 position{}; // şeklin kökü, başlangıçta
    Vec3 direction{};
    f32 max_distance = max_query_distance;
    u32 mask = query_all;
};

struct OverlapQuery {
    QueryShape shape;
    DVec3 position{};
    u32 mask = query_all;
};

// İlk değilen yer. Eşit uzaklıkta küçük numaralı gövde kazanır, karolar en sondadır. Dışbükey bir şeklin içinde
// başlayan sorgu ona 0 uzaklıkta değer, normali yönün tersidir. Üçgen modeller ve arazi tek yüzlüdür: arkadan gelen
// içlerinden geçer.
struct Hit {
    BodyId body; // karoda geçersiz kimlik
    DVec3 position{}; // değilen şeklin yüzeyinde
    Vec3 normal{}; // değilen şekilden dışarı
    f32 distance = 0.0f; // başlangıçtan, süpürmede şeklin kökünün aldığı yol
    u8 material = 0; // değilen üçgenin, hücrenin ya da şeklin malzemesi
    bool hit = false;
};

} // namespace wimble::physics
