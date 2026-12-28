#pragma once

#include "wimble/core/simd.h"
#include "wimble/math/mat3.h"
#include "wimble/math/vec.h"

namespace wimble::physics {

// Dışbükey gövdenin çalışma biçimi. En çok 32 köşe, buna göre en çok 60 yüz ve 90 kenar.
//
// Dizilerin sonu sekizliye doldurulur: boş köşe yuvası var olan bir köşenin kopyası, boş yüzün normali sıfır ve
// uzaklığı çok büyük, boş kenarın her değeri sıfırdır. Böylece sekizli döngüler boş yuvayı ayrıca elemez.
//
// k. kenar, 2k ve 2k + 1 yarım kenarlarıdır. Yüzlerin yarım kenarları dışarıdan bakınca saatin tersine dizilir.
struct alignas(64) Hull {
    static constexpr u32 vertex_capacity = 32;
    static constexpr u32 face_capacity = 64;
    static constexpr u32 edge_capacity = 96;

    Vec3 bounds_center;
    f32 radius; // gövde kökünden en uzak köşeye
    Vec3 bounds_extent;
    f32 inner_radius; // ağırlık merkezinden en yakın yüze
    u32 vertex_count;
    u32 face_count;
    u32 edge_count;
    f32 volume;
    Vec3 center; // ağırlık merkezi
    Mat3 inertia; // birim yoğunlukla, ağırlık merkezine göre
    f32 bounds_radius; // bounds_center'dan en uzak köşeye

    alignas(64) f32 vertices[3][vertex_capacity];
    f32 normals[3][face_capacity];
    f32 offsets[face_capacity]; // yüzün içindeki nokta için dot(normal, nokta) == offset
    f32 edge_points[3][edge_capacity];
    f32 edge_directions[3][edge_capacity]; // birim, 2k yarım kenarının yönünde
    f32 edge_left[3][edge_capacity]; // 2k'nın yüzünün normali
    f32 edge_right[3][edge_capacity]; // 2k + 1'in yüzünün normali
    f32 edge_lengths[edge_capacity];

    u8 half_edge_origin[2 * edge_capacity];
    u8 half_edge_next[2 * edge_capacity];
    u8 face_edge[face_capacity]; // yüzün bir yarım kenarı
};

// Boş yüz yuvasının uzaklığı.
inline constexpr f32 unused_face_offset = 1e30f;

template <usize N>
[[nodiscard]] Vec3 get_lane(const f32 (&values)[3][N], u32 index) {
    return {values[0][index], values[1][index], values[2][index]};
}
template <usize N>
void set_lane(f32 (&values)[3][N], u32 index, const Vec3& value) {
    values[0][index] = value.x;
    values[1][index] = value.y;
    values[2][index] = value.z;
}
// first sekizin katı olmalı.
template <usize N>
[[nodiscard]] Vec3W<f32x8> load_lanes(const f32 (&values)[3][N], u32 first) {
    return {load_aligned<f32x8>(values[0] + first), load_aligned<f32x8>(values[1] + first),
            load_aligned<f32x8>(values[2] + first)};
}
template <usize N>
void store_lanes(f32 (&values)[3][N], u32 first, const Vec3W<f32x8>& value) {
    store(values[0] + first, value.x);
    store(values[1] + first, value.y);
    store(values[2] + first, value.z);
}

// Köşeleri yazılmış gövdeye yüzleri sırayla ekler ve kenarları onlardan kurar. Boş yuvaları doldurmaz.
class HullFaceBuilder {
public:
    explicit HullFaceBuilder(Hull& hull);
    // loop, dışarıdan bakınca saatin tersine köşe numaraları. Her kenar iki yüzde, ters yönlerde geçmeli.
    void add(const u8* loop, u32 count, const Vec3& normal, f32 offset);

private:
    static constexpr u8 no_edge = 0xFF;

    Hull& hull_;
    u8 edge_between_[Hull::vertex_capacity][Hull::vertex_capacity]; // iki köşe arasındaki yarım kenar
};

// Boyutları burada denetlemez, bozuk gövdeyi World::create_body durdurur.
[[nodiscard]] Hull make_box(Vec3 half_extents);

} // namespace wimble::physics
