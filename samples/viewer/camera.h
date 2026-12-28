#pragma once

#include "wimble/core/types.h"

namespace wimble::viewer {

struct Vec3 {
    f32 x;
    f32 y;
    f32 z;
};

struct CameraDesc {
    Vec3 position;
    Vec3 forward; // birim uzunlukta, dikey değil
    f32 vertical_fov; // radyan
    f32 aspect; // genişlik / yükseklik
    f32 near_distance;
};

// clip[i] = dot(clip_rows[i], (dünya konumu, 1)). Ters derinlik: yakın düzlemde 1, sonsuzda 0.
struct Camera {
    Vec3 position;
    f32 clip_rows[4][4];
};

[[nodiscard]] Camera make_camera(const CameraDesc& desc);

// Kenarı side olan kalabalık alanının üstünde yavaşça döner. Yalnızca adım sayısına bağlıdır.
[[nodiscard]] Camera crowd_camera(f32 side, u64 step, f32 aspect);

// S1 piramitlerinin çevresinde yavaşça döner, hepsi her açıdan karenin içindedir. time adım cinsindendir ve kesirli
// olabilir, yoksa ara değerle çizilen cisimlerin yanında kamera sıçrardı.
[[nodiscard]] Camera physics_camera(f64 time, f32 aspect);

} // namespace wimble::viewer
