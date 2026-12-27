#include "viewer/camera.h"

#include <cmath>

namespace wimble::viewer {

namespace {

constexpr f32 pi = 3.14159265f;
constexpr f32 degree = pi / 180.0f;

constexpr f32 camera_height = 14.0f;
constexpr f32 camera_pitch = 15.0f * degree; // ufkun altına
constexpr f32 camera_fov = 50.0f * degree;
constexpr f32 camera_near = 0.1f;
// Küçük alanlarda kamera geri çekilir, yoksa ajanlar görüntünün altında kalırdı.
constexpr f32 min_orbit_radius = 30.0f;
constexpr u64 steps_per_turn = 240 * 60;

f32 dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

} // namespace

Camera make_camera(const CameraDesc& desc) {
    const Vec3& forward = desc.forward;
    // forward x (0, 1, 0)
    const f32 length = std::sqrt(forward.x * forward.x + forward.z * forward.z);
    const Vec3 right{-forward.z / length, 0.0f, forward.x / length};
    const Vec3 up = cross(right, forward);
    const f32 scale_y = 1.0f / std::tan(desc.vertical_fov * 0.5f);
    const f32 scale_x = scale_y / desc.aspect;
    return {
        desc.position,
        {
            {right.x * scale_x, right.y * scale_x, right.z * scale_x, -dot(right, desc.position) * scale_x},
            {up.x * scale_y, up.y * scale_y, up.z * scale_y, -dot(up, desc.position) * scale_y},
            // Uzak düzlem yok: derinlik near / uzaklık.
            {0.0f, 0.0f, 0.0f, desc.near_distance},
            {forward.x, forward.y, forward.z, -dot(forward, desc.position)},
        },
    };
}

Camera crowd_camera(f32 side, u64 step, f32 aspect) {
    const f32 center = side * 0.5f;
    const f32 radius = center > min_orbit_radius ? center : min_orbit_radius;
    // Tur başına bölünen tamsayı, uzun çalışmada açı duyarlılığını yitirmesin.
    const f32 angle = static_cast<f32>(step % steps_per_turn) * (2.0f * pi / static_cast<f32>(steps_per_turn));
    const f32 x = std::cos(angle);
    const f32 z = std::sin(angle);
    const f32 level = std::cos(camera_pitch);
    return make_camera({
        .position = {center + x * radius, camera_height, center + z * radius},
        .forward = {-x * level, -std::sin(camera_pitch), -z * level},
        .vertical_fov = camera_fov,
        .aspect = aspect,
        .near_distance = camera_near,
    });
}

} // namespace wimble::viewer
