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
    Vec3 forward; // unit length, not vertical
    f32 vertical_fov; // radians
    f32 aspect; // width / height
    f32 near_distance;
};

// clip[i] = dot(clip_rows[i], (world position, 1)). Reversed depth: 1 on the near plane, 0 at infinity.
struct Camera {
    Vec3 position;
    f32 clip_rows[4][4];
};

[[nodiscard]] Camera make_camera(const CameraDesc& desc);

// Turns slowly above the crowd area with side length side. Depends only on the step count.
[[nodiscard]] Camera crowd_camera(f32 side, u64 step, f32 aspect);

// Turns slowly around the S1 pyramids, all of them are in the frame from every angle. time is in steps and can be
// fractional, otherwise the camera would jump next to bodies drawn with interpolation.
[[nodiscard]] Camera physics_camera(f64 time, f32 aspect);

} // namespace wimble::viewer
