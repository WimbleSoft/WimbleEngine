#include "support/test.h"
#include "viewer/camera.h"

#include <cmath>

using namespace wimble;
using viewer::Camera;
using viewer::Vec3;

namespace {

// From clip space to the screen: x to the right, y up, both [-1, 1]. w is the distance in front of the camera.
struct Projected {
    f32 x;
    f32 y;
    f32 depth;
    f32 w;
};

Projected project(const Camera& camera, const Vec3& point) {
    f32 clip[4] = {};
    for (int i = 0; i < 4; ++i) {
        const f32* const row = camera.clip_rows[i];
        clip[i] = row[0] * point.x + row[1] * point.y + row[2] * point.z + row[3];
    }
    return {clip[0] / clip[3], clip[1] / clip[3], clip[2] / clip[3], clip[3]};
}

bool is_close(f32 a, f32 b) {
    return std::fabs(a - b) < 1e-4f;
}

constexpr f32 right_angle = 1.57079633f;

} // namespace

TEST_CASE(camera_projects_known_points) {
    // The vertical field of view is 90 degrees: at 10 m the half height of the screen is 10 m, the half width 20 m.
    const Camera camera = viewer::make_camera({.position = {3.0f, 4.0f, 5.0f},
                                               .forward = {0.0f, 0.0f, -1.0f},
                                               .vertical_fov = right_angle,
                                               .aspect = 2.0f,
                                               .near_distance = 0.5f});
    const Projected center = project(camera, {3.0f, 4.0f, -5.0f});
    REQUIRE(is_close(center.x, 0.0f) && is_close(center.y, 0.0f));
    REQUIRE(is_close(center.w, 10.0f) && is_close(center.depth, 0.05f));
    const Projected up_right = project(camera, {13.0f, 9.0f, -5.0f});
    REQUIRE(is_close(up_right.x, 0.5f) && is_close(up_right.y, 0.5f));

    // When looking toward +X the right side is +Z.
    const Camera turned = viewer::make_camera({.position = {3.0f, 4.0f, 5.0f},
                                               .forward = {1.0f, 0.0f, 0.0f},
                                               .vertical_fov = right_angle,
                                               .aspect = 2.0f,
                                               .near_distance = 0.5f});
    const Projected side = project(turned, {13.0f, 4.0f, 15.0f});
    REQUIRE(is_close(side.x, 0.5f) && is_close(side.y, 0.0f));
}

TEST_CASE(camera_depth_is_reversed) {
    const Camera camera = viewer::make_camera({.position = {0.0f, 0.0f, 0.0f},
                                               .forward = {0.0f, 0.0f, -1.0f},
                                               .vertical_fov = right_angle,
                                               .aspect = 1.0f,
                                               .near_distance = 0.1f});
    REQUIRE(is_close(project(camera, {0.0f, 0.0f, -0.1f}).depth, 1.0f));
    const f32 near_depth = project(camera, {0.0f, 0.0f, -10.0f}).depth;
    const f32 far_depth = project(camera, {0.0f, 0.0f, -10'000.0f}).depth;
    REQUIRE_GT(near_depth, far_depth);
    REQUIRE_GT(far_depth, 0.0f);
}

TEST_CASE(camera_circles_above_the_crowd) {
    for (const f32 side : {1.5f, 141.0f, 447.0f, 1414.0f}) {
        for (const u64 step : {u64{0}, u64{1000}, u64{5000}, u64{14'399}}) {
            const Camera camera = viewer::crowd_camera(side, step, 16.0f / 9.0f);
            REQUIRE(camera.position.y >= 12.0f && camera.position.y <= 20.0f);
            // The middle of the area is inside the frame, and looking up from the middle is up on the screen too.
            const Projected ground = project(camera, {side * 0.5f, 0.0f, side * 0.5f});
            const Projected above = project(camera, {side * 0.5f, 2.0f, side * 0.5f});
            REQUIRE_GT(ground.w, 0.0f);
            REQUIRE(std::fabs(ground.x) < 0.01f && std::fabs(ground.y) < 1.0f);
            REQUIRE_GT(above.y, ground.y);

            const Camera next = viewer::crowd_camera(side, step + 1, 16.0f / 9.0f);
            const f32 moved = std::hypot(next.position.x - camera.position.x, next.position.z - camera.position.z);
            REQUIRE_GT(moved, 0.0f);
            REQUIRE_LT(moved, 0.5f);
        }
    }
}
