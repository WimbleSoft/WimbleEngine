#pragma once

#include "wimble/core/types.h"
#include "wimble/gpu/types.h"

namespace wimble::viewer {

// The target is cleared to this color, and the fog blends into it.
inline constexpr gpu::Color outdoor_sky_color{0.36f, 0.50f, 0.68f, 1.0f};

// Exactly the Push in scene.hlsli.
struct ScenePush {
    f32 clip_rows[4][4];
    f32 camera_position[3];
    u32 vertex_buffer;
    f32 sky_color[3];
    u32 transform_buffer;
    u32 agent_buffer;
};
static_assert(sizeof(ScenePush) == 100 && sizeof(ScenePush) <= gpu::max_push_bytes);

} // namespace wimble::viewer
