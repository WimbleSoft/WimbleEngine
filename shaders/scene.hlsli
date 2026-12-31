#pragma once

// Exactly the ScenePush in scene_push.h. The crowd, the boxes and the ground use the same constants.
struct Push {
    float4 clip_rows[4];
    float3 camera_position;
    uint vertex_buffer;
    float3 sky_color;
    uint transform_buffer;
    uint agent_buffer;
};
[[vk::push_constant]] ConstantBuffer<Push> push : register(b0);

static const float3 sun_direction = float3(0.48, 0.80, 0.36); // towards the sun, unit length
static const float3 sun_light = float3(0.95, 0.88, 0.76);
static const float3 ambient_from_sky = float3(0.30, 0.36, 0.45);
static const float3 ambient_from_ground = float3(0.16, 0.14, 0.12);
static const float fog_distance = 450.0; // at this distance about two thirds of the color is fog

float4 to_clip(float3 world_position) {
    const float4 position = float4(world_position, 1.0);
    return float4(dot(push.clip_rows[0], position), dot(push.clip_rows[1], position),
                  dot(push.clip_rows[2], position), dot(push.clip_rows[3], position));
}

// In linear space. The target is sRGB, the graphics card converts when writing.
float3 shade(float3 albedo, float3 normal, float3 world_position) {
    const float3 ambient = lerp(ambient_from_ground, ambient_from_sky, normal.y * 0.5 + 0.5);
    const float3 lit = albedo * (sun_light * saturate(dot(normal, sun_direction)) + ambient);
    // It is squared: near things stay clear and the horizon blends completely into the sky.
    const float haze = length(world_position - push.camera_position) / fog_distance;
    return lerp(lit, push.sky_color, 1.0 - exp(-haze * haze));
}
