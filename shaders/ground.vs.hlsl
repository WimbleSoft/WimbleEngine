#include "scene.hlsli"

struct VertexOutput {
    float4 position : SV_Position;
    float3 world_position : POSITION0;
};

// Follows the camera. Its edge is at the distance where the fog covers it completely, it is not visible.
static const float half_size = 4000.0;

// Counterclockwise seen from above, xz.
static const float2 corners[6] = {
    float2(-1.0, -1.0), float2(-1.0, 1.0), float2(1.0, 1.0),
    float2(-1.0, -1.0), float2(1.0, 1.0), float2(1.0, -1.0),
};

VertexOutput main(uint vertex_id : SV_VertexID) {
    const float2 place = push.camera_position.xz + corners[vertex_id] * half_size;
    VertexOutput output;
    output.world_position = float3(place.x, 0.0, place.y);
    output.position = to_clip(output.world_position);
    return output;
}
