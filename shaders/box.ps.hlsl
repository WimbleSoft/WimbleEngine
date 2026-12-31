#include "scene.hlsli"

static const float edge_width = 0.05; // meters
static const float edge_darkness = 0.5;
static const float3 glow_color = float3(0.9, 0.3, 0.05);

float4 main(float4 position : SV_Position, float3 world_position : POSITION0, nointerpolation float3 normal : NORMAL0,
            nointerpolation float3 albedo : COLOR0, float2 face_position : TEXCOORD0,
            nointerpolation float2 face_half : TEXCOORD1, nointerpolation float glow : TEXCOORD2) : SV_Target0 {
    const float2 to_edges = face_half - abs(face_position);
    const float to_edge = min(to_edges.x, to_edges.y);
    // The line is spread over at least one pixel and fades accordingly, it does not flicker in the distance.
    const float2 widths = fwidth(face_position);
    const float drawn_width = edge_width + max(widths.x, widths.y);
    const float darkness = edge_darkness * edge_width / drawn_width * (1.0 - smoothstep(0.0, drawn_width, to_edge));
    const float3 lit = shade(albedo * (1.0 - darkness), normal, world_position);
    return float4(lit + glow * glow_color, 1.0);
}
