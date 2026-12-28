#include "scene.hlsli"

static const float edge_width = 0.05; // metre
static const float edge_darkness = 0.5;

float4 main(float4 position : SV_Position, float3 world_position : POSITION0, nointerpolation float3 normal : NORMAL0,
            nointerpolation float3 albedo : COLOR0, float2 face_position : TEXCOORD0,
            nointerpolation float2 face_half : TEXCOORD1) : SV_Target0 {
    const float2 to_edges = face_half - abs(face_position);
    const float to_edge = min(to_edges.x, to_edges.y);
    // Çizgi en az bir piksele yayılır ve o kadar soluklaşır, uzakta titremez.
    const float2 widths = fwidth(face_position);
    const float drawn_width = edge_width + max(widths.x, widths.y);
    const float darkness = edge_darkness * edge_width / drawn_width * (1.0 - smoothstep(0.0, drawn_width, to_edge));
    return float4(shade(albedo * (1.0 - darkness), normal, world_position), 1.0);
}
