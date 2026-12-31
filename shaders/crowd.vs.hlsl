#include "bindless.hlsli"
#include "scene.hlsli"

struct VertexOutput {
    float4 position : SV_Position;
    float3 world_position : POSITION0;
    nointerpolation float3 normal : NORMAL0;
    nointerpolation float3 albedo : COLOR0;
};

// Vertex: float3 position, float3 normal, uint part.
static const uint vertex_bytes = 28;
// 3x4 matrix, row by row.
static const uint transform_bytes = 48;
static const uint agent_bytes = 4;

// The same order as viewer::PersonPart.
static const uint part_skin = 0;
static const uint part_shirt = 1;

// [0, 1). The same agent and channel always give the same number.
float random_unit(uint agent, uint channel) {
    uint h = agent * 0x9E3779B1u + channel * 0x85EBCA77u;
    h ^= h >> 16;
    h *= 0x21F0AAADu;
    h ^= h >> 15;
    h *= 0x735A2D97u;
    h ^= h >> 15;
    return float(h >> 8) * (1.0 / 16777216.0);
}

float3 part_albedo(uint agent, uint part) {
    if (part == part_skin) {
        return lerp(float3(0.09, 0.045, 0.028), float3(0.62, 0.37, 0.26), random_unit(agent, 1));
    }
    if (part == part_shirt) {
        // Any hue is possible but the saturation is low, the colors do not shout.
        const float3 offsets = float3(0.0, 2.0 / 3.0, 1.0 / 3.0);
        const float3 hue = saturate(abs(frac(random_unit(agent, 2) + offsets) * 6.0 - 3.0) - 1.0);
        const float saturation = lerp(0.25, 0.65, random_unit(agent, 3));
        const float brightness = lerp(0.12, 0.60, random_unit(agent, 4));
        return brightness * lerp(float3(1.0, 1.0, 1.0), hue, saturation);
    }
    // Trousers: from dark denim to khaki.
    return lerp(float3(0.025, 0.035, 0.065), float3(0.17, 0.13, 0.085), random_unit(agent, 5));
}

VertexOutput main(uint vertex_id : SV_VertexID, uint instance_id : SV_InstanceID) {
    const uint vertex_offset = vertex_id * vertex_bytes;
    const float4 local_position = float4(asfloat(g_buffers[push.vertex_buffer].Load3(vertex_offset)), 1.0);
    const float3 local_normal = asfloat(g_buffers[push.vertex_buffer].Load3(vertex_offset + 12));
    const uint part = g_buffers[push.vertex_buffer].Load(vertex_offset + 24);

    const uint transform_offset = instance_id * transform_bytes;
    const float4 row0 = asfloat(g_buffers[push.transform_buffer].Load4(transform_offset));
    const float4 row1 = asfloat(g_buffers[push.transform_buffer].Load4(transform_offset + 16));
    const float4 row2 = asfloat(g_buffers[push.transform_buffer].Load4(transform_offset + 32));
    const uint agent = g_buffers[push.agent_buffer].Load(instance_id * agent_bytes);

    VertexOutput output;
    output.world_position = float3(dot(row0, local_position), dot(row1, local_position), dot(row2, local_position));
    output.position = to_clip(output.world_position);
    output.normal = float3(dot(row0.xyz, local_normal), dot(row1.xyz, local_normal), dot(row2.xyz, local_normal));
    output.albedo = part_albedo(agent, part);
    return output;
}
