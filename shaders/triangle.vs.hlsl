#include "bindless.hlsli"

struct Push {
    uint vertex_buffer;
};
[[vk::push_constant]] ConstantBuffer<Push> push : register(b0);

struct VertexOutput {
    float4 position : SV_Position;
    float3 color : COLOR0;
};

// Vertex: float2 position, float3 color.
static const uint vertex_bytes = 20;

VertexOutput main(uint vertex_id : SV_VertexID) {
    const uint offset = vertex_id * vertex_bytes;
    VertexOutput output;
    output.position = float4(asfloat(g_buffers[push.vertex_buffer].Load2(offset)), 0.0, 1.0);
    output.color = asfloat(g_buffers[push.vertex_buffer].Load3(offset + 8));
    return output;
}
