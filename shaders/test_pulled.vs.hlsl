#include "bindless.hlsli"

struct Push {
    uint2 vertex_buffers; // chosen by the instance number
};
[[vk::push_constant]] ConstantBuffer<Push> push : register(b0);

struct VertexOutput {
    float4 position : SV_Position;
    float3 color : COLOR0;
};

// Vertex: float3 position, float3 color.
static const uint vertex_bytes = 24;

VertexOutput main(uint vertex_id : SV_VertexID, uint instance_id : SV_InstanceID) {
    const uint buffer_index = instance_id == 0 ? push.vertex_buffers.x : push.vertex_buffers.y;
    const uint offset = vertex_id * vertex_bytes;
    VertexOutput output;
    output.position = float4(asfloat(g_buffers[NonUniformResourceIndex(buffer_index)].Load3(offset)), 1.0);
    output.color = asfloat(g_buffers[NonUniformResourceIndex(buffer_index)].Load3(offset + 12));
    return output;
}
