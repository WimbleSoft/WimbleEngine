#include "bindless.hlsli"
#include "scene.hlsli"

// The positions are relative to the camera: the camera in push stays at the origin, and the fog distance still comes
// out right.
struct VertexOutput {
    float4 position : SV_Position;
    float3 world_position : POSITION0;
    nointerpolation float3 normal : NORMAL0;
    nointerpolation float3 albedo : COLOR0;
    float2 face_position : TEXCOORD0; // from the middle of the face, meters
    nointerpolation float2 face_half : TEXCOORD1;
    nointerpolation float glow : TEXCOORD2;
};

// viewer::BoxInstance: 3x4 matrix row by row, float3 half extents, uint color.
static const uint instance_bytes = 64;

static const float3 axes[3] = {float3(1.0, 0.0, 0.0), float3(0.0, 1.0, 0.0), float3(0.0, 0.0, 1.0)};

// The two triangles of a face, counterclockwise seen from the +axis.
static const float2 corners[6] = {
    float2(-1.0, -1.0), float2(1.0, -1.0), float2(1.0, 1.0),
    float2(-1.0, -1.0), float2(1.0, 1.0), float2(-1.0, 1.0),
};

VertexOutput main(uint vertex_id : SV_VertexID, uint instance_id : SV_InstanceID) {
    const uint offset = instance_id * instance_bytes;
    const float4 row0 = asfloat(g_buffers[push.transform_buffer].Load4(offset));
    const float4 row1 = asfloat(g_buffers[push.transform_buffer].Load4(offset + 16));
    const float4 row2 = asfloat(g_buffers[push.transform_buffer].Load4(offset + 32));
    const float3 half_size = asfloat(g_buffers[push.transform_buffer].Load3(offset + 48));
    const uint color = g_buffers[push.transform_buffer].Load(offset + 60);

    const uint face = vertex_id / 6;
    const bool high = (face & 1) != 0;
    const uint axis = face >> 1;
    const float3 out_axis = axes[axis];
    const float3 u_axis = axes[(axis + 1) % 3];
    const float3 v_axis = axes[(axis + 2) % 3];
    // On the opposite face u and v swap, otherwise it would face inward.
    const float2 corner = high ? corners[vertex_id % 6] : corners[vertex_id % 6].yx;
    const float3 local_normal = high ? out_axis : -out_axis;
    const float4 local_position = float4((local_normal + u_axis * corner.x + v_axis * corner.y) * half_size, 1.0);

    VertexOutput output;
    output.world_position = float3(dot(row0, local_position), dot(row1, local_position), dot(row2, local_position));
    output.position = to_clip(output.world_position);
    output.normal = float3(dot(row0.xyz, local_normal), dot(row1.xyz, local_normal), dot(row2.xyz, local_normal));
    // The square root is stored so that 8 bits are enough for dark tones.
    const float3 root = float3(color & 0xFF, (color >> 8) & 0xFF, (color >> 16) & 0xFF) / 255.0;
    output.albedo = root * root;
    output.glow = (color >> 24) / 255.0;
    output.face_half = float2(dot(half_size, u_axis), dot(half_size, v_axis));
    output.face_position = corner * output.face_half;
    return output;
}
