#include "scene.hlsli"

float4 main(float4 position : SV_Position, float3 world_position : POSITION0, nointerpolation float3 normal : NORMAL0,
            nointerpolation float3 albedo : COLOR0) : SV_Target0 {
    return float4(shade(albedo, normal, world_position), 1.0);
}
