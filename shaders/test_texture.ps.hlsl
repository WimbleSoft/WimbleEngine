#include "bindless.hlsli"

struct Push {
    uint texture_index;
};
[[vk::push_constant]] ConstantBuffer<Push> push : register(b0);

float4 main(float4 position : SV_Position, float2 uv : TEXCOORD0) : SV_Target0 {
    return g_textures[push.texture_index].Sample(g_samplers[sampler_linear_clamp], uv);
}
