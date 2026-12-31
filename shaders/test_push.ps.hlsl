// 128 bytes, all that is allowed. Not an array: an array cannot be indexed in DX12 root constants.
struct Push {
    float4 color0;
    float4 color1;
    float4 color2;
    float4 color3;
    float4 color4;
    float4 color5;
    float4 color6;
    float4 color7;
};
[[vk::push_constant]] ConstantBuffer<Push> push : register(b0);

// The screen is eight vertical stripes, each showing its own color.
float4 main(float4 position : SV_Position, float2 uv : TEXCOORD0) : SV_Target0 {
    const float4 colors[8] = {push.color0, push.color1, push.color2, push.color3,
                              push.color4, push.color5, push.color6, push.color7};
    return colors[min(uint(uv.x * 8.0), 7u)];
}
