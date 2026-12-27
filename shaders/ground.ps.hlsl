#include "scene.hlsli"

static const float grid_spacing = 10.0; // metre
static const float line_width = 0.012; // aralığın oranı, 12 cm
static const float3 ground_albedo = float3(0.200, 0.205, 0.185);
static const float3 line_albedo = float3(0.265, 0.270, 0.250);

// 0 ile 1 arası. Çizgi bir pikselden incelince genişletilip soldurulur, aralık bir pikselden küçülünce ortalama
// örtmeye iner. Böylece uzakta titremez.
float grid_coverage(float2 plane_position) {
    const float2 cell = plane_position / grid_spacing;
    const float2 pixel = max(float2(length(float2(ddx(cell.x), ddy(cell.x))), length(float2(ddx(cell.y), ddy(cell.y)))),
                             1e-6);
    const float2 drawn_width = clamp(float2(line_width, line_width), pixel, 0.5);
    const float2 softness = pixel * 1.5;
    const float2 from_line = 1.0 - abs(frac(cell) * 2.0 - 1.0); // çizgide 0, iki çizginin ortasında 1
    float2 coverage = 1.0 - smoothstep(drawn_width - softness, drawn_width + softness, from_line);
    coverage *= saturate(line_width / drawn_width);
    coverage = lerp(coverage, float2(line_width, line_width), saturate(pixel * 2.0 - 1.0));
    return lerp(coverage.x, 1.0, coverage.y);
}

float4 main(float4 position : SV_Position, float3 world_position : POSITION0) : SV_Target0 {
    const float3 albedo = lerp(ground_albedo, line_albedo, grid_coverage(world_position.xz));
    return float4(shade(albedo, float3(0.0, 1.0, 0.0), world_position), 1.0);
}
