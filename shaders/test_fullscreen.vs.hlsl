struct VertexOutput {
    float4 position : SV_Position;
    float2 uv : TEXCOORD0;
};

// A single triangle that covers the screen. The zero of uv is at the top left.
VertexOutput main(uint vertex_id : SV_VertexID) {
    const float2 corner = float2(vertex_id == 1 ? 3.0 : -1.0, vertex_id == 2 ? 3.0 : -1.0);
    VertexOutput output;
    output.position = float4(corner, 0.0, 1.0);
    output.uv = float2(corner.x * 0.5 + 0.5, 0.5 - corner.y * 0.5);
    return output;
}
