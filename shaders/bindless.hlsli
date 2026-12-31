#pragma once

// All resources are in these arrays, a shader only gets an index. Each shader declares the push constant with its own
// struct at register(b0). If the index changes within a draw it is wrapped in NonUniformResourceIndex.
[[vk::binding(0, 0)]] ByteAddressBuffer g_buffers[] : register(t0, space1);
[[vk::binding(1, 0)]] Texture2D<float4> g_textures[] : register(t0, space2);
[[vk::binding(2, 0)]] SamplerState g_samplers[] : register(s0, space0);

// The same order as gpu::Sampler.
static const uint sampler_linear_clamp = 0;
