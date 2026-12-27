#pragma once

// Bütün kaynaklar bu dizilerdedir, shader'a yalnızca indeks gelir. Push sabitini her shader kendi yapısıyla
// register(b0)'da bildirir.
[[vk::binding(0, 0)]] ByteAddressBuffer g_buffers[] : register(t0, space1);
[[vk::binding(1, 0)]] Texture2D<float4> g_textures[] : register(t0, space2);
[[vk::binding(2, 0)]] SamplerState g_samplers[] : register(s0, space0);
