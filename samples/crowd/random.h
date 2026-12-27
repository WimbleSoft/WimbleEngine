#pragma once

#include "wimble/core/types.h"

namespace wimble::crowd {

// Durumsuz: aynı ajan ve kanal her zaman aynı sayıyı verir, çağrı sırası önemsizdir.
[[nodiscard]] inline u32 random_bits(u32 agent, u32 channel) {
    u32 h = agent * 0x9E3779B1u + channel * 0x85EBCA77u;
    h ^= h >> 16;
    h *= 0x21F0AAADu;
    h ^= h >> 15;
    h *= 0x735A2D97u;
    h ^= h >> 15;
    return h;
}

// [0, 1). 24 bit float32'ye yuvarlanmadan sığar.
[[nodiscard]] inline f32 random_unit(u32 agent, u32 channel) {
    return static_cast<f32>(random_bits(agent, channel) >> 8) * 0x1p-24f;
}

} // namespace wimble::crowd
