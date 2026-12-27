#pragma once

#include "wimble/core/types.h"
#include "wimble/ecs/world.h"

namespace wimble::test {

// Testlerin ortak bileşenleri. Dolgu baytı olan yok, özet bütün baytlara bakar.
struct Id {
    u64 value;
};
struct Number {
    u64 value;
};
struct Position {
    f32 x;
    f32 z;
};
struct Velocity {
    f32 x;
    f32 z;
};
struct Bytes3 {
    u8 values[3];
};
struct Aligned {
    alignas(64) u8 values[64];
};
struct Large {
    u32 values[750]; // chunk'a birkaç tane sığar
};
struct Huge {
    u8 values[9000]; // chunk'a bir tane sığar
};
struct Tag {};
struct OtherTag {};

// Her testin başında çağrılır, tekrarı zararsızdır.
void register_components();

// Chunk sırasıyla entity tutamaçları ve bileşen baytları.
[[nodiscard]] u64 digest(const World& world);

// Entity tablosu ile chunk satırları birbirini gösteriyor mu, sayılar tutuyor mu, boş chunk kalmış mı.
void require_consistent(const World& world);

// Çocuk süreç WIMBLE_CHECK ile kapanmalı ve stderr'e message'ı yazmalı.
void require_child_check(const char* name, const char* message);

} // namespace wimble::test
