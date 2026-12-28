#pragma once

#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

// Test, ölçüm ve görüntüleyicinin ortak sahneleri.
namespace samples::physics {

// S1: üst yüzü y = 0'da duran bir zemin ve üstünde, tabanı base kutuluk piramitler. Kutular 1 m, komşuları birbirine
// tam değer. S1'in kendisi 36 piramit ve 10 kutuluk taban, 1.980 kutu. Önce zemin, sonra kutular piramit piramit,
// alttan üste eklenir; dünya boşsa numaralar 0'dan başlar.
void build_pyramids(wimble::physics::World& world, wimble::u32 pyramids, wimble::u32 base);

// Yalnızca build_pyramids ile kurulmuş dünyada, aynı sayılarla ve adımlar arasında: her piramidin alt sırası yandan,
// z yönünde 20 m/s ile çekilir ve üsttekiler yıkılır.
void topple_pyramids(wimble::physics::World& world, wimble::u32 pyramids, wimble::u32 base);

// Yalnızca tabanı 10 kutuluk piramitlerle kurulmuş dünyada ve adımlar arasında: S1'in önünden, -z yönünde 60 m/s ile
// giden 500 kg'lık küpler ekler. Ortadaki dört sütunun en öndeki piramitlerine gider, numaraları sonuncu kutudan sürer.
inline constexpr wimble::u32 thrown_box_count = 4;
inline constexpr wimble::f32 thrown_box_half_size = 1.0f;
void throw_boxes(wimble::physics::World& world);

// Yalnızca S1'in, yıkılmış hali ve atılan kutular da dahil, sığacağı kadar bellek, uyku kapalı.
[[nodiscard]] wimble::physics::WorldDesc pyramid_world();

} // namespace samples::physics
