#pragma once

#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

// Test, ölçüm ve görüntüleyicinin ortak sahneleri.
namespace samples::physics {

// S1: üst yüzü y = 0'da duran bir zemin ve üstünde, tabanı base kutuluk piramitler. Kutular 1 m, komşuları birbirine
// tam değer. S1'in kendisi 36 piramit ve 10 kutuluk taban, 1.980 kutu. Önce zemin, sonra kutular piramit piramit,
// alttan üste eklenir; dünya boşsa numaralar 0'dan başlar.
void build_pyramids(wimble::physics::World& world, wimble::u32 pyramids, wimble::u32 base);

// Yalnızca S1'in sığacağı kadar bellek, uyku kapalı.
[[nodiscard]] wimble::physics::WorldDesc pyramid_world();

} // namespace samples::physics
