#pragma once

#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

// Test, ölçüm ve görüntüleyicinin ortak sahneleri.
namespace samples::physics {

// Sahnenin cisimlerini alan: fizik dünyasının kendisi ya da onları entity yapan bir çağıran. body.shapes yalnızca çağrı
// boyunca, içindeki gövdeler (Hull) program boyunca yaşar.
class BodySink {
public:
    using Add = void (*)(void* context, const wimble::physics::BodyDesc& body);

    BodySink(wimble::physics::World& world); // yer yoksa WIMBLE_CHECK
    BodySink(void* context, Add add) : context_(context), add_(add) {}
    void add(const wimble::physics::BodyDesc& body) const { add_(context_, body); }

private:
    void* context_;
    Add add_;
};

// S1: üst yüzü y = 0'da duran bir zemin ve üstünde, tabanı base kutuluk piramitler. Kutular 1 m, komşuları birbirine
// tam değer. S1'in kendisi 36 piramit ve 10 kutuluk taban, 1.980 kutu. Önce zemin, sonra kutular piramit piramit,
// alttan üste eklenir; dünya boşsa numaralar 0'dan başlar.
void build_pyramids(const BodySink& world, wimble::u32 pyramids, wimble::u32 base);

// Yalnızca build_pyramids ile kurulmuş dünyada, aynı sayılarla ve adımlar arasında: her piramidin alt sırası yandan,
// z yönünde 20 m/s ile çekilir ve üsttekiler yıkılır.
void topple_pyramids(wimble::physics::World& world, wimble::u32 pyramids, wimble::u32 base);

// Yalnızca tabanı 10 kutuluk piramitlerle kurulmuş dünyada ve adımlar arasında: piramitlerin önünden, -z yönünde 60 m/s
// ile giden 500 kg'lık küpler ekler. Ortadaki dört sütunun en öndeki piramitlerine gider, numaraları sonuncu kutudan
// sürer. front_z o piramitlerin ön yüzüdür, varsayılanı S1'inki.
inline constexpr wimble::u32 thrown_box_count = 4;
inline constexpr wimble::f32 thrown_box_half_size = 1.0f;
void throw_boxes(const BodySink& world, wimble::f64 front_z = 8.0);

// Bütün cisimler uyuyana ya da most_steps adım atılana kadar ilerletir. Dönen: atılan adım.
wimble::u32 run_until_asleep(wimble::physics::World& world, wimble::JobSystem& jobs, wimble::u32 most_steps);

// S5'in cisimleri: bir zemin, uyuyan 10 kutuluk piramitler (en çok 2.000) ve aralarındaki koridorlarda
// hiç durmadan yuvarlanan küreler (en çok 10). Hareketli sınırı bütün kutuları birden almaz: öbek öbek eklenir ve
// uyutulurlar. S5'in kendisi 2.000 piramit ve 10 küre, varsayılan sınırlarla.
//
// has_ground ise zemin gövdesi konmaz: üst yüzü y = 0'daki zemini çağıran karolarla vermiştir.
void build_sleeping_field(wimble::physics::World& world, wimble::JobSystem& jobs, wimble::u32 piles, wimble::u32 balls,
                          bool has_ground = false);

// Yalnızca S1'in, yıkılmış hali ve atılan kutular da dahil, sığacağı kadar bellek, uyku kapalı.
[[nodiscard]] wimble::physics::WorldDesc pyramid_world();

} // namespace samples::physics
