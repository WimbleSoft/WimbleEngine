#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"

namespace wimble::physics {

inline constexpr u32 max_impact_events = 1024;
inline constexpr u32 max_friction_events = 512;

// Birim vektör 4 baytta, hatası 0,0001'in altında.
[[nodiscard]] u32 pack_direction(const Vec3& direction);
[[nodiscard]] Vec3 unpack_direction(u32 packed);

// flags
inline constexpr u16 event_on_tile = 1; // iki taraftan biri karo, onun user'ı 0

// Bu adımda en az 0,5 m/s ile yaklaşıp en az 0,05 J ile çarpan iki parça. Bütün temas yüzeyleri tek kayıttır, yer ve
// normal en çok itenindir. Yer, StepEvents::origin'e göredir.
struct ImpactEvent {
    u64 user_a; // BodyDesc::user
    u64 user_b;
    Vec3 position;
    u32 normal; // A'dan B'ye
    f32 impulse; // adımın toplamı, N s
    f32 approach_speed; // adımın başında, m/s
    f32 energy; // impulse * approach_speed / 2, J
    f32 slide_speed;
    u32 slide_direction; // B'nin A'ya göre
    u32 part_a; // şekil numarası
    u32 part_b;
    u8 material_a; // en çok yük taşıyan noktanın üçgeninin, hücresinin ya da şeklinin malzemesi
    u8 material_b;
    u16 flags;
};
static_assert(sizeof(ImpactEvent) == 64);

// En az 1 N ile basan ve 0,1 m/s kayan ya da 0,3 m/s ilerleyen iki parça.
struct FrictionEvent {
    u64 contact; // parça çiftinin anahtarı, temas sürdükçe aynı
    u64 user_a;
    u64 user_b;
    Vec3 position;
    f32 normal_force; // adımın ortalaması, N
    f32 friction_force;
    f32 slide_speed;
    f32 rolling_speed; // temas yerinin yüzeyde ilerlemesi, kayarken kayma hızıyla aynı
    u32 direction; // B'nin A'ya göre
    u8 material_a;
    u8 material_b;
    u16 flags;
    f32 duration; // kaydın aralıksız sürdüğü süre, s
};
static_assert(sizeof(FrictionEvent) == 64);

// Çift numarası sırasıyla. Sonraki adıma kadar geçerli.
struct StepEvents {
    DVec3 origin;
    const ImpactEvent* impacts;
    u32 impact_count;
    const FrictionEvent* frictions;
    u32 friction_count;
    u32 dropped_impacts; // sığmayan, enerjisi en düşük olanlar
    u32 dropped_frictions;
};

} // namespace wimble::physics
