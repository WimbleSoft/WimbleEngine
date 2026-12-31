#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/contacts.h"
#include "wimble/physics/lanes.h"

namespace wimble::physics {

template <class W>
struct ContactBatchPoint {
    Vec3W<W> arm_a; // cross(r_a, normal)
    Vec3W<W> arm_b;
    W separation; // adımın başında
    W mass; // boş noktada 0
    W impulse;
};

// Sekiz yüzey. Alt adımlarda değişmeyen her şey prepare_contacts'te bir kez hesaplanır, impulslar burada birikir.
// Boş şeridin gövdeleri 0. gövde, kütleleri ve impulsları 0'dır.
//
// Noktaların normali ortaktır, bu yüzden aralarındaki etki altı sayıdır (coupling): çözerken gövde hızları nokta
// başına değil, yüzey başına bir kez değişir.
//
// Taşma kümesinin grubunda bir gövde n şeritte birden geçebilir. O zaman gövde n eşit parçaya bölünmüş sayılır: her
// şerit kütlesi n'de bir olan bir parçayı çözer, sonunda parçaların hızı ortalanır. Toplam impuls aynen gövdeye geçer
// ve şeritler, birbirini görmeden aynı yükü n kez taşımaz.
template <class W>
struct alignas(64) ContactBatch {
    // Yuva: 0-7 A tarafının şeritleri, 8-15 B tarafının.
    [[nodiscard]] u32 body_at(u32 place) const { return place < 8 ? body_a[place] : body_b[place - 8]; }

    u32 body_a[8];
    u32 body_b[8];
    u8 writes_a; // gövdesi hareketli olan şeritler, öbür gövdeler yazılmaz
    u8 writes_b;
    u8 bouncy_lanes;
    bool repeats_bodies;
    f32 inverse_dt; // 1 / alt adım
    u8 sharers[16]; // repeats_bodies ise: gövdenin geçtiği yuva sayısı, ilk yuvasında; öbürlerinde 0

    Vec3W<W> normal; // A'dan B'ye
    W inverse_mass_a;
    W inverse_mass_b;
    SymmetricW<W> inverse_inertia_a;
    SymmetricW<W> inverse_inertia_b;
    W bias_rate;
    W deep_rate; // sabit cisimle 0
    W mass_scale;
    W impulse_scale;
    Vec3W<W> center_a; // sürtünme noktası, gövdelerin merkezinden; değen yüzeyde ikisi aynı dünya noktasıdır
    Vec3W<W> center_b;
    ContactBatchPoint<W> points[4];
    W coupling[6]; // 01, 02, 03, 12, 13, 23

    Vec3W<W> tangent; // öbürü cross(normal, tangent)
    W friction;
    W friction_mass[3]; // 2x2 simetrik matris: 11, 12, 22
    W friction_impulse[2];
    W twist_limit; // normal impuls başına en büyük burulma impulsu
    W twist_mass;
    W twist_impulse;
    W total_impulse; // normal, bütün noktaların ve alt adımların toplamı; hazırlamadan sonra 0'lanır

    // Yalnızca bouncy_lanes 0 değilse okunur.
    W restitution;
    W approach_speed[4]; // adımın başında, yaklaşırken eksi
    W largest_impulse[4];
};
static_assert(sizeof(ContactBatch<f32x8>) == sizeof(ContactBatch<f32x8_ref>));

struct Softness {
    f32 bias_rate;
    f32 mass_scale;
    f32 impulse_scale;
};
[[nodiscard]] Softness make_softness(f32 hertz, f32 damping, f32 dt);

struct ContactSources {
    const BodyRecord* records; // adımın başındaki kopya
    const BodyInertia* inertias;
    const u32* solver_index; // gövde numarasından çözücü gövdesine
    Softness between_dynamic;
    Softness with_fixed;
    f32 inverse_dt;
    const Material* materials; // dünyanın tablosu
    f32 deep_rate; // iki hareketli arasında, deep_contact'ten derindeki kısma eklenen bias_rate
};

// batches, rengin ilk grubu; begin ve end o renkteki gruplardır.
template <class W>
void prepare_contacts(const ContactSources& sources, const ContactSet& contacts, const ContactColor& color,
                      ContactBatch<W>* batches, u32 begin, u32 end);
template <class W>
void store_impulses(ContactSet& contacts, const ContactColor& color, const ContactBatch<W>* batches, u32 begin, u32 end);

// Aynı anda çalışan aralıklar aynı renkten olmalı.
template <class W>
void warm_start_contacts(const ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end);
// use_bias: yalnızca normal, iç içeliği gidererek. Değilse normal, burulma, sürtünme.
template <class W>
void solve_contacts(ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end, bool use_bias);
template <class W>
void apply_restitution(ContactBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end);
// Adımın ortasında kurulan temas, adımın başındaki değil şimdiki yaklaşma hızıyla seker.
template <class W>
void read_approach_speeds(ContactBatch<W>* batches, const SolverBody* bodies, u32 begin, u32 end);

} // namespace wimble::physics
