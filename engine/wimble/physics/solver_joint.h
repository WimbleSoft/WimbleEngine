#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/joints.h"
#include "wimble/physics/lanes.h"
#include "wimble/physics/solver_contact.h"

namespace wimble::physics {

// Aynı türden sekiz eklem. Adımın başındaki yer ve duruş prepare_joints'te bir kez okunur, güncelini çözücü her turda
// gövdelerin farkından bulur. Boş şeridin gövdeleri 0. gövde, kütleleri ve impulsları 0'dır.
template <class W>
struct alignas(64) JointBatch {
    u32 body_a[8];
    u32 body_b[8];
    u8 writes_a; // gövdesi hareketli olan şeritler, öbür gövdeler yazılmaz
    u8 writes_b;
    JointType type;

    W inverse_mass_a;
    W inverse_mass_b;
    SymmetricW<W> inverse_inertia_a;
    SymmetricW<W> inverse_inertia_b;
    // Adımın başında, dünya ekseninde.
    Vec3W<W> offset; // gövdelerin merkezleri arası, B - A
    Vec3W<W> anchor_a; // gövdenin merkezinden
    Vec3W<W> anchor_b;
    QuatW<W> frame_a;
    QuatW<W> frame_b;

    W lower;
    W upper;
    W cone;
    W friction_limit; // bir alt adımdaki en büyük açısal impuls
    SymmetricW<W> friction_mass; // yalnızca küreselde

    Vec3W<W> impulse;
    Vec3W<W> angular_impulse; // Joint::impulses'taki 3-5
    W cone_impulse;
    W limit_impulses[2]; // alt, üst

    // Son çözülen duruşta. Alt adımın sonundaki tur ile sonraki warm start arasında gövdeler kıpırdamaz, bu yüzden
    // warm start hiçbir yönü yeniden hesaplamaz.
    Vec3W<W> arm_a;
    Vec3W<W> arm_b;
    Vec3W<W> torque; // açısal impulsların toplamı, B'ye
};
static_assert(sizeof(JointBatch<f32x8>) == sizeof(JointBatch<f32x8_ref>));

struct JointSources {
    const BodyRecord* records; // adımın başındaki kopya
    const BodyInertia* inertias;
    const u32* solver_index; // gövde numarasından çözücü gövdesine
    Softness softness;
    f32 dt; // alt adım
};

// begin ve end, JointSet'in grup numaraları; batches 0. grubunkidir. Aynı anda çalışan aralıklar aynı renkten olmalı.
template <class W>
void prepare_joints(const JointSources& sources, const JointSet& joints, JointBatch<W>* batches, u32 begin, u32 end);
template <class W>
void warm_start_joints(const JointBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end);
// use_bias: sınırlar ve bağlantı noktası, hatayı gidererek. Değilse yalnızca hız, sürtünmeyle birlikte.
template <class W>
void solve_joints(const JointSources& sources, JointBatch<W>* batches, SolverBody* bodies, u32 begin, u32 end,
                  bool use_bias);
template <class W>
void store_joint_impulses(JointSet& joints, const JointBatch<W>* batches, u32 begin, u32 end);

} // namespace wimble::physics
