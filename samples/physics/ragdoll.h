#pragma once

#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

// Kendini bırakmış insan: 75 kg, 1,8 m, 12 parça, 11 eklem.
namespace samples::physics {

inline constexpr wimble::u32 ragdoll_parts = 12;
inline constexpr wimble::u32 ragdoll_joints = 11;

// Ragdoll'un gövde ve eklemlerini alan: fizik dünyasının kendisi ya da onları sahne dosyasına yazan.
class RagdollSink {
public:
    using AddBody = wimble::physics::BodyId (*)(void* context, const wimble::physics::BodyDesc& body);
    using AddSpherical = wimble::physics::JointId (*)(void* context, const wimble::physics::SphericalDesc& joint);
    using AddHinge = wimble::physics::JointId (*)(void* context, const wimble::physics::HingeDesc& joint);

    RagdollSink(wimble::physics::World& world);
    RagdollSink(void* context, AddBody add_body, AddSpherical add_spherical, AddHinge add_hinge)
        : context_(context), add_body_(add_body), add_spherical_(add_spherical), add_hinge_(add_hinge) {}

    wimble::physics::BodyId add(const wimble::physics::BodyDesc& body) const { return add_body_(context_, body); }
    wimble::physics::JointId add(const wimble::physics::SphericalDesc& joint) const {
        return add_spherical_(context_, joint);
    }
    wimble::physics::JointId add(const wimble::physics::HingeDesc& joint) const { return add_hinge_(context_, joint); }

private:
    void* context_;
    AddBody add_body_;
    AddSpherical add_spherical_;
    AddHinge add_hinge_;
};

// Ayakta duran, kolları yanda, yüzü kendi +z yönüne bakan ragdoll. position kalçanın ortası; ayakların altı 0,97 m
// aşağısında, tepesi 0,83 m yukarısındadır. Sıra: kalça, karın, göğüs, baş, üst kollar, ön kollar, uyluklar, baldırlar;
// çiftlerde önce +x tarafı. Dünyaya sığmazsa WIMBLE_CHECK.
void spawn_ragdoll(const RagdollSink& world, wimble::DVec3 position, wimble::Quat rotation, wimble::Vec3 velocity,
                   wimble::physics::BodyId (&out)[ragdoll_parts]);

// spawn_ragdoll'un parçalarındaki en açık eklem: bağlantı noktasının iki gövdedeki yerlerinin arası, m.
[[nodiscard]] wimble::f32 widest_joint(const wimble::physics::World& world,
                                       const wimble::physics::BodyId (&parts)[ragdoll_parts]);

// S3, düz zeminde: üst yüzü y = 0'da bir zemin ve üstünde 40'arlık katlar halinde, her biri başka duruşta düşen
// ragdoll'lar. Yatayda ortaya doğru giderler, birbirinin üstüne yığılırlar. S3'ün kendisi 160 ragdoll, 1.920 parça.
// Dünya boşsa zemin 0. gövdedir, r. ragdoll'un parçaları 1 + 12 r'den başlar.
//
// valley, cook_valley'in karosuysa düz zemin yerine çanağın yamacına düşerler; dünyanın has_tiles'ı açık olmalı. O
// zaman zemin gövdesi yoktur, r. ragdoll'un parçaları 12 r'den başlar.
void build_ragdolls(wimble::physics::World& world, wimble::u32 ragdolls,
                    const wimble::physics::Tile* valley = nullptr);

// build_ragdolls'un zeminsiz hali: yalnızca ragdoll'lar, düz zemine ya da çanağın yamacına göre yerleştirilmiş.
void drop_ragdolls(const RagdollSink& world, wimble::u32 ragdolls, bool on_valley);

// Yalnızca S3'ün sığacağı kadar bellek, uyku kapalı.
[[nodiscard]] wimble::physics::WorldDesc ragdoll_world();

} // namespace samples::physics
