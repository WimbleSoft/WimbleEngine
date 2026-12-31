#pragma once

#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

// A limp human: 75 kg, 1.8 m, 12 parts, 11 joints.
namespace samples::physics {

inline constexpr wimble::u32 ragdoll_parts = 12;
inline constexpr wimble::u32 ragdoll_joints = 11;

// What receives the bodies and joints of a ragdoll: the physics world itself or the one that writes them to a scene
// file.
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

// A standing ragdoll, arms at its sides, facing its own +z direction. position is the middle of the pelvis; the soles
// are 0.97 m below it, the top of the head 0.83 m above. Order: pelvis, belly, chest, head, upper arms, forearms,
// thighs, shins; in pairs the +x side first. WIMBLE_CHECK if it does not fit in the world.
void spawn_ragdoll(const RagdollSink& world, wimble::DVec3 position, wimble::Quat rotation, wimble::Vec3 velocity,
                   wimble::physics::BodyId (&out)[ragdoll_parts]);

// The widest open joint among the parts of spawn_ragdoll: the distance between the places of the connection point on
// the two bodies, m.
[[nodiscard]] wimble::f32 widest_joint(const wimble::physics::World& world,
                                       const wimble::physics::BodyId (&parts)[ragdoll_parts]);

// S3, on flat ground: a floor with its top at y = 0 and above it ragdolls falling in layers of 40, each in a different
// pose. Horizontally they go toward the middle and pile up on each other. S3 itself has 160 ragdolls, 1,920 parts. If
// the world is empty the floor is body 0, and the parts of ragdoll r start at 1 + 12 r.
//
// If valley is cook_valley's tile, they fall on the slope of the bowl instead of flat ground; the world's has_tiles
// must be on. Then there is no floor body and the parts of ragdoll r start at 12 r.
void build_ragdolls(wimble::physics::World& world, wimble::u32 ragdolls,
                    const wimble::physics::Tile* valley = nullptr);

// build_ragdolls without the ground: only the ragdolls, placed for flat ground or for the slope of the bowl.
void drop_ragdolls(const RagdollSink& world, wimble::u32 ragdolls, bool on_valley);

// Only as much memory as S3 needs, sleeping is off.
[[nodiscard]] wimble::physics::WorldDesc ragdoll_world();

} // namespace samples::physics
