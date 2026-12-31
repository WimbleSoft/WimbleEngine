#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/storage.h"

#include <atomic>

namespace wimble::physics {

enum class JointType : u8 { spherical, hinge };

// The first 24 floats are read as three 8-wide registers. Angles come from the pose of B relative to A, the rotation is
// around the Y axis of the frames. In a hinge frame_a points to the middle of the range, lower and upper are measured
// from there.
struct alignas(64) Joint {
    Vec3 anchor_a; // relative to the recorded position of the body, in the body's axes
    f32 lower;
    Vec3 anchor_b;
    f32 upper;
    Quat frame_a;
    Quat frame_b;
    // 0-2: of the point, in world axes. 3-5: of the friction torque in a spherical joint, two alignments and friction
    // in a hinge.
    // 6: cone. 7: lower limit minus upper limit. Written by the solver.
    f32 impulses[8];
    f32 cone;
    f32 friction_torque;
    u32 body_a;
    u32 body_b;
    u32 generation; // the joint is alive if odd
    u32 next[2]; // the next link in the lists of the two bodies
    JointType type;
    u8 color;
};
static_assert(sizeof(Joint) == 128);

// At most eight joints of the same color and type, solved together.
struct JointGroup {
    u32 first; // in JointSet::order
    u32 count;
    JointType type;
};

// The pool of joints, the joint list per body and the colors. No two joints of the same color touch the same moving
// body, even if their types differ. Except for set_awake it changes only from one thread.
class JointSet {
public:
    static constexpr u32 color_count = 32;

    // WIMBLE_CHECK if there is no space.
    void init(Arena& arena, u32 max_joints);

    // source's number, color and links are empty. no_index if there is no space or no color free in both bodies. If
    // every body has at most 16 joints a color is always found. awake: at least one of its bodies is moving and awake.
    u32 add(const Joint& source, Body* bodies, bool awake);
    void remove(u32 index, Body* bodies);

    [[nodiscard]] bool is_valid(JointId id) const {
        return id.index < pool_.end() && (id.generation & 1) != 0 && joints_[id.index].generation == id.generation;
    }
    // Is there a joint between two bodies.
    [[nodiscard]] bool connects(const Body* bodies, u32 body, u32 other) const;
    // visit(joint, other body) for each joint of the body.
    template <class F>
    void for_each_of(const Body* bodies, u32 body, const F& visit) const {
        for (u32 link = bodies[body].first_joint; link != no_index; link = joints_[link / 2].next[link % 2]) {
            const Joint& joint = joints_[link / 2];
            visit(link / 2, link % 2 == 0 ? joint.body_b : joint.body_a);
        }
    }

    // A sleeping joint is in no group. The workers of both of its bodies can set a joint to the same value at once.
    // groups_changed is called afterwards.
    void set_awake(u32 index, bool awake) {
        lists_[index].store(awake ? list_of(joints_[index]) : no_list, std::memory_order_relaxed);
    }
    void groups_changed() { changed_ = true; }

    // If a joint was added, removed, fell asleep or woke up, lays out the groups again: first by color, then type, then
    // number. So the joints at the same place in different ragdolls end up side by side, and only the last group of a
    // list has empty lanes.
    void update_groups();
    // The groups of color are [color_begin(color), color_begin(color + 1)).
    [[nodiscard]] u32 color_begin(u32 color) const { return color_first_group_[color]; }
    [[nodiscard]] const JointGroup& group(u32 index) const { return groups_[index]; }
    [[nodiscard]] u32 group_capacity() const { return group_capacity_; }
    // The numbers of the joints of the groups, awake_count() of them.
    [[nodiscard]] const u32* order() const { return order_; }
    [[nodiscard]] u32 awake_count() const { return awake_count_; }

    [[nodiscard]] u32 count() const { return pool_.used(); }
    [[nodiscard]] Joint& joint(u32 index) { return joints_[index]; }
    [[nodiscard]] const Joint& joint(u32 index) const { return joints_[index]; }

private:
    static constexpr u32 type_count = 2;
    static constexpr u8 no_list = 0xFF;
    static_assert(color_count * type_count < no_list);

    [[nodiscard]] static u8 list_of(const Joint& joint) {
        return static_cast<u8>(joint.color * type_count + static_cast<u32>(joint.type));
    }
    void unlink(Body& body, u32 link);

    Joint* joints_ = nullptr;
    // The joint's list by color and type, no_list if it sleeps or was removed. Kept separately: the groups are laid out
    // on one core, and if the joints themselves were read each would be a separate cache miss.
    std::atomic<u8>* lists_ = nullptr;
    u32 awake_count_ = 0;
    IndexPool pool_;
    u32* order_ = nullptr;
    JointGroup* groups_ = nullptr;
    u32 group_capacity_ = 0;
    u32 color_first_group_[color_count + 1] = {};
    bool changed_ = false;
};

} // namespace wimble::physics
