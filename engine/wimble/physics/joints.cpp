#include "wimble/physics/joints.h"

#include "wimble/core/assert.h"

#include <bit>
#include <new>

namespace wimble::physics {

void JointSet::init(Arena& arena, u32 max_joints) {
    joints_ = require_array<Joint>(arena, max_joints);
    lists_ = require_array<std::atomic<u8>>(arena, max_joints);
    for (u32 i = 0; i < max_joints; ++i) {
        joints_[i].generation = 0;
        new (&lists_[i]) std::atomic<u8>(no_list);
    }
    awake_count_ = 0;
    pool_.init(arena, max_joints);
    order_ = require_array<u32>(arena, max_joints);
    group_capacity_ = max_joints / 8 + 1 + color_count * type_count;
    groups_ = require_array<JointGroup>(arena, group_capacity_);
    for (u32& first : color_first_group_) {
        first = 0;
    }
    changed_ = false;
}

u32 JointSet::add(const Joint& source, Body* bodies, bool awake) {
    Body& a = bodies[source.body_a];
    Body& b = bodies[source.body_b];
    // The mask of a body that does not move is always 0.
    const u32 free_colors = ~(a.joint_colors | b.joint_colors);
    if (pool_.available() == 0 || free_colors == 0) {
        return no_index;
    }
    const u32 index = pool_.take();
    Joint& joint = joints_[index];
    const u32 generation = joint.generation + 1;
    joint = source;
    joint.generation = generation;

    const u32 color = static_cast<u32>(std::countr_zero(free_colors));
    joint.color = static_cast<u8>(color);
    a.joint_colors |= a.type == BodyType::dynamic ? 1u << color : 0u;
    b.joint_colors |= b.type == BodyType::dynamic ? 1u << color : 0u;

    joint.next[0] = a.first_joint;
    a.first_joint = index * 2;
    joint.next[1] = b.first_joint;
    b.first_joint = index * 2 + 1;
    set_awake(index, awake);
    changed_ = true;
    return index;
}

void JointSet::unlink(Body& body, u32 link) {
    u32* at = &body.first_joint;
    while (*at != link) {
        WIMBLE_ASSERT(*at != no_index);
        at = &joints_[*at / 2].next[*at % 2];
    }
    *at = joints_[link / 2].next[link % 2];
}

void JointSet::remove(u32 index, Body* bodies) {
    Joint& joint = joints_[index];
    WIMBLE_ASSERT((joint.generation & 1) != 0);
    Body& a = bodies[joint.body_a];
    Body& b = bodies[joint.body_b];
    unlink(a, index * 2);
    unlink(b, index * 2 + 1);
    a.joint_colors &= ~(1u << joint.color);
    b.joint_colors &= ~(1u << joint.color);
    set_awake(index, false);
    ++joint.generation;
    // A slot whose generation wrapped around is not used again.
    if (joint.generation != 0) {
        pool_.give_back(index);
    }
    changed_ = true;
}

bool JointSet::connects(const Body* bodies, u32 body, u32 other) const {
    for (u32 link = bodies[body].first_joint; link != no_index; link = joints_[link / 2].next[link % 2]) {
        const Joint& joint = joints_[link / 2];
        if ((link % 2 == 0 ? joint.body_b : joint.body_a) == other) {
            return true;
        }
    }
    return false;
}

void JointSet::update_groups() {
    if (!changed_) {
        return;
    }
    changed_ = false;
    u32 next[color_count * type_count] = {}; // first the count, then the next place in the list
    for (u32 i = 0; i < pool_.end(); ++i) {
        const u8 list = lists_[i].load(std::memory_order_relaxed);
        if (list != no_list) {
            ++next[list];
        }
    }
    u32 begin = 0;
    u32 group_count = 0;
    for (u32 list = 0; list < color_count * type_count; ++list) {
        if (list % type_count == 0) {
            color_first_group_[list / type_count] = group_count;
        }
        const u32 count = next[list];
        for (u32 done = 0; done < count; done += 8) {
            groups_[group_count++] = {begin + done, count - done < 8 ? count - done : 8,
                                      static_cast<JointType>(list % type_count)};
        }
        next[list] = begin;
        begin += count;
    }
    color_first_group_[color_count] = group_count;
    awake_count_ = begin;
    WIMBLE_ASSERT(group_count <= group_capacity_);
    for (u32 i = 0; i < pool_.end(); ++i) {
        const u8 list = lists_[i].load(std::memory_order_relaxed);
        if (list != no_list) {
            order_[next[list]++] = i;
        }
    }
}

} // namespace wimble::physics
