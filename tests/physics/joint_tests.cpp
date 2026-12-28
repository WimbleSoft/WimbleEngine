#include "physics/physics_support.h"
#include "physics/ragdoll.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/physics/joints.h"
#include "wimble/physics/testing.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr f32 degree = 0.0174532925f;
constexpr DVec3 pivot{0.0, 5.0, 0.0};

// Bağlantı noktası sabit gövdede köktedir.
f32 gap_at_pivot(const BodyState& state, const Vec3& anchor) {
    return length(to_vec3(state.position - pivot) + rotate(state.rotation, anchor));
}

BodyId add_ball(World& world, const DVec3& position) {
    return test::add_round(world, 0.2f, 0.0f, BodyType::dynamic, position);
}

JointId connect(World& world, BodyId a, BodyId b, const Vec3& anchor_a = {}, const Vec3& anchor_b = {}) {
    SphericalDesc desc;
    desc.a = a;
    desc.b = b;
    desc.anchor_a = anchor_a;
    desc.anchor_b = anchor_b;
    return world.create_joint(desc);
}

} // namespace

TEST_CASE(pendulum) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    const Hull box = make_box({0.1f, 0.1f, 0.1f});
    World world;
    world.init(test::small_world());
    const BodyId hook = test::add_body(world, box, BodyType::fixed, pivot);
    const Vec3 anchor{0.0f, 1.0f, 0.0f};
    const Quat tilt = test::rotation_about({0.0f, 0.0f, 1.0f}, 10.0f * degree);
    const BodyId ball =
        test::add_round(world, 0.05f, 0.0f, BodyType::dynamic, pivot + -rotate(tilt, anchor), tilt);
    REQUIRE(world.is_joint_valid(connect(world, hook, ball, {}, anchor)));

    std::vector<f64> crossings;
    f64 before = world.state(ball).position.x;
    for (u32 step = 1; step <= 360; ++step) {
        world.step(*jobs);
        const BodyState state = world.state(ball);
        REQUIRE_LE(gap_at_pivot(state, anchor), 0.002f);
        const f64 now = state.position.x;
        if ((before < 0.0) != (now < 0.0)) {
            crossings.push_back((static_cast<f64>(step) - now / (now - before)) / 60.0);
        }
        before = now;
    }
    REQUIRE_GE(crossings.size(), usize{5});
    // Dördü iki tam salınım.
    const f64 period = 0.5 * (crossings[4] - crossings[0]);
    REQUIRE_LE(std::abs(period - 2.01), 0.0201);
}

namespace {

// Kök, bağlantı noktasının 0,3 m üstünde.
constexpr Vec3 bone_anchor{0.0f, -0.3f, 0.0f};

// Bağlantı noktası çevresinde dönmeye başlayan kapsül.
BodyId add_bone(World& world, const Vec3& turn) {
    return test::add_round(world, 0.1f, 0.2f, BodyType::dynamic, pivot + -bone_anchor, test::no_rotation,
                           cross(turn, -bone_anchor), turn);
}

struct Range {
    f32 lowest = 0.0f;
    f32 highest = 0.0f;
};

// measure(dönüş) derece verir.
template <class Measure>
Range swing(World& world, JobSystem& jobs, BodyId bone, const Measure& measure) {
    Range range;
    for (u32 i = 0; i < 120; ++i) {
        world.step(jobs);
        const BodyState state = world.state(bone);
        REQUIRE_LE(gap_at_pivot(state, bone_anchor), 0.005f);
        const f32 angle = measure(state.rotation) / degree;
        range.lowest = angle < range.lowest ? angle : range.lowest;
        range.highest = angle > range.highest ? angle : range.highest;
    }
    return range;
}

} // namespace

TEST_CASE(joint_limits) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    const Hull box = make_box({0.1f, 0.1f, 0.1f});

    // Koni, yer çekimsiz ve kemiğin ağırlığı sınıra yüklenmişken.
    for (const f32 gravity : {0.0f, 9.81f}) {
        World world;
        WorldDesc desc = test::small_world();
        desc.gravity = gravity;
        world.init(desc);
        SphericalDesc joint;
        joint.a = test::add_body(world, box, BodyType::fixed, pivot);
        joint.b = add_bone(world, {1.2f, 0.0f, 1.6f});
        joint.anchor_b = bone_anchor;
        joint.cone = 30.0f * degree;
        REQUIRE(world.is_joint_valid(world.create_joint(joint)));
        const Range range = swing(world, *jobs, joint.b, [](const Quat& rotation) {
            const Vec3 bone = rotate(rotation, {0.0f, 1.0f, 0.0f});
            return std::atan2(std::hypot(bone.x, bone.z), bone.y);
        });
        REQUIRE_GE(range.highest, 29.0f);
        REQUIRE_LE(range.highest, 33.0f);
    }

    for (const f32 side : {-1.0f, 1.0f}) {
        World world;
        WorldDesc desc = test::small_world();
        desc.gravity = 0.0f;
        world.init(desc);
        SphericalDesc joint;
        joint.a = test::add_body(world, box, BodyType::fixed, pivot);
        joint.b = add_bone(world, {0.0f, 2.0f * side, 0.0f});
        joint.anchor_b = bone_anchor;
        joint.twist = 20.0f * degree;
        REQUIRE(world.is_joint_valid(world.create_joint(joint)));
        const Range range = swing(world, *jobs, joint.b, [side](const Quat& rotation) {
            return 2.0f * std::atan2(side * rotation.y, rotation.w);
        });
        REQUIRE_GE(range.highest, 19.0f);
        REQUIRE_LE(range.highest, 23.0f);
    }

    // Menteşe dünyanın Z ekseninde. Başlangıç hızının X'i eksenin dışındadır, eklem onu yok eder.
    for (const f32 side : {-1.0f, 1.0f}) {
        World world;
        WorldDesc desc = test::small_world();
        desc.gravity = 0.0f;
        world.init(desc);
        HingeDesc joint;
        joint.a = test::add_body(world, box, BodyType::fixed, pivot);
        joint.b = add_bone(world, {0.5f, 0.0f, 2.0f * side});
        joint.anchor_b = bone_anchor;
        joint.frame_a = test::rotation_about({1.0f, 0.0f, 0.0f}, 90.0f * degree);
        joint.frame_b = joint.frame_a;
        joint.lower = -30.0f * degree;
        joint.upper = 45.0f * degree;
        REQUIRE(world.is_joint_valid(world.create_joint(joint)));
        f32 worst_tilt = 0.0f;
        const Range range = swing(world, *jobs, joint.b, [&worst_tilt](const Quat& rotation) {
            const Vec3 axis = rotate(rotation, {0.0f, 0.0f, 1.0f});
            const f32 tilt = std::hypot(axis.x, axis.y);
            worst_tilt = tilt > worst_tilt ? tilt : worst_tilt;
            return 2.0f * std::atan2(rotation.z, rotation.w);
        });
        REQUIRE_LE(worst_tilt, 1.0f * degree);
        REQUIRE_GE(range.lowest, -33.0f);
        REQUIRE_LE(range.highest, 48.0f);
        if (side < 0.0f) {
            REQUIRE_LE(range.lowest, -29.0f);
        } else {
            REQUIRE_GE(range.highest, 44.0f);
        }
    }
}

TEST_CASE(destroy_jointed_body) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    const BodyId a = add_ball(world, {0.0, 5.0, 0.0});
    const BodyId b = add_ball(world, {1.0, 5.0, 0.0});
    const BodyId c = add_ball(world, {2.0, 5.0, 0.0});
    const JointId ab = connect(world, a, b, {0.5f, 0.0f, 0.0f}, {-0.5f, 0.0f, 0.0f});
    const JointId bc = connect(world, b, c, {0.5f, 0.0f, 0.0f}, {-0.5f, 0.0f, 0.0f});
    world.step(*jobs);
    REQUIRE_EQ(world.stats().joints, 2u);

    world.destroy_body(b);
    REQUIRE(!world.is_joint_valid(ab));
    REQUIRE(!world.is_joint_valid(bc));
    world.step(*jobs);
    REQUIRE_EQ(world.stats().joints, 0u);

    // Boşalan yer yeniden kullanılır, eski kimlikler geçersiz kalır.
    const JointId ac = connect(world, a, c, {1.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f});
    REQUIRE(world.is_joint_valid(ac));
    REQUIRE(!world.is_joint_valid(ab));
    REQUIRE(!world.is_joint_valid(bc));
    world.step(*jobs);
    REQUIRE_EQ(world.stats().joints, 1u);
}

TEST_CASE(jointed_neighbours_do_not_collide) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    WorldDesc desc = test::small_world();
    desc.gravity = 0.0f;
    world.init(desc);
    // Üçü de iç içe. a ile c'nin arasında eklem yok, yalnızca onlar çarpışır.
    const BodyId a = add_ball(world, {0.0, 0.0, 0.0});
    const BodyId b = add_ball(world, {0.3, 0.0, 0.0});
    const BodyId c = add_ball(world, {0.0, 0.2, 0.0});
    const JointId ab = connect(world, a, b, {0.15f, 0.0f, 0.0f}, {-0.15f, 0.0f, 0.0f});
    connect(world, b, c, {-0.15f, 0.1f, 0.0f}, {0.15f, -0.1f, 0.0f});
    world.step(*jobs);
    REQUIRE_EQ(world.stats().pairs, 1u);
    REQUIRE_EQ(world.stats().manifolds, 1u);

    // Eklem gidince çift bulunur, temas varken kurulan eklem çifti siler.
    world.destroy_joint(ab);
    world.step(*jobs);
    REQUIRE_EQ(world.stats().pairs, 2u);
    connect(world, a, b, {0.15f, 0.0f, 0.0f}, {-0.15f, 0.0f, 0.0f});
    world.step(*jobs);
    REQUIRE_EQ(world.stats().pairs, 1u);
}

TEST_CASE(joint_colors_are_disjoint) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    constexpr u32 ragdolls = 20;
    World world;
    world.init(samples::physics::ragdoll_world());
    samples::physics::build_ragdolls(world, ragdolls);
    world.step(*jobs);

    const JointSet& joints = WorldTesting::joints(world);
    const u32 joint_count = ragdolls * samples::physics::ragdoll_joints;
    REQUIRE_EQ(joints.count(), joint_count);
    std::vector<u32> seen(joint_count, 0);
    u32 used_colors = 0;
    for (u32 color = 0; color < JointSet::color_count; ++color) {
        std::vector<bool> touched(1 + ragdolls * samples::physics::ragdoll_parts, false);
        for (u32 number = joints.color_begin(color); number < joints.color_begin(color + 1); ++number) {
            const JointGroup& group = joints.group(number);
            REQUIRE_GT(group.count, 0u);
            REQUIRE_LE(group.count, 8u);
            for (u32 i = 0; i < group.count; ++i) {
                const u32 index = joints.order()[group.first + i];
                const Joint& joint = joints.joint(index);
                REQUIRE(joint.type == group.type);
                REQUIRE(!touched[joint.body_a]);
                REQUIRE(!touched[joint.body_b]);
                touched[joint.body_a] = true;
                touched[joint.body_b] = true;
                ++seen[index];
            }
        }
        used_colors += joints.color_begin(color) != joints.color_begin(color + 1) ? 1u : 0u;
    }
    for (const u32 times : seen) {
        REQUIRE_EQ(times, 1u);
    }
    // Göğüste dört eklem var, daha az renk olamaz.
    REQUIRE_GE(used_colors, 4u);
    REQUIRE_LE(used_colors, 6u);
}

TEST_CASE(full_joints_return_invalid) {
    World world;
    WorldDesc desc = test::small_world();
    desc.max_joints = 2;
    world.init(desc);
    const BodyId hub = add_ball(world, {0.0, 0.0, 0.0});
    const BodyId b = add_ball(world, {1.0, 0.0, 0.0});
    const BodyId c = add_ball(world, {2.0, 0.0, 0.0});
    const JointId first = connect(world, hub, b);
    REQUIRE(world.is_joint_valid(first));
    REQUIRE(world.is_joint_valid(connect(world, b, c)));
    REQUIRE_EQ(connect(world, hub, c).generation, 0u);
    world.destroy_joint(first);
    REQUIRE(world.is_joint_valid(connect(world, hub, c)));

    // Yer var ama ortadaki gövdenin bütün renkleri dolu.
    World crowded;
    crowded.init(test::small_world());
    const BodyId center = add_ball(crowded, {0.0, 0.0, 0.0});
    JointId last;
    for (u32 i = 0; i < JointSet::color_count; ++i) {
        last = connect(crowded, center, add_ball(crowded, {1.0 + i, 0.0, 0.0}));
        REQUIRE(crowded.is_joint_valid(last));
    }
    const BodyId late = add_ball(crowded, {-1.0, 0.0, 0.0});
    REQUIRE_EQ(connect(crowded, center, late).generation, 0u);
    crowded.destroy_joint(last);
    REQUIRE(crowded.is_joint_valid(connect(crowded, center, late)));
}

namespace {

template <class Desc>
void create_between_balls(Desc desc) {
    World world;
    world.init(test::small_world());
    desc.a = add_ball(world, {0.0, 0.0, 0.0});
    desc.b = add_ball(world, {1.0, 0.0, 0.0});
    world.create_joint(desc);
}

} // namespace

CHILD_CASE(child_physics_wide_cone) {
    SphericalDesc desc;
    desc.cone = test::opaque(4.0f);
    create_between_balls(desc);
}

CHILD_CASE(child_physics_crossed_hinge) {
    HingeDesc desc;
    desc.lower = test::opaque(1.0f);
    desc.upper = 0.5f;
    create_between_balls(desc);
}

CHILD_CASE(child_physics_bent_joint_frame) {
    HingeDesc desc;
    desc.frame_b = {0.0f, 0.0f, 0.0f, test::opaque(2.0f)};
    create_between_balls(desc);
}

CHILD_CASE(child_physics_joint_to_itself) {
    World world;
    world.init(test::small_world());
    const BodyId ball = add_ball(world, {0.0, 0.0, 0.0});
    connect(world, ball, ball);
}

CHILD_CASE(child_physics_destroys_joint_twice) {
    World world;
    world.init(test::small_world());
    const BodyId a = add_ball(world, {0.0, 0.0, 0.0});
    const JointId joint = connect(world, a, add_ball(world, {1.0, 0.0, 0.0}));
    world.destroy_joint(joint);
    world.destroy_joint(joint);
}

TEST_CASE(bad_joint_checks) {
    test::require_child_stops("child_physics_wide_cone", "joint limits must be between 0 and pi");
    test::require_child_stops("child_physics_crossed_hinge", "hinge limits must be ordered");
    test::require_child_stops("child_physics_bent_joint_frame", "joint frame is not a unit quaternion");
    test::require_child_stops("child_physics_joint_to_itself", "joint needs two different bodies");
    test::require_child_stops("child_physics_destroys_joint_twice", "does not exist");
}
