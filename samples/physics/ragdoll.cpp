#include "physics/ragdoll.h"

#include "physics/terrain.h"

#include "wimble/core/assert.h"
#include "wimble/physics/hull.h"

namespace samples::physics {

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr f32 pi = 3.14159265f;
constexpr f32 half_root = 0.707106781f;

constexpr f32 radians(f32 degrees) {
    return degrees * (pi / 180.0f);
}

constexpr Quat no_turn{0.0f, 0.0f, 0.0f, 1.0f};
constexpr Quat y_to_x{0.0f, 0.0f, -half_root, half_root};
constexpr Quat y_to_minus_x{0.0f, 0.0f, half_root, half_root};
// The middle of the shoulder cone points the arm 45 degrees to the side, that of the hip the leg 30 degrees forward:
// cos and sin are of the half angle.
constexpr Quat arm_right{0.0f, 0.0f, 0.382683432f, 0.923879533f};
constexpr Quat arm_left{0.0f, 0.0f, -0.382683432f, 0.923879533f};
constexpr Quat leg_forward{-0.258819045f, 0.0f, 0.0f, 0.965925826f};

// Places on a standing body, from the soles of the feet. Parts that are not neighbors are at least 3.5 cm apart: they
// must not push each other in the first step.
struct Part {
    f32 radius;
    f32 half_height; // sphere if 0
    f32 mass;
    Vec3 center;
    bool sideways; // its axis from shoulder to shoulder
};
constexpr Vec3 root{0.0f, 0.97f, 0.0f};
constexpr Part parts[ragdoll_parts] = {
    {0.100f, 0.0700f, 8.4f, root, true}, // pelvis
    {0.110f, 0.0500f, 12.2f, {0.0f, 1.14f, 0.0f}, true}, // belly
    {0.125f, 0.0700f, 12.0f, {0.0f, 1.35f, 0.0f}, true}, // chest
    {0.115f, 0.0000f, 5.2f, {0.0f, 1.68f, 0.0f}, false}, // head
    {0.045f, 0.1000f, 2.0f, {0.25f, 1.275f, 0.0f}, false}, // upper arms
    {0.045f, 0.1000f, 2.0f, {-0.25f, 1.275f, 0.0f}, false},
    {0.040f, 0.1100f, 1.7f, {0.25f, 0.98f, 0.0f}, false}, // forearms
    {0.040f, 0.1100f, 1.7f, {-0.25f, 0.98f, 0.0f}, false},
    {0.075f, 0.1800f, 10.6f, {0.10f, 0.70f, 0.0f}, false}, // thighs
    {0.075f, 0.1800f, 10.6f, {-0.10f, 0.70f, 0.0f}, false},
    {0.055f, 0.1875f, 4.3f, {0.10f, 0.2425f, 0.0f}, false}, // shins
    {0.055f, 0.1875f, 4.3f, {-0.10f, 0.2425f, 0.0f}, false},
};

struct Link {
    u32 a;
    u32 b;
    Vec3 place;
    Quat frame_a;
    Quat frame_b;
    f32 cone; // degrees, 0 in a hinge
    f32 twist; // degrees, the upper limit in a hinge; its lower limit is 0
    f32 friction_torque;
};
// In a hinge the frame's Y is the axis of rotation: the knee takes the foot back, the elbow takes the hand forward.
constexpr Link links[ragdoll_joints] = {
    {0, 1, {0.0f, 1.055f, 0.0f}, no_turn, no_turn, 25.0f, 15.0f, 5.0f}, // waist
    {1, 2, {0.0f, 1.245f, 0.0f}, no_turn, no_turn, 25.0f, 15.0f, 5.0f}, // spine
    {2, 3, {0.0f, 1.52f, 0.0f}, no_turn, no_turn, 40.0f, 40.0f, 1.0f}, // neck
    {0, 8, {0.10f, 0.93f, 0.0f}, leg_forward, no_turn, 60.0f, 20.0f, 3.0f}, // pelvis
    {0, 9, {-0.10f, 0.93f, 0.0f}, leg_forward, no_turn, 60.0f, 20.0f, 3.0f},
    {8, 10, {0.10f, 0.475f, 0.0f}, y_to_x, y_to_x, 0.0f, 130.0f, 2.0f}, // knee
    {9, 11, {-0.10f, 0.475f, 0.0f}, y_to_x, y_to_x, 0.0f, 130.0f, 2.0f},
    {2, 4, {0.25f, 1.42f, 0.0f}, arm_right, no_turn, 80.0f, 45.0f, 1.0f}, // shoulder
    {2, 5, {-0.25f, 1.42f, 0.0f}, arm_left, no_turn, 80.0f, 45.0f, 1.0f},
    {4, 6, {0.25f, 1.13f, 0.0f}, y_to_minus_x, y_to_minus_x, 0.0f, 140.0f, 0.5f}, // elbow
    {5, 7, {-0.25f, 1.13f, 0.0f}, y_to_minus_x, y_to_minus_x, 0.0f, 140.0f, 0.5f},
};

template <class Desc>
void create_link(const RagdollSink& world, const Link& link, Desc desc, const BodyId (&bodies)[ragdoll_parts]) {
    desc.a = bodies[link.a];
    desc.b = bodies[link.b];
    desc.anchor_a = link.place - parts[link.a].center;
    desc.anchor_b = link.place - parts[link.b].center;
    desc.frame_a = link.frame_a;
    desc.frame_b = link.frame_b;
    desc.friction_torque = link.friction_torque;
    WIMBLE_CHECK(world.add(desc).generation != 0, "ragdoll joint does not fit into the physics world");
}

} // namespace

RagdollSink::RagdollSink(World& world)
    : context_(&world),
      add_body_([](void* context, const BodyDesc& body) { return static_cast<World*>(context)->create_body(body); }),
      add_spherical_([](void* context, const SphericalDesc& joint) {
          return static_cast<World*>(context)->create_joint(joint);
      }),
      add_hinge_([](void* context, const HingeDesc& joint) {
          return static_cast<World*>(context)->create_joint(joint);
      }) {}

void spawn_ragdoll(const RagdollSink& world, DVec3 position, Quat rotation, Vec3 velocity,
                   BodyId (&out)[ragdoll_parts]) {
    for (u32 i = 0; i < ragdoll_parts; ++i) {
        const Part& part = parts[i];
        const f32 r = part.radius;
        const f32 volume = pi * r * r * (2.0f * part.half_height + (4.0f / 3.0f) * r);
        ShapeDesc shape;
        shape.type = part.half_height > 0.0f ? ShapeType::capsule : ShapeType::sphere;
        shape.rotation = part.sideways ? y_to_x : no_turn;
        shape.radius = r;
        shape.half_height = part.half_height;
        shape.density = part.mass / volume;
        BodyDesc body;
        body.position = position + rotate(rotation, part.center - root);
        body.rotation = rotation;
        body.velocity = velocity;
        body.shapes = &shape;
        body.shape_count = 1;
        body.sweeps = i == 0 || i == 2 || i == 3; // pelvis, chest, head: the limbs are attached to them
        out[i] = world.add(body);
        WIMBLE_CHECK(out[i].generation != 0, "ragdoll does not fit into the physics world");
    }
    for (const Link& link : links) {
        if (link.cone > 0.0f) {
            SphericalDesc desc;
            desc.cone = radians(link.cone);
            desc.twist = radians(link.twist);
            create_link(world, link, desc, out);
        } else {
            HingeDesc desc;
            desc.lower = 0.0f;
            desc.upper = radians(link.twist);
            create_link(world, link, desc, out);
        }
    }
}

f32 widest_joint(const World& world, const BodyId (&bodies)[ragdoll_parts]) {
    f32 widest = 0.0f;
    for (const Link& link : links) {
        const BodyState a = world.state(bodies[link.a]);
        const BodyState b = world.state(bodies[link.b]);
        const Vec3 gap = to_vec3(b.position - a.position) + rotate(b.rotation, link.place - parts[link.b].center) -
                         rotate(a.rotation, link.place - parts[link.a].center);
        const f32 size = length(gap);
        widest = size > widest ? size : widest;
    }
    return widest;
}

void build_ragdolls(World& world, u32 ragdolls, const Tile* valley) {
    static const Hull ground = make_box({100.0f, 0.5f, 100.0f});
    if (valley != nullptr) {
        place_around_origin(world, valley);
    } else {
        ShapeDesc shape;
        shape.hull = &ground;
        BodyDesc body;
        body.type = BodyType::fixed;
        body.position = {0.0, -0.5, 0.0};
        body.shapes = &shape;
        body.shape_count = 1;
        WIMBLE_CHECK(world.create_body(body).generation != 0, "scene does not fit into the physics world");
    }
    drop_ragdolls(world, ragdolls, valley != nullptr);
}

void drop_ragdolls(const RagdollSink& world, u32 ragdolls, bool on_valley) {
    const f32 slope_x = on_valley ? 14.0f : 0.0f; // the steepest place, on both sides of the tile border

    constexpr u32 columns = 10;
    constexpr u32 rows = 4;
    // Enough to fit in any pose: 1.8 m from end to end.
    constexpr f32 spacing = 2.0f;
    for (u32 i = 0; i < ragdolls; ++i) {
        const f32 x = (static_cast<f32>(i % columns) - 0.5f * static_cast<f32>(columns - 1)) * spacing;
        const f32 z = (static_cast<f32>(i / columns % rows) - 0.5f * static_cast<f32>(rows - 1)) * spacing;
        const f32 y = spacing * static_cast<f32>(1 + i / (columns * rows)) +
                      (on_valley ? valley_height(x + slope_x, z) : 0.0f);
        const Quat rotation = normalize(Quat{static_cast<f32>(i * 7 % 11) - 5.0f, static_cast<f32>(i * 5 % 7) - 3.0f,
                                             static_cast<f32>(i * 3 % 13) - 6.0f, 4.0f});
        BodyId bodies[ragdoll_parts];
        spawn_ragdoll(world, DVec3{} + Vec3{x + slope_x, y, z}, rotation, {-0.3f * x, 0.0f, -0.3f * z}, bodies);
    }
}

WorldDesc ragdoll_world() {
    WorldDesc desc;
    desc.max_bodies = 2048;
    desc.max_awake = 2048;
    desc.max_shapes = 2048;
    desc.max_pairs = 32768;
    desc.max_manifolds = 32768;
    desc.max_joints = 2048;
    desc.allow_sleep = false;
    return desc;
}

} // namespace samples::physics
