#include "physics/drum.h"

#include "wimble/core/assert.h"
#include "wimble/math/quat.h"
#include "wimble/math/trig.h"
#include "wimble/physics/hull.h"

namespace samples::physics {

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr f32 turn = 6.28318531f;
constexpr u32 side_count = 24;
constexpr f32 inner_radius = 5.0f;
constexpr f32 half_length = 4.5f;
constexpr f32 half_wall = 0.25f;

void add_drum(const BodySink& world) {
    constexpr f32 outside = inner_radius + 2.0f * half_wall;
    // Neighboring slabs meet at the edge of their outer faces. They overlap inside the wall and do not stick out into
    // the drum.
    const SinCos half_side = sin_cos(0.5f * turn / static_cast<f32>(side_count));
    static const Hull side = make_box({outside * half_side.sin / half_side.cos, half_wall, half_length});
    static const Hull cap = make_box({outside, outside, half_wall});

    ShapeDesc shapes[side_count + 2];
    for (u32 i = 0; i < side_count; ++i) {
        const f32 angle = turn * static_cast<f32>(i) / static_cast<f32>(side_count);
        const SinCos outward = sin_cos(angle);
        const SinCos half = sin_cos(0.5f * (angle - 0.25f * turn)); // the slab's Y points outward
        shapes[i].hull = &side;
        shapes[i].offset = Vec3{outward.cos, outward.sin, 0.0f} * (inner_radius + half_wall);
        shapes[i].rotation = {0.0f, 0.0f, half.sin, half.cos};
    }
    for (u32 i = 0; i < 2; ++i) {
        ShapeDesc& shape = shapes[side_count + i];
        shape.hull = &cap;
        shape.offset = {0.0f, 0.0f, i == 0 ? half_length + half_wall : -half_length - half_wall};
    }
    BodyDesc body;
    body.type = BodyType::kinematic;
    body.angular_velocity = {0.0f, 0.0f, drum_speed};
    body.shapes = shapes;
    body.shape_count = side_count + 2;
    world.add(body);
}

} // namespace

void build_drum(const BodySink& world, const RubbleGeometry& geometry, u32 count) {
    add_drum(world);

    // A close packing of spheres: a square grid does not fit 2,000 stones into the drum. Neighboring centers are 0.72 m
    // apart, the two largest stones do not touch.
    constexpr f64 spacing = 0.72;
    constexpr f64 row_height = spacing * 0.8660254037844386;
    constexpr f64 layer_depth = spacing * 0.816496580927726;
    constexpr f64 reach = static_cast<f64>(inner_radius) - 0.5 * spacing;
    constexpr i32 layers = 15;
    constexpr i32 half_rows = 8;
    ShapeDesc shape;
    shape.density = 2000.0f;
    BodyDesc body;
    body.shapes = &shape;
    body.shape_count = 1;
    u32 placed = 0;
    for (i32 row = -half_rows; row <= half_rows; ++row) {
        for (i32 layer = 0; layer < layers; ++layer) {
            const bool shifted = layer % 2 != 0;
            const f64 y = row * row_height + (shifted ? row_height / 3.0 : 0.0);
            const f64 first_x = (row % 2 != 0 ? 0.5 * spacing : 0.0) + (shifted ? 0.5 * spacing : 0.0);
            for (i32 column = -half_rows; column <= half_rows && placed < count; ++column) {
                const f64 x = first_x + column * spacing;
                if (x * x + y * y > reach * reach) {
                    continue;
                }
                shape.hull = geometry.stones[placed % stone_kinds];
                // Each stone in a different pose.
                body.rotation = normalize(Quat{static_cast<f32>(placed * 7 % 11) - 5.0f,
                                               static_cast<f32>(placed * 5 % 7) - 3.0f,
                                               static_cast<f32>(placed * 3 % 13) - 6.0f, 4.0f});
                body.position = {x, y, (layer - 0.5 * (layers - 1)) * layer_depth};
                world.add(body);
                ++placed;
            }
        }
    }
    WIMBLE_CHECK(placed == count, "only %u of %u stones fit into the drum", placed, count);
}

WorldDesc drum_world() {
    WorldDesc desc;
    desc.max_bodies = 2048;
    desc.max_awake = 2048;
    desc.max_shapes = 2048 + side_count + 2;
    desc.max_pairs = 98304;
    desc.max_manifolds = 32768;
    desc.max_joints = 8;
    desc.allow_sleep = false;
    return desc;
}

} // namespace samples::physics
