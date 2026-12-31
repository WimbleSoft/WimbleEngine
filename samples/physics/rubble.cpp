#include "physics/rubble.h"

#include "physics/terrain.h"

#include "wimble/core/assert.h"
#include "wimble/math/quat.h"
#include "wimble/physics/cook/hull_cook.h"
#include "wimble/physics/cook/mesh_cook.h"

using namespace wimble;
using namespace wimble::physics;

namespace samples::physics {

namespace {

// xorshift: the same scene must be built with the same numbers on every compiler.
class Random {
public:
    explicit Random(u32 seed) : state_(seed) {}
    // [-1, 1)
    f32 next() {
        state_ ^= state_ << 13;
        state_ ^= state_ >> 17;
        state_ ^= state_ << 5;
        return static_cast<f32>(state_ >> 8) * 0x1p-23f - 1.0f;
    }

private:
    u32 state_;
};

Vec3 random_direction(Random& random) {
    for (;;) {
        const f32 x = random.next();
        const f32 y = random.next();
        const f32 z = random.next();
        const Vec3 v{x, y, z};
        const f32 square = dot(v, v);
        if (square > 0.01f && square <= 1.0f) {
            return normalize(v);
        }
    }
}

const Hull* cook_stone(Arena& arena, Random& random, u32 vertex_count, const Vec3*& kept_points) {
    constexpr f32 min_roundness = 0.3f;
    for (;;) {
        const f32 radii[3] = {0.25f + 0.1f * random.next(), 0.25f + 0.1f * random.next(),
                              0.25f + 0.1f * random.next()};
        Vec3 points[20];
        for (u32 i = 0; i < vertex_count; ++i) {
            const Vec3 direction = random_direction(random);
            points[i] = {direction.x * radii[0], direction.y * radii[1], direction.z * radii[2]};
        }
        const ArenaMark mark = arena.mark();
        const Hull* hull = cook_hull(arena, points, vertex_count);
        WIMBLE_CHECK(hull != nullptr || arena.used() == mark.offset, "failed cook left memory behind");
        // When the points gather on one side the stone comes out flat.
        if (hull != nullptr && hull->vertex_count >= 8 && hull->inner_radius > min_roundness * hull->radius) {
            Vec3* const kept = arena.alloc_array<Vec3>(vertex_count);
            WIMBLE_CHECK(kept != nullptr, "no room for the rubble");
            for (u32 i = 0; i < vertex_count; ++i) {
                kept[i] = points[i];
            }
            kept_points = kept;
            return hull;
        }
        arena.rewind(mark);
    }
}

} // namespace

RubbleGeometry cook_rubble(Arena& arena) {
    // In a full arena the search for stones would never end.
    const ArenaMark start = arena.mark();
    WIMBLE_CHECK(arena.alloc(stone_kinds * (sizeof(Hull) + 20 * sizeof(Vec3) + 64) + 4096) != nullptr, "no room for the rubble");
    arena.rewind(start);

    RubbleGeometry geometry{};
    Random random(20261228);
    for (u32 i = 0; i < stone_kinds; ++i) {
        geometry.stone_point_counts[i] = 8 + i % 13;
        geometry.stones[i] = cook_stone(arena, random, geometry.stone_point_counts[i], geometry.stone_points[i]);
    }

    constexpr u32 cells = 40;
    constexpr u32 side = cells + 1;
    static constexpr f32 half_size = 0.5f * static_cast<f32>(cells);
    Vec3 vertices[side * side];
    for (u32 z = 0; z < side; ++z) {
        for (u32 x = 0; x < side; ++x) {
            vertices[z * side + x] = {static_cast<f32>(x) - half_size, 0.0f, static_cast<f32>(z) - half_size};
        }
    }
    u32 indices[cells * cells * 6];
    u32 count = 0;
    for (u32 z = 0; z < cells; ++z) {
        for (u32 x = 0; x < cells; ++x) {
            const u32 corner = z * side + x;
            const u32 square[6] = {corner, corner + side, corner + side + 1, corner, corner + side + 1, corner + 1};
            for (const u32 index : square) {
                indices[count++] = index;
            }
        }
    }
    geometry.floor = cook_mesh(arena, vertices, side * side, indices, count / 3);
    WIMBLE_CHECK(geometry.floor != nullptr, "no room for the rubble floor");
    return geometry;
}

void build_rubble(World& world, const RubbleGeometry& geometry, u32 count, const Tile* valley) {
    if (valley != nullptr) {
        place_around_origin(world, valley);
    } else {
        ShapeDesc shape;
        shape.type = ShapeType::mesh;
        shape.mesh = geometry.floor;
        BodyDesc body;
        body.type = BodyType::fixed;
        body.shapes = &shape;
        body.shape_count = 1;
        WIMBLE_CHECK(world.create_body(body).generation != 0, "no room for the rubble floor");
    }
    drop_stones(world, geometry, count, valley != nullptr);
}

void drop_stones(const BodySink& world, const RubbleGeometry& geometry, u32 count, bool on_valley) {
    const f64 lowest = on_valley ? 0.8 : 0.5; // the edge of the bowl is 0.2 m high at the corner of the layer

    ShapeDesc shape;
    shape.density = 2000.0f;
    BodyDesc body;
    body.shapes = &shape;
    body.shape_count = 1;
    body.debris = true;
    Random random(4);
    constexpr f64 spacing = 0.72; // the two largest stones do not touch each other
    for (u32 i = 0; i < count; ++i) {
        shape.hull = geometry.stones[i % stone_kinds];
        const Vec3 axis = random_direction(random);
        const f32 w = random.next();
        body.rotation = normalize(Quat{axis.x, axis.y, axis.z, w});
        body.position = {(static_cast<f64>(i % 10) - 4.5) * spacing, lowest + static_cast<f64>(i / 100) * spacing,
                         (static_cast<f64>(i / 10 % 10) - 4.5) * spacing};
        world.add(body);
    }
}

WorldDesc rubble_world() {
    WorldDesc desc;
    desc.max_bodies = 2048;
    desc.max_awake = 2048;
    desc.max_shapes = 2048;
    desc.max_pairs = 65536; // at most 55,600 pairs were measured without the sphere test
    desc.max_manifolds = 16384; // once settled 5,900 surfaces touch, and the solver takes at most this many
    desc.max_joints = 8;
    desc.allow_sleep = false;
    return desc;
}

} // namespace samples::physics
