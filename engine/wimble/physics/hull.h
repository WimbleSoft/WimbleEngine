#pragma once

#include "wimble/core/simd.h"
#include "wimble/math/mat3.h"
#include "wimble/math/vec.h"

namespace wimble::physics {

// The working form of a convex hull. At most 32 corners, and so at most 60 faces and 90 edges.
//
// The ends of the arrays are filled up to a multiple of eight: an empty corner slot is a copy of an existing corner,
// the normal of an empty face is zero and its distance very large, every value of an empty edge is zero. So the 8-wide
// loops do not have to reject empty slots separately.
//
// Edge k is the half-edges 2k and 2k + 1. The half-edges of a face go counterclockwise when seen from outside.
struct alignas(64) Hull {
    static constexpr u32 vertex_capacity = 32;
    static constexpr u32 face_capacity = 64;
    static constexpr u32 edge_capacity = 96;

    Vec3 bounds_center;
    f32 radius; // from the body's origin to the farthest corner
    Vec3 bounds_extent;
    f32 inner_radius; // from the center of mass to the nearest face
    u32 vertex_count;
    u32 face_count;
    u32 edge_count;
    f32 volume;
    Vec3 center; // center of mass
    Mat3 inertia; // with unit density, relative to the center of mass
    f32 bounds_radius; // from bounds_center to the farthest corner

    alignas(64) f32 vertices[3][vertex_capacity];
    f32 normals[3][face_capacity];
    f32 offsets[face_capacity]; // dot(normal, point) == offset for a point on the face
    f32 edge_points[3][edge_capacity];
    f32 edge_directions[3][edge_capacity]; // unit, in the direction of half-edge 2k
    f32 edge_left[3][edge_capacity]; // the normal of the face of 2k
    f32 edge_right[3][edge_capacity]; // the normal of the face of 2k + 1
    f32 edge_lengths[edge_capacity];

    u8 half_edge_origin[2 * edge_capacity];
    u8 half_edge_next[2 * edge_capacity];
    u8 face_edge[face_capacity]; // one half-edge of the face
};

// The distance of an empty face slot.
inline constexpr f32 unused_face_offset = 1e30f;

template <usize N>
[[nodiscard]] Vec3 get_lane(const f32 (&values)[3][N], u32 index) {
    return {values[0][index], values[1][index], values[2][index]};
}
template <usize N>
void set_lane(f32 (&values)[3][N], u32 index, const Vec3& value) {
    values[0][index] = value.x;
    values[1][index] = value.y;
    values[2][index] = value.z;
}
// first must be a multiple of eight.
template <usize N>
[[nodiscard]] Vec3W<f32x8> load_lanes(const f32 (&values)[3][N], u32 first) {
    return {load_aligned<f32x8>(values[0] + first), load_aligned<f32x8>(values[1] + first),
            load_aligned<f32x8>(values[2] + first)};
}
template <usize N>
void store_lanes(f32 (&values)[3][N], u32 first, const Vec3W<f32x8>& value) {
    store(values[0] + first, value.x);
    store(values[1] + first, value.y);
    store(values[2] + first, value.z);
}

// Adds the faces in order to a hull whose corners are written, and builds the edges from them. Does not fill the empty
// slots.
class HullFaceBuilder {
public:
    explicit HullFaceBuilder(Hull& hull);
    // loop is corner numbers, counterclockwise when seen from outside. Every edge must appear in two faces, in opposite
    // directions.
    void add(const u8* loop, u32 count, const Vec3& normal, f32 offset);

private:
    static constexpr u8 no_edge = 0xFF;

    Hull& hull_;
    u8 edge_between_[Hull::vertex_capacity][Hull::vertex_capacity]; // the half-edge between two corners
};

// Does not check the sizes here, World::create_body stops a broken hull.
[[nodiscard]] Hull make_box(Vec3 half_extents);

} // namespace wimble::physics
