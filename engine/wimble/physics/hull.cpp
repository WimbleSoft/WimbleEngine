#include "wimble/physics/hull.h"

namespace wimble::physics {

HullFaceBuilder::HullFaceBuilder(Hull& hull) : hull_(hull) {
    for (auto& row : edge_between_) {
        for (u8& edge : row) {
            edge = no_edge;
        }
    }
}

void HullFaceBuilder::add(const u8* loop, u32 count, const Vec3& normal, f32 offset) {
    const u32 face = hull_.face_count++;
    set_lane(hull_.normals, face, normal);
    hull_.offsets[face] = offset;

    u8 half_edges[Hull::vertex_capacity] = {};
    for (u32 i = 0; i < count; ++i) {
        const u32 from = loop[i];
        const u32 to = loop[(i + 1) % count];
        const u8 opposite = edge_between_[to][from];
        u32 half_edge = 0;
        if (opposite == no_edge) {
            const u32 edge = hull_.edge_count++;
            half_edge = 2 * edge;
            const Vec3 start = get_lane(hull_.vertices, from);
            set_lane(hull_.edge_points, edge, start);
            const Vec3 along = get_lane(hull_.vertices, to) - start;
            set_lane(hull_.edge_directions, edge, normalize(along));
            hull_.edge_lengths[edge] = length(along);
            set_lane(hull_.edge_left, edge, normal);
        } else {
            half_edge = opposite + 1u;
            set_lane(hull_.edge_right, half_edge / 2, normal);
        }
        half_edges[i] = static_cast<u8>(half_edge);
        edge_between_[from][to] = half_edges[i];
        hull_.half_edge_origin[half_edge] = static_cast<u8>(from);
    }
    hull_.face_edge[face] = half_edges[0];
    for (u32 i = 0; i < count; ++i) {
        hull_.half_edge_next[half_edges[i]] = half_edges[(i + 1) % count];
    }
}

Hull make_box(Vec3 half_extents) {
    constexpr u32 face_count = 6;
    // Bits 0, 1 and 2 of the corner number are the positive side of x, y and z.
    static constexpr u8 loops[face_count][4] = {{1, 3, 7, 5}, {0, 4, 6, 2}, {2, 6, 7, 3},
                                                {0, 1, 5, 4}, {4, 5, 7, 6}, {0, 2, 3, 1}};
    static constexpr Vec3 normals[face_count] = {{1.0f, 0.0f, 0.0f},  {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
                                                 {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f},  {0.0f, 0.0f, -1.0f}};
    const f32 offsets[face_count] = {half_extents.x, half_extents.x, half_extents.y,
                                     half_extents.y, half_extents.z, half_extents.z};

    Hull hull{};
    hull.vertex_count = 8;
    hull.bounds_extent = half_extents;
    hull.radius = length(half_extents);
    hull.bounds_radius = hull.radius;
    const f32 smaller = half_extents.x < half_extents.y ? half_extents.x : half_extents.y;
    hull.inner_radius = smaller < half_extents.z ? smaller : half_extents.z;
    hull.volume = 8.0f * half_extents.x * half_extents.y * half_extents.z;
    const Vec3 squares{half_extents.x * half_extents.x, half_extents.y * half_extents.y,
                       half_extents.z * half_extents.z};
    const f32 third = hull.volume / 3.0f;
    hull.inertia.cx.x = third * (squares.y + squares.z);
    hull.inertia.cy.y = third * (squares.x + squares.z);
    hull.inertia.cz.z = third * (squares.x + squares.y);

    for (u32 i = 0; i < Hull::vertex_capacity; ++i) {
        set_lane(hull.vertices, i,
                 {(i & 1) != 0 ? half_extents.x : -half_extents.x, (i & 2) != 0 ? half_extents.y : -half_extents.y,
                  (i & 4) != 0 ? half_extents.z : -half_extents.z});
    }
    for (u32 i = 0; i < Hull::face_capacity; ++i) {
        hull.offsets[i] = unused_face_offset;
    }
    HullFaceBuilder builder(hull);
    for (u32 face = 0; face < face_count; ++face) {
        builder.add(loops[face], 4, normals[face], offsets[face]);
    }
    return hull;
}

} // namespace wimble::physics
