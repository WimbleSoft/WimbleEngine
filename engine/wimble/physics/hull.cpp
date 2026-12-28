#include "wimble/physics/hull.h"

namespace wimble::physics {

Hull make_box(Vec3 half_extents) {
    constexpr u32 vertex_count = 8;
    constexpr u32 face_count = 6;
    // Köşe numarasının 0., 1. ve 2. biti x, y ve z'nin artı tarafıdır.
    static constexpr u8 loops[face_count][4] = {{1, 3, 7, 5}, {0, 4, 6, 2}, {2, 6, 7, 3},
                                                {0, 1, 5, 4}, {4, 5, 7, 6}, {0, 2, 3, 1}};
    static constexpr Vec3 normals[face_count] = {{1.0f, 0.0f, 0.0f},  {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
                                                 {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f},  {0.0f, 0.0f, -1.0f}};
    const f32 offsets[face_count] = {half_extents.x, half_extents.x, half_extents.y,
                                     half_extents.y, half_extents.z, half_extents.z};

    Hull hull{};
    hull.vertex_count = vertex_count;
    hull.face_count = face_count;
    hull.bounds_extent = half_extents;
    hull.radius = length(half_extents);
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

    constexpr u8 no_edge = 0xFF;
    u8 edge_between[vertex_count][vertex_count];
    for (auto& row : edge_between) {
        for (u8& edge : row) {
            edge = no_edge;
        }
    }
    for (u32 face = 0; face < face_count; ++face) {
        set_lane(hull.normals, face, normals[face]);
        hull.offsets[face] = offsets[face];

        u8 half_edges[4];
        for (u32 i = 0; i < 4; ++i) {
            const u32 from = loops[face][i];
            const u32 to = loops[face][(i + 1) % 4];
            const u8 opposite = edge_between[to][from];
            u32 half_edge = 0;
            if (opposite == no_edge) {
                const u32 edge = hull.edge_count++;
                half_edge = 2 * edge;
                const Vec3 start = get_lane(hull.vertices, from);
                set_lane(hull.edge_points, edge, start);
                const Vec3 along = get_lane(hull.vertices, to) - start;
                set_lane(hull.edge_directions, edge, normalize(along));
                hull.edge_lengths[edge] = length(along);
                set_lane(hull.edge_left, edge, normals[face]);
            } else {
                half_edge = opposite + 1u;
                set_lane(hull.edge_right, half_edge / 2, normals[face]);
            }
            half_edges[i] = static_cast<u8>(half_edge);
            edge_between[from][to] = half_edges[i];
            hull.half_edge_origin[half_edge] = static_cast<u8>(from);
        }
        hull.face_edge[face] = half_edges[0];
        for (u32 i = 0; i < 4; ++i) {
            hull.half_edge_next[half_edges[i]] = half_edges[(i + 1) % 4];
        }
    }
    return hull;
}

} // namespace wimble::physics
