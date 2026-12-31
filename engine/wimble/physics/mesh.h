#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/physics/tree.h"
#include "wimble/physics/types.h"

namespace wimble::physics {

// The angle the triangle's edge makes with its neighbor. Below 5 degrees it is flat, without a neighbor it is open.
enum class MeshEdge : u8 { flat, concave, convex, open };

struct MeshTriangle {
    u32 vertices[3]; // counterclockwise when seen from the front
    u32 neighbors[3]; // the triangle on the other side of the edge from corner k to the next, no_index if open
    Vec3 normal;
    MeshEdge edges[3];
    u8 material; // not read if the mesh has no has_materials
};

// The form the contact computation reads.
struct TriangleView {
    Vec3 corners[3];
    Vec3 normal;
    Vec3 across[3]; // the normal of the triangle on the other side of the edge, zero if open
    MeshEdge edges[3];
};

// Can only be the shape of a static body. Triangles are one-sided: they do not touch a body whose center of mass is
// behind them. Written by cook_mesh, its arrays are in the caller's memory.
struct TriangleMesh {
    Vec3 bounds_center;
    f32 radius; // from its origin to the farthest corner
    Vec3 bounds_extent;
    u32 vertex_count;
    u32 triangle_count;
    u32 level_count;
    u32 level_first[max_tree_levels];
    const Vec3* vertices;
    const MeshTriangle* triangles; // in the leaf order of the tree
    const TreeNode* nodes;
    bool has_materials; // if not, the shape's material applies

    [[nodiscard]] static bool is_owned(u32) { return true; }
    [[nodiscard]] TriangleView view(u32 index) const;
    // visit(triangle number) for each triangle whose box touches box, always in the same order.
    template <class F>
    void query(const Aabb& box, const F& visit) const {
        visit_tree(nodes, level_first, level_count, box, visit);
    }
};

// corner is one corner of the edge, opposite the neighbor triangle's corner that is not on the edge.
[[nodiscard]] MeshEdge classify_edge(const Vec3& normal, const Vec3& across, const Vec3& corner, const Vec3& opposite);

// Is a normal pointing from the triangle to the body valid for that triangle. A normal that falls on the neighbor
// triangle's face would make the body catch on the edge.
enum class NormalUse : u8 {
    as_is,
    own, // flat or concave edge: the triangle's own normal must be used
    beyond, // went past a convex edge into the neighbor's area, the contact is the neighbor's
};
[[nodiscard]] NormalUse check_normal(const TriangleView& triangle, const Vec3& normal);

} // namespace wimble::physics
