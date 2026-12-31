#include "wimble/physics/mesh.h"

#include "wimble/physics/types.h"

namespace wimble::physics {

namespace {

constexpr f32 own_cosine = 0.9961947f; // 5 degrees
constexpr f32 folded_cosine = -0.999f;
constexpr f32 beyond_sine = 0.05f; // about 3 degrees

} // namespace

TriangleView TriangleMesh::view(u32 index) const {
    const MeshTriangle& triangle = triangles[index];
    TriangleView result{};
    result.normal = triangle.normal;
    for (u32 k = 0; k < 3; ++k) {
        result.corners[k] = vertices[triangle.vertices[k]];
        result.edges[k] = triangle.edges[k];
        if (triangle.neighbors[k] != no_index) {
            result.across[k] = triangles[triangle.neighbors[k]].normal;
        }
    }
    return result;
}

MeshEdge classify_edge(const Vec3& normal, const Vec3& across, const Vec3& corner, const Vec3& opposite) {
    const f32 cosine = dot(normal, across);
    if (cosine > own_cosine) {
        return MeshEdge::flat;
    }
    const bool below = dot(normal, opposite - corner) < 0.0f;
    return below || cosine < folded_cosine ? MeshEdge::convex : MeshEdge::concave;
}

NormalUse check_normal(const TriangleView& triangle, const Vec3& normal) {
    const f32 cosine = dot(normal, triangle.normal);
    if (cosine > own_cosine) {
        return NormalUse::own;
    }
    // The extreme corner in the direction of the normal and the two edges that meet there. The normal's part in the
    // plane is split into the outward directions of the two edges, the edge with the larger share is the edge of the
    // contact.
    u32 corner = 0;
    f32 farthest = 0.0f;
    for (u32 k = 1; k < 3; ++k) {
        const f32 reach = dot(normal, triangle.corners[k] - triangle.corners[0]);
        if (reach > farthest) {
            farthest = reach;
            corner = k;
        }
    }
    const u32 previous = (corner + 2) % 3;
    const Vec3 arriving = normalize(triangle.corners[corner] - triangle.corners[previous]);
    const Vec3 leaving = normalize(triangle.corners[(corner + 1) % 3] - triangle.corners[corner]);
    const bool by_arriving = -dot(normal, leaving) >= dot(normal, arriving);
    const u32 edge = by_arriving ? previous : corner;
    const Vec3& along = by_arriving ? arriving : leaving;

    switch (triangle.edges[edge]) {
    case MeshEdge::convex:
        return dot(normal, cross(along, triangle.across[edge])) > beyond_sine ? NormalUse::beyond : NormalUse::as_is;
    case MeshEdge::open:
        return cosine < -beyond_sine ? NormalUse::own : NormalUse::as_is;
    default:
        return NormalUse::own;
    }
}

} // namespace wimble::physics
