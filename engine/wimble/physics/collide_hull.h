#pragma once

#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/mesh.h"

// The contact of two hulls. All math is in A's axes: rotation and position are the pose of B relative to A.
namespace wimble::physics {

struct FaceQuery {
    f32 separation;
    u32 face;
};
struct EdgeQuery {
    f32 separation;
    u32 edge_a;
    u32 edge_b;
};

// The distance of an axis not looked at or not found.
inline constexpr f32 no_separation = -1e30f;

// Separating axes: A's faces, B's faces, edge pairs. A negative distance is overlap.
struct HullSeparation {
    FaceQuery face_a;
    FaceQuery face_b;
    EdgeQuery edge;
};

// Once an axis farther than margin is found it does not look at the rest. Without all_edges the edge pairs that cannot
// be a better axis than the faces are left out, as in collide_hulls.
[[nodiscard]] HullSeparation find_separation(const Hull& a, const Hull& b, const Quat& rotation, const Vec3& position,
                                             f32 margin, bool all_edges = true);

// face_a, face_b and edge are the axis of a separated pair, tried first in the next computation. reference_b: the
// contact was built on B's face. touching_*: the axis of a touching pair, only for hulls that are expensive to search.
// mesh: A is a triangle mesh, a and b are surface counts (ContactPair).
enum class SatAxis : u8 { none, face_a, face_b, edge, reference_b, touching_a, touching_b, touching_edge, mesh };
struct SatCache {
    SatAxis axis = SatAxis::none;
    u8 a = 0;
    u8 b = 0;
};

// The extent of a hull along an axis given in its own axes.
struct HullRange {
    f32 lower;
    f32 upper;
};
[[nodiscard]] HullRange project_hull(const Hull& hull, const Vec3& axis);

// A point with this bit in its id lies between two crossing edges.
inline constexpr u32 edge_point_id = 1u << 19;

struct HullContactPoint {
    Vec3 on_a; // in A's axes
    Vec3 on_b; // in B's axes
    f32 separation;
    u32 id; // the edges that make the point, does not change when the bodies move a little
};
struct HullContact {
    Vec3 normal; // from A to B, in A's axes
    f32 separation; // along the chosen axis
    u32 point_count;
    HullContactPoint points[4];
    u32 triangles[4]; // the point's triangle, written only by collide_mesh and collide_terrain
};

// Makes contacts up to contact_margin. If reach is farther, points up to that distance also enter the places left empty
// on a touching surface.
[[nodiscard]] HullContact collide_hulls(const Hull& a, const Hull& b, const Quat& rotation, const Vec3& position,
                                        SatCache& cache, f32 reach = contact_margin);

// The axis of a pair collide_hulls found separated, a unit vector pointing from A to B. Zero if cache holds no
// separating axis.
[[nodiscard]] Vec3 separating_axis(const Hull& a, const Hull& b, const Quat& rotation, const SatCache& cache);

// Tries one hull against the triangles of a mesh in turn. The triangle is A.
class TriangleHullCollider {
public:
    // rotation and position are the pose of the hull relative to the mesh.
    TriangleHullCollider(const Hull& hull, const Mat3& rotation, const Vec3& position);
    // The separation of a contact without points does not exceed the true distance. If it returns beyond, the contact
    // belongs to the neighboring triangle.
    NormalUse collide(const TriangleView& triangle, u32 number, HullContact& contact);

private:
    const Hull& hull_;
    Mat3 rotation_;
    Vec3 position_;
    alignas(64) f32 points_[3][Hull::vertex_capacity]; // the hull's corners in the mesh's axes
    Hull triangle_; // a hull of zero thickness with only a front face
};

} // namespace wimble::physics
