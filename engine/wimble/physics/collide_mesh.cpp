#include "wimble/physics/collide_mesh.h"

#include "wimble/math/mat3.h"
#include "wimble/physics/contact_points.h"

#include <cmath>
#include <utility>

namespace wimble::physics {

namespace {

constexpr f32 query_reach = 2.0f * contact_margin;
constexpr f32 same_surface_cosine = 0.9961947f; // 5 degrees
constexpr f32 same_point_distance = 0.002f;
constexpr f32 edge_slop = 0.0005f; // so a point on the shared edge of two triangles counts in both

class SurfaceCollector {
public:
    void add(const HullContact& contact, u32 triangle) {
        Surface* surface = nullptr;
        for (u32 i = 0; i < count_ && surface == nullptr; ++i) {
            if (dot(surfaces_[i].normal, contact.normal) > same_surface_cosine) {
                surface = &surfaces_[i];
            }
        }
        f32 deepest = contact.points[0].separation;
        for (u32 i = 1; i < contact.point_count; ++i) {
            deepest = contact.points[i].separation < deepest ? contact.points[i].separation : deepest;
        }
        if (surface == nullptr) {
            if (count_ < max_mesh_surfaces) {
                surface = &surfaces_[count_++];
            } else {
                surface = &surfaces_[0];
                for (Surface& other : surfaces_) {
                    surface = other.separation > surface->separation ? &other : surface;
                }
                if (surface->separation <= deepest) {
                    return;
                }
            }
            surface->normal = contact.normal;
            surface->separation = deepest;
            surface->count = 0;
        } else if (deepest < surface->separation - depth_tolerance) {
            surface->normal = contact.normal;
            surface->separation = deepest;
        }
        for (u32 i = 0; i < contact.point_count; ++i) {
            add_point(*surface, contact.points[i], triangle);
        }
    }

    [[nodiscard]] u32 finish(HullContact (&out)[max_mesh_surfaces]) {
        for (u32 i = 0; i < count_; ++i) {
            reduce(surfaces_[i]);
            HullContact contact{};
            contact.normal = surfaces_[i].normal;
            contact.separation = surfaces_[i].separation;
            contact.point_count = surfaces_[i].count;
            for (u32 k = 0; k < contact.point_count; ++k) {
                contact.points[k] = surfaces_[i].points[k];
                contact.triangles[k] = surfaces_[i].triangles[k];
            }
            u32 place = i;
            for (; place > 0 && out[place - 1].separation > contact.separation; --place) {
                out[place] = out[place - 1];
            }
            out[place] = contact;
        }
        return count_;
    }

private:
    static constexpr u32 point_capacity = 32;
    struct Surface {
        Vec3 normal;
        f32 separation;
        u32 count;
        HullContactPoint points[point_capacity];
        u32 triangles[point_capacity];
    };

    static void reduce(Surface& surface) {
        if (surface.count <= 2) {
            return;
        }
        f32 separations[point_capacity];
        for (u32 i = 0; i < surface.count; ++i) {
            separations[i] = surface.points[i].separation;
        }
        const auto position_of = [&](u32 i) -> const Vec3& { return surface.points[i].on_a; };
        u32 chosen[4] = {};
        const u32 count = choose_points(position_of, separations, surface.count, surface.normal, chosen);
        if (count == 2) {
            // The points are on a line, like a lying capsule: keep the two ends.
            f32 farthest = 0.0f;
            for (u32 i = 0; i < surface.count; ++i) {
                const Vec3 difference = position_of(i) - position_of(chosen[1]);
                if (dot(difference, difference) > farthest) {
                    farthest = dot(difference, difference);
                    chosen[0] = i;
                }
            }
        }
        HullContactPoint kept[4];
        u32 kept_triangles[4];
        for (u32 i = 0; i < count; ++i) {
            kept[i] = surface.points[chosen[i]];
            kept_triangles[i] = surface.triangles[chosen[i]];
        }
        for (u32 i = 0; i < count; ++i) {
            surface.points[i] = kept[i];
            surface.triangles[i] = kept_triangles[i];
        }
        surface.count = count;
    }

    static void add_point(Surface& surface, const HullContactPoint& point, u32 triangle) {
        for (u32 i = 0; i < surface.count; ++i) {
            HullContactPoint& other = surface.points[i];
            const Vec3 difference = other.on_b - point.on_b;
            if (dot(difference, difference) < same_point_distance * same_point_distance) {
                if (point.separation < other.separation - depth_tolerance) {
                    other = point;
                    surface.triangles[i] = triangle;
                }
                return;
            }
        }
        if (surface.count == point_capacity) {
            reduce(surface);
        }
        surface.triangles[surface.count] = triangle;
        surface.points[surface.count++] = point;
    }

    Surface surfaces_[max_mesh_surfaces];
    u32 count_ = 0;
};

f32 clamp_unit(f32 value) {
    return value > 0.0f ? (value < 1.0f ? value : 1.0f) : 0.0f;
}

// Sphere or capsule: the surroundings of the segment from a to a + along. In a sphere along is zero.
struct RoundCollider {
    Vec3 a;
    Vec3 along;
    f32 radius;
    Mat3 to_local;
    Vec3 position;

    [[nodiscard]] HullContactPoint point(const Vec3& on_axis, const Vec3& normal, f32 separation, u32 id) const {
        return {on_axis - normal * (radius + separation), to_local * (on_axis - normal * radius - position), separation,
                id};
    }

    // Relative to the triangle's plane, the two ends of the part of the axis that lies above the triangle.
    void collide_face(const TriangleView& triangle, u32 salt, HullContact& contact) const {
        f32 first = 0.0f;
        f32 last = 1.0f;
        u32 first_id = 0;
        u32 last_id = 1;
        for (u32 k = 0; k < 3; ++k) {
            const Vec3 edge = triangle.corners[(k + 1) % 3] - triangle.corners[k];
            const Vec3 outward = normalize(cross(edge, triangle.normal));
            const f32 distance = dot(outward, a - triangle.corners[k]) - edge_slop;
            const f32 change = dot(outward, along);
            if (distance > 0.0f && distance + change > 0.0f) {
                return;
            }
            if (distance > 0.0f) {
                const f32 t = -distance / change;
                if (t > first) {
                    first = t;
                    first_id = salt ^ (2 + k);
                }
            } else if (distance + change > 0.0f) {
                const f32 t = -distance / change;
                if (t < last) {
                    last = t;
                    last_id = salt ^ (5 + k);
                }
            }
        }
        if (first > last) {
            return;
        }
        contact.normal = triangle.normal;
        const bool single = (last - first) * length(along) < same_point_distance;
        for (u32 k = 0; k < (single ? 1u : 2u); ++k) {
            const Vec3 on_axis = a + along * (k == 0 ? first : last);
            const f32 separation = dot(triangle.normal, on_axis - triangle.corners[0]) - radius;
            if (separation <= contact_margin) {
                contact.points[contact.point_count++] =
                    point(on_axis, triangle.normal, separation, k == 0 ? first_id : last_id);
            }
        }
    }

    NormalUse collide(const TriangleView& triangle, u32 number, HullContact& contact) const {
        contact = {};
        const u32 salt = (number + 1) * 0x9E3779B1u;
        const f32 start = dot(triangle.normal, a - triangle.corners[0]);
        const f32 end = start + dot(triangle.normal, along);
        contact.separation = (start < end ? start : end) - radius;
        if (contact.separation > contact_margin) {
            return NormalUse::own;
        }

        const auto above = [&](const Vec3& p) {
            for (u32 k = 0; k < 3; ++k) {
                const Vec3 edge = triangle.corners[(k + 1) % 3] - triangle.corners[k];
                if (dot(cross(edge, triangle.normal), p - triangle.corners[k]) > 0.0f) {
                    return false;
                }
            }
            return true;
        };
        const bool crosses = (start < 0.0f) != (end < 0.0f) && above(a + along * (start / (start - end)));
        if (crosses) {
            collide_face(triangle, salt, contact);
            return NormalUse::own;
        }

        f32 nearest = 1e30f; // squared distance
        bool on_face = false;
        if (above(a)) {
            nearest = start * start;
            on_face = true;
        }
        if (above(a + along) && end * end < nearest) {
            nearest = end * end;
            on_face = true;
        }
        Vec3 on_axis{};
        Vec3 on_triangle{};
        u32 nearest_edge = 0;
        const f32 along_square = dot(along, along);
        for (u32 k = 0; k < 3; ++k) {
            // The closest points of two segments.
            const Vec3 edge = triangle.corners[(k + 1) % 3] - triangle.corners[k];
            const Vec3 between = a - triangle.corners[k];
            const f32 edge_square = dot(edge, edge);
            const f32 mixed = dot(along, edge);
            const f32 c = dot(along, between);
            const f32 f = dot(edge, between);
            const f32 determinant = along_square * edge_square - mixed * mixed;
            f32 s = 0.0f;
            if (determinant > 1e-6f * along_square * edge_square) {
                s = clamp_unit((mixed * f - c * edge_square) / determinant);
            }
            const f32 t = clamp_unit((mixed * s + f) / edge_square);
            s = along_square > 0.0f ? clamp_unit((mixed * t - c) / along_square) : 0.0f;
            const Vec3 p = a + along * s;
            const Vec3 q = triangle.corners[k] + edge * t;
            const f32 square = dot(p - q, p - q);
            if (square < nearest) {
                nearest = square;
                on_face = false;
                on_axis = p;
                on_triangle = q;
                nearest_edge = k;
            }
        }

        const f32 distance = std::sqrt(nearest);
        contact.separation = distance - radius;
        if (contact.separation > contact_margin) {
            return NormalUse::own;
        }
        if (on_face || distance < 1e-6f) {
            collide_face(triangle, salt, contact);
            return NormalUse::own;
        }
        const Vec3 normal = (on_axis - on_triangle) * (1.0f / distance);
        const NormalUse use = check_normal(triangle, normal);
        if (use == NormalUse::own) {
            collide_face(triangle, salt, contact);
            return use;
        }
        contact.normal = normal;
        contact.point_count = 1;
        contact.points[0] = point(on_axis, normal, contact.separation, salt ^ (8 + nearest_edge));
        return use;
    }
};

// Mesh is TriangleMesh or Terrain. center is the middle of the body in the mesh's axes.
template <class Mesh, class Collider>
u32 collide_triangles(const Mesh& mesh, const Aabb& box, const Vec3& center, Collider& collider,
                      HullContact (&surfaces)[max_mesh_surfaces], f32& separation) {
    SurfaceCollector collector;
    HullContact skipped{};
    bool claimed_outside = false; // the contact belongs to the neighboring tile
    separation = query_reach;
    mesh.query(box, [&](u32 number) {
        const TriangleView triangle = mesh.view(number);
        const f32 height = dot(triangle.normal, center - triangle.corners[0]);
        const bool owned = Mesh::is_owned(number);
        if (height < 0.0f) {
            // It cannot touch until its middle gets in front.
            separation = owned && contact_margin - height < separation ? contact_margin - height : separation;
            return;
        }
        HullContact contact;
        const NormalUse use = collider.collide(triangle, number, contact);
        separation = owned && contact.separation < separation ? contact.separation : separation;
        if (contact.point_count == 0) {
            return;
        }
        if (use != NormalUse::beyond) {
            if (owned) {
                collector.add(contact, number);
            } else {
                claimed_outside = true;
            }
        } else if (owned && (skipped.point_count == 0 || contact.separation < skipped.separation)) {
            skipped = contact;
            for (u32& from : skipped.triangles) {
                from = number;
            }
        }
    });
    u32 count = collector.finish(surfaces);
    if (count == 0 && skipped.point_count != 0 && !claimed_outside) {
        // The neighbor did not claim it either, the body must not be left with nothing.
        surfaces[0] = skipped;
        count = 1;
    }
    return count;
}

Aabb box_around(const Vec3& center, const Vec3& extent) {
    const Vec3 reach = extent + Vec3{query_reach, query_reach, query_reach};
    Aabb box{};
    box.lower = center - reach;
    box.upper = center + reach;
    return box;
}

template <class Mesh>
u32 collide_with(const Mesh& mesh, const Shape& b, const Quat& rotation, const Vec3& position,
                 HullContact (&surfaces)[max_mesh_surfaces], f32& separation) {
    const Mat3 turned = mat3_from_quat(rotation);
    if (b.type == ShapeType::hull) {
        const Hull& hull = *b.hull;
        const Vec3 e = hull.bounds_extent;
        const Vec3 extent{std::abs(turned.cx.x) * e.x + std::abs(turned.cy.x) * e.y + std::abs(turned.cz.x) * e.z,
                          std::abs(turned.cx.y) * e.x + std::abs(turned.cy.y) * e.y + std::abs(turned.cz.y) * e.z,
                          std::abs(turned.cx.z) * e.x + std::abs(turned.cy.z) * e.y + std::abs(turned.cz.z) * e.z};
        const Aabb box = box_around(turned * hull.bounds_center + position, extent);
        TriangleHullCollider collider(hull, turned, position);
        return collide_triangles(mesh, box, turned * hull.center + position, collider, surfaces, separation);
    }
    const Vec3 half = turned.cy * b.round.half_height;
    const f32 r = b.round.radius;
    const Aabb box =
        box_around(position, {std::abs(half.x) + r, std::abs(half.y) + r, std::abs(half.z) + r});
    const RoundCollider collider{position - half, half * 2.0f, r, transpose(turned), position};
    return collide_triangles(mesh, box, position, collider, surfaces, separation);
}

} // namespace

u32 collide_mesh(const TriangleMesh& mesh, const Shape& b, const Quat& rotation, const Vec3& position,
                 HullContact (&surfaces)[max_mesh_surfaces], f32& separation) {
    return collide_with(mesh, b, rotation, position, surfaces, separation);
}

u32 collide_terrain(const Terrain& terrain, const Shape& b, const Quat& rotation, const Vec3& position,
                    HullContact (&surfaces)[max_mesh_surfaces], f32& separation) {
    return collide_with(terrain, b, rotation, position, surfaces, separation);
}

} // namespace wimble::physics
