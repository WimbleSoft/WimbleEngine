#include "wimble/physics/collide_hull.h"

#include "wimble/core/simd.h"
#include "wimble/math/mat3.h"
#include "wimble/physics/contact_points.h"
#include "wimble/physics/types.h"

#include <bit>
#include <cmath>
#include <utility>

namespace wimble::physics {

namespace {

// An edge contact is a single point, a face contact up to four: the edge is chosen only if it is clearly better.
constexpr f32 edge_preference = 0.0025f;
// The same one of two equal faces must always be chosen, otherwise the ids of the points would change with every
// computation.
constexpr f32 face_preference = 0.0005f;
// On equal boxes stacked on each other a corner lies exactly on the clip plane. The margin keeps rounding from turning
// it into an intersection.
constexpr f32 clip_slop = 0.0005f;
// With more edge pairs than this a full search is expensive, so the touching axis is stored too. Two boxes have 144.
constexpr u32 cheap_edge_pairs = 144;
// A stored touching axis is dropped when deeper than this. A contact point at depth d is at most d away from the other
// body, so the bodies may in fact be d apart as well: the depth is off by at most 2d, 1 cm.
constexpr f32 max_cached_depth = 0.005f;
// The rounding difference between the heights of the same corner computed in two ways.
constexpr f32 height_rounding = 0.00001f;
// When the stored edge axis gets this close to a face, a face contact is tried, cosine.
constexpr f32 near_face_cosine = 0.98f;
// The axis of two nearly parallel edges is nothing but rounding error, sine squared.
constexpr f32 min_edge_sine_squared = 4e-6f;

// Of a distance of a few meters, computed in two ways.
constexpr f32 bound_rounding = 0.00001f;

using Wide3 = Vec3W<f32x8>;

struct alignas(64) FramePoints {
    f32 at[3][Hull::vertex_capacity];
};

struct WideRotation {
    Wide3 cx;
    Wide3 cy;
    Wide3 cz;
};

Wide3 splat3(const Vec3& v) {
    return {splat<f32x8>(v.x), splat<f32x8>(v.y), splat<f32x8>(v.z)};
}

WideRotation widen(const Mat3& m) {
    return {splat3(m.cx), splat3(m.cy), splat3(m.cz)};
}

Wide3 turn(const WideRotation& m, const Wide3& v) {
    return {fma(m.cz.x, v.z, fma(m.cy.x, v.y, m.cx.x * v.x)), fma(m.cz.y, v.z, fma(m.cy.y, v.y, m.cx.y * v.x)),
            fma(m.cz.z, v.z, fma(m.cy.z, v.y, m.cx.z * v.x))};
}

void transform_vertices(const Hull& hull, const Mat3& rotation, const Vec3& position, FramePoints& out) {
    const WideRotation wide_rotation = widen(rotation);
    const Wide3 wide_position = splat3(position);
    for (u32 i = 0; i < hull.vertex_count; i += 8) {
        store_lanes(out.at, i, turn(wide_rotation, load_lanes(hull.vertices, i)) + wide_position);
    }
}

HullRange project(const f32 (&points)[3][Hull::vertex_capacity], u32 count, const Vec3& axis) {
    const Wide3 wide_axis = splat3(axis);
    f32x8 lower = dot(wide_axis, load_lanes(points, 0));
    f32x8 upper = lower;
    for (u32 i = 8; i < count; i += 8) {
        const f32x8 distance = dot(wide_axis, load_lanes(points, i));
        lower = min(lower, distance);
        upper = max(upper, distance);
    }
    alignas(simd_alignment) f32 lowers[8];
    alignas(simd_alignment) f32 uppers[8];
    store(lowers, lower);
    store(uppers, upper);
    HullRange range{lowers[0], uppers[0]};
    for (u32 lane = 1; lane < 8; ++lane) {
        range.lower = lowers[lane] < range.lower ? lowers[lane] : range.lower;
        range.upper = uppers[lane] > range.upper ? uppers[lane] : range.upper;
    }
    return range;
}

// The lanes are faces, the loop is over points: no horizontal minimum has to be found.
FaceQuery query_faces(const Hull& hull, const FramePoints& points, u32 point_count) {
    FaceQuery best{no_separation, 0};
    for (u32 first = 0; first < hull.face_count; first += 8) {
        const Wide3 normal = load_lanes(hull.normals, first);
        f32x8 nearest = splat<f32x8>(-no_separation);
        for (u32 i = 0; i < point_count; ++i) {
            nearest = min(nearest, dot(normal, splat3(get_lane(points.at, i))));
        }
        alignas(simd_alignment) f32 separations[8];
        store(separations, nearest - load_aligned<f32x8>(hull.offsets + first));
        for (u32 lane = 0; lane < 8 && first + lane < hull.face_count; ++lane) {
            if (separations[lane] > best.separation) {
                best = {separations[lane], first + lane};
            }
        }
    }
    return best;
}

// Edges through which an axis better than floor can pass. The axis lies on the arc between the normals of the edge's two
// faces, and along it the other body reaches back from its center at least by the radius of the sphere inside it. So the
// separation is at most the largest dot(n, center - edge) on the arc minus that radius. center is the other body's, in
// this one's axes. Returns how many there are.
u32 find_edges_above(const Hull& hull, const Vec3& center, f32 inner_radius, f32 floor, u8 (&found)[Hull::edge_capacity]) {
    const Wide3 wide_center = splat3(center);
    const f32x8 zero = splat<f32x8>(0.0f);
    const f32x8 limit = splat<f32x8>(floor + inner_radius - bound_rounding);
    u32 count = 0;
    for (u32 first = 0; first < hull.edge_count; first += 8) {
        const Wide3 to_center = wide_center - load_lanes(hull.edge_points, first);
        const Wide3 left = load_lanes(hull.edge_left, first);
        const Wide3 right = load_lanes(hull.edge_right, first);
        const f32x8 on_left = dot(left, to_center);
        const f32x8 on_right = dot(right, to_center);
        const f32x8 along = dot(load_lanes(hull.edge_directions, first), to_center);
        const f32x8 cosine = dot(left, right);
        // The two sides of a triangle have opposite normals, every direction around the edge lies between them.
        const auto inside =
            mask_or(less(cosine, splat<f32x8>(-0.9999f)),
                    mask_and(less_equal(cosine * on_right, on_left), less_equal(cosine * on_left, on_right)));
        const f32x8 across = sqrt(max(fnma(along, along, dot(to_center, to_center)), zero));
        const f32x8 highest = select(inside, across, max(on_left, on_right));
        for (u32 lanes = bits(less(limit, highest)); lanes != 0; lanes &= lanes - 1) {
            const u32 edge = first + static_cast<u32>(std::countr_zero(lanes));
            if (edge < hull.edge_count) {
                found[count++] = static_cast<u8>(edge);
            }
        }
    }
    return count;
}

// An edge pair can be the closest axis only if their arcs on the Gauss map intersect. Since E = left x right, the
// intersection is read from the sign of the products of the face normals with the direction of the other edge. The
// direction of the axis that points out of A comes from the same sign.
//
// Pairs that cannot separate by more than floor may be left out.
EdgeQuery query_edges(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position, f32 floor) {
    const EdgeQuery nothing{no_separation, 0, 0};
    u8 edges_a[Hull::edge_capacity];
    u8 edges_b[Hull::edge_capacity];
    const u32 count_a = find_edges_above(a, rotation * b.center + position, b.inner_radius, floor, edges_a);
    if (count_a == 0) {
        return nothing;
    }
    const u32 count_b =
        find_edges_above(b, transpose(rotation) * (a.center - position), a.inner_radius, floor, edges_b);
    if (count_b == 0) {
        return nothing;
    }

    struct alignas(64) FrameEdges {
        f32 points[3][Hull::edge_capacity];
        f32 directions[3][Hull::edge_capacity];
        f32 left[3][Hull::edge_capacity];
        f32 right[3][Hull::edge_capacity];
    };
    FrameEdges edges;
    // Zero directions are never chosen.
    for (u32 i = 0; i < ((count_b + 7) & ~7u); ++i) {
        const bool used = i < count_b;
        const u32 edge = used ? edges_b[i] : 0;
        set_lane(edges.points, i, get_lane(b.edge_points, edge));
        set_lane(edges.directions, i, used ? get_lane(b.edge_directions, edge) : Vec3{});
        set_lane(edges.left, i, get_lane(b.edge_left, edge));
        set_lane(edges.right, i, get_lane(b.edge_right, edge));
    }
    const WideRotation wide_rotation = widen(rotation);
    const Wide3 wide_position = splat3(position);
    for (u32 i = 0; i < count_b; i += 8) {
        store_lanes(edges.points, i, turn(wide_rotation, load_lanes(edges.points, i)) + wide_position);
        store_lanes(edges.directions, i, turn(wide_rotation, load_lanes(edges.directions, i)));
        store_lanes(edges.left, i, turn(wide_rotation, load_lanes(edges.left, i)));
        store_lanes(edges.right, i, turn(wide_rotation, load_lanes(edges.right, i)));
    }

    alignas(simd_alignment) static constexpr f32 lane_numbers[8] = {0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f};
    const f32x8 lane_number = load_aligned<f32x8>(lane_numbers);
    const f32x8 zero = splat<f32x8>(0.0f);
    const f32x8 min_square = splat<f32x8>(min_edge_sine_squared);
    f32x8 best = splat<f32x8>(no_separation);
    f32x8 best_a = zero;
    f32x8 best_b = zero;
    for (u32 k = 0; k < count_a; ++k) {
        const u32 i = edges_a[k];
        const Wide3 point_a = splat3(get_lane(a.edge_points, i));
        const Wide3 direction_a = splat3(get_lane(a.edge_directions, i));
        const Wide3 left_a = splat3(get_lane(a.edge_left, i));
        const Wide3 right_a = splat3(get_lane(a.edge_right, i));
        const f32x8 number_a = splat<f32x8>(static_cast<f32>(i));
        for (u32 j = 0; j < count_b; j += 8) {
            const Wide3 direction_b = load_lanes(edges.directions, j);
            const f32x8 left_a_b = dot(left_a, direction_b);
            const f32x8 right_a_b = dot(right_a, direction_b);
            const f32x8 left_b_a = dot(load_lanes(edges.left, j), direction_a);
            const f32x8 right_b_a = dot(load_lanes(edges.right, j), direction_a);
            const auto crossing = mask_and(less(left_a_b * right_a_b, zero),
                                           mask_and(less(left_b_a * right_b_a, zero), less(left_b_a * right_a_b, zero)));

            const Wide3 axis = cross(direction_a, direction_b);
            const f32x8 square = dot(axis, axis);
            const f32x8 along = dot(axis, load_lanes(edges.points, j) - point_a) / sqrt(max(square, min_square));
            const f32x8 separation = select(less(left_a_b, zero), neg(along), along);

            const auto better = mask_and(mask_and(crossing, less(min_square, square)), less(best, separation));
            best = select(better, separation, best);
            best_a = select(better, number_a, best_a);
            best_b = select(better, lane_number + splat<f32x8>(static_cast<f32>(j)), best_b);
        }
    }

    alignas(simd_alignment) f32 separations[8];
    alignas(simd_alignment) f32 numbers_a[8];
    alignas(simd_alignment) f32 numbers_b[8];
    store(separations, best);
    store(numbers_a, best_a);
    store(numbers_b, best_b);
    u32 chosen = 0;
    for (u32 lane = 1; lane < 8; ++lane) {
        if (separations[lane] > separations[chosen]) {
            chosen = lane;
        }
    }
    return {separations[chosen], static_cast<u32>(numbers_a[chosen]), edges_b[static_cast<u32>(numbers_b[chosen])]};
}

// The unit axis of the edge pair pointing from A to B, in A's axes.
Vec3 edge_axis(const Hull& a, u32 edge_a, const Vec3& direction_b) {
    const Vec3 axis = normalize(cross(get_lane(a.edge_directions, edge_a), direction_b));
    return dot(get_lane(a.edge_left, edge_a), direction_b) < 0.0f ? -axis : axis;
}

f32 cached_separation(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position,
                      const SatCache& cache) {
    FramePoints points;
    switch (cache.axis) {
    case SatAxis::face_a:
        transform_vertices(b, rotation, position, points);
        return project(points.at, b.vertex_count, get_lane(a.normals, cache.a)).lower - a.offsets[cache.a];
    case SatAxis::face_b: {
        const Mat3 inverse = transpose(rotation);
        transform_vertices(a, inverse, -(inverse * position), points);
        return project(points.at, a.vertex_count, get_lane(b.normals, cache.b)).lower - b.offsets[cache.b];
    }
    case SatAxis::edge: {
        const Vec3 axis = edge_axis(a, cache.a, rotation * get_lane(b.edge_directions, cache.b));
        transform_vertices(b, rotation, position, points);
        return project(points.at, b.vertex_count, axis).lower - project(a.vertices, a.vertex_count, axis).upper;
    }
    default:
        return no_separation;
    }
}

// in and out are the labels of the polygon edges entering and leaving the corner: the half-edge of the incident face or
// clip_label + the half-edge of the clipping face. At a corner outside the opposite face both are corner_label +
// corner.
struct ClipVertex {
    Vec3 position;
    u16 in;
    u16 out;
};
constexpr u32 clip_label = 256;
constexpr u32 corner_label = clip_label + 2 * Hull::edge_capacity;
constexpr u32 label_bits = 9;
static_assert(corner_label + Hull::vertex_capacity <= 1u << label_bits);
constexpr u32 id_flipped = 1u << (2 * label_bits);
constexpr u32 id_edges = edge_point_id;
static_assert(id_edges > id_flipped);

// A face with 32 corners and 32 clip planes give at most 64 corners, the rest is for rounding.
constexpr u32 polygon_capacity = 80;
struct Polygon {
    ClipVertex vertices[polygon_capacity];
    u32 count = 0;

    void add(const Vec3& position, u32 in, u32 out) {
        if (count < polygon_capacity) {
            vertices[count++] = {position, static_cast<u16>(in), static_cast<u16>(out)};
        }
    }
};

void clip_polygon(const Polygon& polygon, const Vec3& normal, f32 offset, u32 label, Polygon& out) {
    out.count = 0;
    if (polygon.count == 0) {
        return;
    }
    f32 distance = dot(normal, polygon.vertices[0].position) - offset;
    const f32 first_distance = distance;
    for (u32 i = 0; i < polygon.count; ++i) {
        const bool last = i + 1 == polygon.count;
        const ClipVertex& vertex = polygon.vertices[i];
        const ClipVertex& next = polygon.vertices[last ? 0 : i + 1];
        const f32 next_distance = last ? first_distance : dot(normal, next.position) - offset;
        const bool inside = distance <= 0.0f;
        const bool next_inside = next_distance <= 0.0f;
        if (inside) {
            out.add(vertex.position, vertex.in, vertex.out);
        }
        if (inside != next_inside) {
            const f32 t = distance / (distance - next_distance);
            const Vec3 crossing = vertex.position + (next.position - vertex.position) * t;
            if (inside) {
                out.add(crossing, vertex.out, label);
            } else {
                out.add(crossing, label, vertex.out);
            }
        }
        distance = next_distance;
    }
}

// A corner's id is its number: the same corner keeps its impulse even if the opposite face changes.
u32 point_id(const Hull& incident, const ClipVertex& vertex) {
    const u32 in = vertex.in;
    const u32 out = vertex.out;
    if (in >= corner_label) {
        return in - corner_label;
    }
    if (in < clip_label && out < clip_label) {
        return incident.half_edge_origin[out];
    }
    return in | (out << label_bits);
}

// Points farther than the contact margin that can still reach the surface in this step, at most the nearest four,
// nearest first.
struct FarPoints {
    ClipVertex vertices[4];
    f32 separations[4];
    u32 count = 0;

    void offer(const ClipVertex& vertex, f32 separation) {
        u32 place = count < 4 ? count++ : 4u;
        for (; place != 0 && separations[place - 1] > separation; --place) {
            if (place < 4) {
                vertices[place] = vertices[place - 1];
                separations[place] = separations[place - 1];
            }
        }
        if (place < 4) {
            vertices[place] = vertex;
            separations[place] = separation;
        }
    }
};

struct LoadedFace {
    u32 lowest; // position of the lowest corner in the polygon
    f32 height; // its height along the normal
    u32 corners; // the corners of the face, a bit set
};

// Lays out the face's corners into a polygon.
LoadedFace load_face(const Hull& hull, u32 face, const Mat3& rotation, const Vec3& position, const Vec3& normal,
                     Polygon& polygon) {
    polygon.count = 0;
    LoadedFace loaded{0, 1e30f, 0};
    const u32 start = hull.face_edge[face];
    u32 half_edge = start;
    u32 previous = 0;
    do {
        const u32 vertex = hull.half_edge_origin[half_edge];
        const Vec3 corner = rotation * get_lane(hull.vertices, vertex) + position;
        const f32 height = dot(normal, corner);
        loaded.corners |= 1u << vertex;
        if (height < loaded.height) {
            loaded.lowest = polygon.count;
            loaded.height = height;
        }
        polygon.add(corner, previous, half_edge);
        previous = half_edge;
        half_edge = hull.half_edge_next[half_edge];
    } while (half_edge != start);
    polygon.vertices[0].in = static_cast<u16>(previous);
    return loaded;
}

// Among the faces with a corner that goes below limit along direction, the one whose normal is most opposite to
// direction, or fallback if there is none.
u32 find_lowest_face(const Hull& hull, const Vec3& direction, f32 limit, u32 fallback) {
    u32 chosen = fallback;
    f32 most_opposed = 2.0f;
    for (u32 face = 0; face < hull.face_count; ++face) {
        const f32 cosine = dot(get_lane(hull.normals, face), direction);
        if (cosine >= most_opposed) {
            continue;
        }
        const u32 start = hull.face_edge[face];
        u32 half_edge = start;
        do {
            if (dot(direction, get_lane(hull.vertices, hull.half_edge_origin[half_edge])) <= limit) {
                most_opposed = cosine;
                chosen = face;
                break;
            }
            half_edge = hull.half_edge_next[half_edge];
        } while (half_edge != start);
    }
    return chosen;
}

// rotation and position are the pose of incident relative to reference. flipped: reference is B. contact.separation
// comes in as the distance of incident's corner closest to the face. must_touch: if clipping comes back empty, that
// corner becomes the single point. reach: on a touching surface, points up to this distance fill the places left empty.
void build_face_contact(const Hull& reference, u32 face, const Hull& incident, const Mat3& rotation,
                        const Vec3& position, bool flipped, bool must_touch, f32 reach, HullContact& contact) {
    const Vec3 normal = get_lane(reference.normals, face);
    const Mat3 inverse = transpose(rotation);
    const Vec3 normal_in_incident = inverse * normal;

    // The opposite face: the one whose normal is most opposite.
    u32 incident_face = 0;
    f32 most_opposed = 2.0f;
    const Wide3 wide_normal = splat3(normal_in_incident);
    for (u32 first = 0; first < incident.face_count; first += 8) {
        alignas(simd_alignment) f32 cosines[8];
        store(cosines, dot(load_lanes(incident.normals, first), wide_normal));
        for (u32 lane = 0; lane < 8 && first + lane < incident.face_count; ++lane) {
            if (cosines[lane] < most_opposed) {
                most_opposed = cosines[lane];
                incident_face = first + lane;
            }
        }
    }

    Polygon buffers[2];
    Polygon* polygon = &buffers[0];
    Polygon* clipped = &buffers[1];
    LoadedFace loaded = load_face(incident, incident_face, rotation, position, normal, *polygon);
    const f32 limit =
        reference.offsets[face] + contact.separation + (must_touch ? height_rounding : depth_tolerance);
    if (loaded.height > limit) {
        // On an angular rock the face with the most opposite normal may not touch the deepest corner. Clipping with it
        // misses the deep point.
        incident_face = find_lowest_face(incident, normal_in_incident, limit - dot(normal, position), incident_face);
        loaded = load_face(incident, incident_face, rotation, position, normal, *polygon);
    }
    const ClipVertex deepest = polygon->vertices[loaded.lowest];

    Vec3 sides[Hull::vertex_capacity];
    f32 side_offsets[Hull::vertex_capacity];
    u32 side_count = 0;
    const u32 reference_start = reference.face_edge[face];
    u32 half_edge = reference_start;
    do {
        const Vec3 stored = get_lane(reference.edge_directions, half_edge / 2);
        const Vec3 direction = (half_edge & 1) != 0 ? -stored : stored;
        const Vec3 side = cross(direction, normal);
        const f32 offset =
            dot(side, get_lane(reference.vertices, reference.half_edge_origin[half_edge])) + clip_slop;
        clip_polygon(*polygon, side, offset, clip_label + half_edge, *clipped);
        std::swap(polygon, clipped);
        sides[side_count] = side;
        side_offsets[side_count] = offset;
        ++side_count;
        half_edge = reference.half_edge_next[half_edge];
    } while (half_edge != reference_start);

    f32 separations[polygon_capacity];
    u32 count = 0;
    FarPoints far_points;
    const auto sort_out = [&](const ClipVertex& vertex, f32 separation) {
        if (separation <= contact_margin) {
            polygon->vertices[count] = vertex;
            separations[count] = separation;
            ++count;
        } else if (separation <= reach) {
            far_points.offer(vertex, separation);
        }
    };
    for (u32 i = 0; i < polygon->count; ++i) {
        const ClipVertex vertex = polygon->vertices[i];
        sort_out(vertex, dot(normal, vertex.position) - reference.offsets[face]);
    }
    if (count == 0 && must_touch) {
        polygon->vertices[0] = deepest;
        separations[0] = loaded.height - reference.offsets[face];
        count = 1;
    }

    // Corners outside the opposite face can be close to the surface too. If they were not candidates, the corner of a
    // rolling body would sink in until the surface is computed again.
    const f32x8 highest = splat<f32x8>(reach + reference.offsets[face] - dot(normal, position));
    u32 near_corners = 0;
    for (u32 first = 0; first < incident.vertex_count; first += 8) {
        near_corners |= bits(less_equal(dot(load_lanes(incident.vertices, first), wide_normal), highest)) << first;
    }
    near_corners &= ~loaded.corners;
    for (; near_corners != 0 && count < polygon_capacity; near_corners &= near_corners - 1) {
        const u32 corner = static_cast<u32>(std::countr_zero(near_corners));
        if (corner >= incident.vertex_count) {
            break; // the copies at the end of the group of eight
        }
        const Vec3 at = rotation * get_lane(incident.vertices, corner) + position;
        bool above = true;
        for (u32 i = 0; i < side_count && above; ++i) {
            above = dot(sides[i], at) <= side_offsets[i];
        }
        if (above) {
            const u16 label = static_cast<u16>(corner_label + corner);
            sort_out({at, label, label}, dot(normal, at) - reference.offsets[face]);
        }
    }

    u32 chosen[4] = {};
    contact.normal = flipped ? -normal_in_incident : normal;
    const ClipVertex* vertices = polygon->vertices;
    const u32 touching = choose_points([vertices](u32 i) -> const Vec3& { return vertices[i].position; }, separations,
                                       count, normal, chosen);
    contact.point_count = 0;
    const auto add_point = [&](const ClipVertex& vertex, f32 separation) {
        const Vec3 on_incident = inverse * (vertex.position - position);
        const Vec3 on_reference = vertex.position - normal * separation;
        const u32 id = point_id(incident, vertex) | (flipped ? id_flipped : 0u);
        contact.points[contact.point_count++] = {flipped ? on_incident : on_reference,
                                                 flipped ? on_reference : on_incident, separation, id};
    };
    for (u32 i = 0; i < touching; ++i) {
        add_point(vertices[chosen[i]], separations[chosen[i]]);
    }
    for (u32 i = 0; touching != 0 && i < far_points.count && contact.point_count < 4; ++i) {
        add_point(far_points.vertices[i], far_points.separations[i]);
    }
}

f32 clamp(f32 value, f32 upper) {
    return value > 0.0f ? (value < upper ? value : upper) : 0.0f;
}

f32 edge_length(const Hull& hull, u32 edge) {
    return length(get_lane(hull.vertices, hull.half_edge_origin[2 * edge + 1]) - get_lane(hull.edge_points, edge));
}

void build_edge_contact(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position,
                        const EdgeQuery& edge, HullContact& contact) {
    const Vec3 point_a = get_lane(a.edge_points, edge.edge_a);
    const Vec3 direction_a = get_lane(a.edge_directions, edge.edge_a);
    const Vec3 local_point_b = get_lane(b.edge_points, edge.edge_b);
    const Vec3 local_direction_b = get_lane(b.edge_directions, edge.edge_b);
    const Vec3 direction_b = rotation * local_direction_b;

    // The closest points of two lines. Parallel pairs are rejected in the query, so the denominator is never zero.
    const Vec3 between = rotation * local_point_b + position - point_a;
    const f32 cosine = dot(direction_a, direction_b);
    const f32 along_a = dot(between, direction_a);
    const f32 along_b = dot(between, direction_b);
    const Vec3 axis = cross(direction_a, direction_b);
    const f32 t_a = (along_a - cosine * along_b) / dot(axis, axis);
    const f32 t_b = cosine * t_a - along_b;

    contact.normal = edge_axis(a, edge.edge_a, direction_b);
    contact.separation = edge.separation;
    contact.point_count = 1;
    contact.points[0] = {point_a + direction_a * clamp(t_a, edge_length(a, edge.edge_a)),
                         local_point_b + local_direction_b * clamp(t_b, edge_length(b, edge.edge_b)), edge.separation,
                         edge.edge_a | (edge.edge_b << label_bits) | id_edges};
}

HullSeparation find_separation_with(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position,
                                    f32 margin, bool all_edges) {
    HullSeparation result{{no_separation, 0}, {no_separation, 0}, {no_separation, 0, 0}};
    FramePoints points;
    transform_vertices(b, rotation, position, points);
    result.face_a = query_faces(a, points, b.vertex_count);
    if (result.face_a.separation > margin) {
        return result;
    }
    const Mat3 inverse = transpose(rotation);
    transform_vertices(a, inverse, -(inverse * position), points);
    result.face_b = query_faces(b, points, a.vertex_count);
    if (result.face_b.separation > margin) {
        return result;
    }
    // An edge that is not above both faces is never chosen.
    const f32 face = result.face_a.separation > result.face_b.separation ? result.face_a.separation
                                                                        : result.face_b.separation;
    result.edge = query_edges(a, b, rotation, position, all_edges ? no_separation : face);
    return result;
}

// A face axis is still the closest axis if the other body's deepest corner is above the face.
bool rests_on_face(const HullContact& contact) {
    for (u32 i = 0; i < contact.point_count; ++i) {
        if (contact.points[i].separation <= contact.separation + depth_tolerance) {
            return true;
        }
    }
    return false;
}

// An edge axis is valid if the two edges still face each other and their closest points have not reached the ends.
bool edges_still_meet(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position, const SatCache& cache,
                      f32& separation) {
    const Vec3 direction_a = get_lane(a.edge_directions, cache.a);
    const Vec3 direction_b = rotation * get_lane(b.edge_directions, cache.b);
    const Vec3 left_a = get_lane(a.edge_left, cache.a);
    const Vec3 right_a = get_lane(a.edge_right, cache.a);
    const Vec3 left_b = rotation * get_lane(b.edge_left, cache.b);
    const Vec3 right_b = rotation * get_lane(b.edge_right, cache.b);
    const f32 left_a_b = dot(left_a, direction_b);
    const f32 right_a_b = dot(right_a, direction_b);
    const f32 left_b_a = dot(left_b, direction_a);
    const f32 right_b_a = dot(right_b, direction_a);
    const Vec3 across = cross(direction_a, direction_b);
    const f32 square = dot(across, across);
    if (!(left_a_b * right_a_b < 0.0f && left_b_a * right_b_a < 0.0f && left_b_a * right_a_b < 0.0f &&
          square > min_edge_sine_squared)) {
        return false;
    }
    const Vec3 axis = edge_axis(a, cache.a, direction_b);
    if (dot(axis, left_a) > near_face_cosine || dot(axis, right_a) > near_face_cosine ||
        dot(axis, left_b) < -near_face_cosine || dot(axis, right_b) < -near_face_cosine) {
        return false;
    }
    const Vec3 between =
        rotation * get_lane(b.edge_points, cache.b) + position - get_lane(a.edge_points, cache.a);
    const f32 cosine = dot(direction_a, direction_b);
    const f32 along_b = dot(between, direction_b);
    const f32 t_a = (dot(between, direction_a) - cosine * along_b) / square;
    const f32 t_b = cosine * t_a - along_b;
    separation = dot(axis, between);
    return t_a >= 0.0f && t_a <= a.edge_lengths[cache.a] && t_b >= 0.0f && t_b <= b.edge_lengths[cache.b];
}

// If the touching axis of the last computation is still valid, builds the contact with it.
bool touch_again(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position, SatCache& cache, f32 reach,
                 HullContact& contact) {
    if (cache.axis == SatAxis::touching_edge) {
        f32 separation = 0.0f;
        if (!edges_still_meet(a, b, rotation, position, cache, separation) || separation < -max_cached_depth ||
            separation > contact_margin) {
            return false;
        }
        build_edge_contact(a, b, rotation, position, {separation, cache.a, cache.b}, contact);
        return true;
    }
    const bool on_b = cache.axis == SatAxis::touching_b;
    const SatCache face{on_b ? SatAxis::face_b : SatAxis::face_a, cache.a, cache.b};
    contact.separation = cached_separation(a, b, rotation, position, face);
    if (contact.separation > contact_margin) {
        cache = face;
        return true;
    }
    if (contact.separation < -max_cached_depth) {
        return false;
    }
    if (on_b) {
        const Mat3 inverse = transpose(rotation);
        build_face_contact(b, cache.b, a, inverse, -(inverse * position), true, false, reach, contact);
    } else {
        build_face_contact(a, cache.a, b, rotation, position, false, false, reach, contact);
    }
    return rests_on_face(contact);
}

} // namespace

HullSeparation find_separation(const Hull& a, const Hull& b, const Quat& rotation, const Vec3& position, f32 margin,
                               bool all_edges) {
    return find_separation_with(a, b, mat3_from_quat(rotation), position, margin, all_edges);
}

HullRange project_hull(const Hull& hull, const Vec3& axis) {
    return project(hull.vertices, hull.vertex_count, axis);
}

Vec3 separating_axis(const Hull& a, const Hull& b, const Quat& rotation, const SatCache& cache) {
    switch (cache.axis) {
    case SatAxis::face_a:
        return get_lane(a.normals, cache.a);
    case SatAxis::face_b:
        return -rotate(rotation, get_lane(b.normals, cache.b));
    case SatAxis::edge:
        return edge_axis(a, cache.a, rotate(rotation, get_lane(b.edge_directions, cache.b)));
    default:
        return {};
    }
}

HullContact collide_hulls(const Hull& a, const Hull& b, const Quat& rotation, const Vec3& position, SatCache& cache,
                          f32 reach) {
    HullContact contact{};
    const Mat3 turned = mat3_from_quat(rotation);
    if (cache.axis >= SatAxis::touching_a) {
        if (touch_again(a, b, turned, position, cache, reach, contact)) {
            return contact;
        }
        contact = {};
    } else if (cache.axis != SatAxis::none && cache.axis != SatAxis::reference_b) {
        contact.separation = cached_separation(a, b, turned, position, cache);
        if (contact.separation > contact_margin) {
            return contact;
        }
    }

    const HullSeparation found = find_separation_with(a, b, turned, position, contact_margin, false);
    if (found.face_a.separation > contact_margin) {
        cache = {SatAxis::face_a, static_cast<u8>(found.face_a.face), 0};
        contact.separation = found.face_a.separation;
        return contact;
    }
    if (found.face_b.separation > contact_margin) {
        cache = {SatAxis::face_b, 0, static_cast<u8>(found.face_b.face)};
        contact.separation = found.face_b.separation;
        return contact;
    }
    if (found.edge.separation > contact_margin) {
        cache = {SatAxis::edge, static_cast<u8>(found.edge.edge_a), static_cast<u8>(found.edge.edge_b)};
        contact.separation = found.edge.separation;
        return contact;
    }

    const bool was_on_b = cache.axis == SatAxis::reference_b || cache.axis == SatAxis::touching_b;
    const f32 bias = was_on_b ? -face_preference : face_preference;
    const bool keep_axis = a.edge_count * b.edge_count > cheap_edge_pairs;
    const SatCache edge_cache{SatAxis::touching_edge, static_cast<u8>(found.edge.edge_a),
                              static_cast<u8>(found.edge.edge_b)};
    const bool use_b = found.face_b.separation > found.face_a.separation + bias;
    const f32 face_separation = use_b ? found.face_b.separation : found.face_a.separation;
    cache = {};
    if (found.edge.separation > face_separation + edge_preference) {
        build_edge_contact(a, b, turned, position, found.edge, contact);
        if (keep_axis) {
            cache = edge_cache;
        }
        return contact;
    }

    if (keep_axis) {
        cache = use_b ? SatCache{SatAxis::touching_b, 0, static_cast<u8>(found.face_b.face)}
                      : SatCache{SatAxis::touching_a, static_cast<u8>(found.face_a.face), 0};
    } else if (use_b) {
        cache.axis = SatAxis::reference_b;
    }
    const auto build_on = [&](bool on_b, bool must_touch) {
        contact.separation = on_b ? found.face_b.separation : found.face_a.separation;
        if (on_b) {
            const Mat3 inverse = transpose(turned);
            build_face_contact(b, found.face_b.face, a, inverse, -(inverse * position), true, must_touch, reach,
                               contact);
        } else {
            build_face_contact(a, found.face_a.face, b, turned, position, false, must_touch, reach, contact);
        }
    };
    build_on(use_b, false);
    if (contact.point_count != 0) {
        return contact;
    }
    // Clipping comes back empty when the chosen face is not the best axis (the preference margin) or when the bodies
    // are apart. It is not replaced by a deeper axis: bodies that do not touch would count as centimeters deep in each
    // other. A separated pair may be left without points.
    const bool b_is_better = found.face_b.separation > found.face_a.separation;
    const f32 best_face = b_is_better ? found.face_b.separation : found.face_a.separation;
    if (found.edge.separation > best_face) {
        build_edge_contact(a, b, turned, position, found.edge, contact);
    } else if (b_is_better != use_b || best_face <= 0.0f) {
        build_on(b_is_better, best_face <= 0.0f);
    }
    return contact;
}

TriangleHullCollider::TriangleHullCollider(const Hull& hull, const Mat3& rotation, const Vec3& position)
    : hull_(hull), rotation_(rotation), position_(position), triangle_{} {
    const WideRotation wide_rotation = widen(rotation);
    const Wide3 wide_position = splat3(position);
    for (u32 i = 0; i < hull.vertex_count; i += 8) {
        store_lanes(points_, i, turn(wide_rotation, load_lanes(hull.vertices, i)) + wide_position);
    }
    triangle_.vertex_count = 3;
    triangle_.face_count = 1;
    triangle_.edge_count = 3;
    for (f32& offset : triangle_.offsets) {
        offset = unused_face_offset;
    }
    for (u32 k = 0; k < 3; ++k) {
        triangle_.half_edge_origin[2 * k] = static_cast<u8>(k);
        triangle_.half_edge_origin[2 * k + 1] = static_cast<u8>((k + 1) % 3);
        triangle_.half_edge_next[2 * k] = static_cast<u8>(2 * ((k + 1) % 3));
    }
}

NormalUse TriangleHullCollider::collide(const TriangleView& triangle, u32 number, HullContact& contact) {
    contact = {};
    const f32 offset = dot(triangle.normal, triangle.corners[0]);
    const FaceQuery face_a{project(points_, hull_.vertex_count, triangle.normal).lower - offset, 0};
    contact.separation = face_a.separation;
    if (face_a.separation > contact_margin) {
        return NormalUse::own;
    }

    const Mat3 inverse = transpose(rotation_);
    const Vec3 inverse_position = -(inverse * position_);
    FramePoints corners;
    for (u32 k = 0; k < 3; ++k) {
        set_lane(corners.at, k, inverse * triangle.corners[k] + inverse_position);
    }
    const FaceQuery face_b = query_faces(hull_, corners, 3);
    if (face_b.separation > contact_margin) {
        contact.separation = face_b.separation;
        return NormalUse::own;
    }

    const bool use_b = face_b.separation > face_a.separation + face_preference;
    const f32 face_separation = use_b ? face_b.separation : face_a.separation;

    triangle_.center = (triangle.corners[0] + triangle.corners[1] + triangle.corners[2]) * (1.0f / 3.0f);
    set_lane(triangle_.normals, 0, triangle.normal);
    triangle_.offsets[0] = offset;
    for (u32 k = 0; k < 8; ++k) {
        set_lane(triangle_.vertices, k, triangle.corners[k < 3 ? k : 0]);
    }
    for (u32 k = 0; k < 3; ++k) {
        const Vec3 along = triangle.corners[(k + 1) % 3] - triangle.corners[k];
        set_lane(triangle_.edge_points, k, triangle.corners[k]);
        set_lane(triangle_.edge_directions, k, normalize(along));
        set_lane(triangle_.edge_left, k, triangle.normal);
        set_lane(triangle_.edge_right, k, -triangle.normal);
        triangle_.edge_lengths[k] = length(along);
    }
    const EdgeQuery edge = query_edges(triangle_, hull_, rotation_, position_, face_separation);
    if (edge.separation > contact_margin) {
        contact.separation = edge.separation;
        return NormalUse::own;
    }

    bool use_edge = edge.separation > face_separation + edge_preference;
    const auto edge_normal = [&] {
        return edge_axis(triangle_, edge.edge_a, rotation_ * get_lane(hull_.edge_directions, edge.edge_b));
    };
    NormalUse use = NormalUse::own;
    if (use_edge) {
        use = check_normal(triangle, edge_normal());
    } else if (use_b) {
        use = check_normal(triangle, -(rotation_ * get_lane(hull_.normals, face_b.face)));
    }

    if (use == NormalUse::own) {
        build_face_contact(triangle_, 0, hull_, rotation_, position_, false, false, contact_margin, contact);
    } else {
        if (!use_edge) {
            contact.separation = face_separation;
            const bool edge_is_better = edge.separation > face_separation;
            build_face_contact(hull_, face_b.face, triangle_, inverse, inverse_position, true,
                               !edge_is_better && face_separation <= 0.0f, contact_margin, contact);
            if (contact.point_count == 0 && edge_is_better) {
                use = check_normal(triangle, edge_normal());
                use_edge = use != NormalUse::own;
            }
        }
        if (use_edge) {
            build_edge_contact(triangle_, hull_, rotation_, position_, edge, contact);
        }
    }
    // A body's own corner is the same point whichever triangle it touches, the others belong to the triangle.
    constexpr u32 own_labels = clip_label | (clip_label << label_bits) | id_flipped | id_edges;
    for (u32 i = 0; i < contact.point_count; ++i) {
        if ((contact.points[i].id & own_labels) != 0) {
            contact.points[i].id ^= (number + 1) * 0x9E3779B1u;
        }
    }
    return use;
}

} // namespace wimble::physics
