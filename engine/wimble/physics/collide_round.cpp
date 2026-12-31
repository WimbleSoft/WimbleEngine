#include "wimble/physics/collide_round.h"

#include "wimble/core/simd.h"

#include <cmath>
#include <utility>

namespace wimble::physics {

namespace {

using Wide3 = Vec3W<f32x8>;

// If the axes are closer than this, the direction between them is nothing but rounding error.
constexpr f32 min_core_distance = 1e-4f;
// A face can give two points, an edge one: if the difference between them is smaller than this the face is chosen.
constexpr f32 face_preference = 0.0005f;
// A capsule closer to parallel than this (sine) to a face or to the other capsule counts as lying on it.
constexpr f32 parallel_sine = 0.1f;
// At a point of a lying capsule the axes slip sideways by at most this much, a multiple of the radius. The true gap not
// seen there is 3% of the radius.
constexpr f32 max_sideways = 0.25f;
constexpr f32 over_face_slop = 1e-4f;
constexpr f32 clip_slop = 0.0005f;
constexpr f32 min_point_spacing = 0.2f; // a multiple of the radius
constexpr f32 min_sine_square = 1e-8f;

constexpr Vec3 core_axis{0.0f, 1.0f, 0.0f};

struct Core {
    Vec3 center;
    Vec3 axis; // unit
    f32 half;

    [[nodiscard]] Vec3 at(f32 t) const { return center + axis * t; }
};

f32 clamp(f32 value, f32 lower, f32 upper) {
    return value < lower ? lower : (value > upper ? upper : value);
}

Wide3 splat3(const Vec3& v) {
    return {splat<f32x8>(v.x), splat<f32x8>(v.y), splat<f32x8>(v.z)};
}

// The side by side part of two nearly parallel segments, along the first one starting from the closest points.
struct Overlap {
    f32 lower; // 0 or negative
    f32 upper;
};

// The first segment extends from lower to upper from its closest point. The closest point of the second is t away from
// its own middle. The distance is measured only along the normal, so it is cut where the axes slip sideways from each
// other.
Overlap find_overlap(const Vec3& axis, f32 lower, f32 upper, const Vec3& other_axis, f32 t, f32 other_half,
                     const Vec3& normal, f32 radius) {
    const f32 cosine = dot(axis, other_axis);
    const f32 to_start = (-other_half - t) / cosine;
    const f32 to_end = (other_half - t) / cosine;
    const f32 nearer = to_start < to_end ? to_start : to_end;
    const f32 farther = to_start < to_end ? to_end : to_start;
    lower = nearer > lower ? nearer : lower;
    upper = farther < upper ? farther : upper;

    const Vec3 drift = other_axis * cosine - axis;
    const f32 sideways = length(drift - normal * dot(normal, drift));
    const f32 reach = max_sideways * radius / (sideways > 1e-6f ? sideways : 1e-6f);
    return {lower > -reach ? lower : -reach, upper < reach ? upper : reach};
}

// --- Sphere and capsule, with each other ---

HullContact collide_capsules(const RoundShape& a, const RoundShape& b, const Quat& rotation, const Vec3& position) {
    // A's axis is Y: s is along A's axis, t along B's.
    const Vec3 axis = rotate(rotation, core_axis);
    const f32 cosine = axis.y;
    const f32 sine_square = axis.x * axis.x + axis.z * axis.z;
    const f32 along = dot(axis, position);
    f32 s = sine_square > min_sine_square
                ? clamp((position.y - cosine * along) / sine_square, -a.half_height, a.half_height)
                : 0.0f;
    const f32 t = clamp(cosine * s - along, -b.half_height, b.half_height);
    s = clamp(cosine * t + position.y, -a.half_height, a.half_height);

    const Vec3 between = position + axis * t - core_axis * s;
    const f32 distance = length(between);
    const f32 radii = a.radius + b.radius;
    HullContact contact{};
    contact.separation = distance - radii;
    if (contact.separation > contact_margin) {
        return contact;
    }
    if (distance > min_core_distance) {
        contact.normal = between * (1.0f / distance);
    } else if (sine_square > min_sine_square) {
        // The axes intersect: the shortest way out is perpendicular to both.
        contact.normal = normalize(cross(core_axis, axis));
    } else {
        contact.normal = {1.0f, 0.0f, 0.0f};
    }

    const Vec3 normal_in_b = rotate(conjugate(rotation), contact.normal);
    const auto add_point = [&](f32 on_a, f32 on_b, u32 id) {
        const Vec3 point_a = core_axis * on_a;
        const f32 separation = dot(contact.normal, position + axis * on_b - point_a) - radii;
        if (separation <= contact_margin) {
            contact.points[contact.point_count++] = {point_a + contact.normal * a.radius,
                                                     core_axis * on_b - normal_in_b * b.radius, separation, id};
        }
    };
    if (sine_square < parallel_sine * parallel_sine) {
        // Two capsules lying side by side: the two ends of the shared length.
        const f32 smaller = a.radius < b.radius ? a.radius : b.radius;
        const Overlap overlap = find_overlap(core_axis, -a.half_height - s, a.half_height - s, axis, t, b.half_height,
                                             contact.normal, smaller);
        if (overlap.upper - overlap.lower > min_point_spacing * smaller) {
            add_point(s + overlap.lower, t + cosine * overlap.lower, 0);
            add_point(s + overlap.upper, t + cosine * overlap.upper, 1);
        }
    }
    if (contact.point_count == 0) {
        add_point(s, t, s < 0.0f ? 0u : 1u);
    }
    return contact;
}

// --- Hull and capsule, in the hull's axes ---

// The face from which the near end of the axis is farthest.
FaceQuery query_faces(const Hull& hull, const Vec3& low, const Vec3& high) {
    FaceQuery best{no_separation, 0};
    const Wide3 wide_low = splat3(low);
    const Wide3 wide_high = splat3(high);
    for (u32 first = 0; first < hull.face_count; first += 8) {
        const Wide3 normal = load_lanes(hull.normals, first);
        alignas(simd_alignment) f32 separations[8];
        store(separations, min(dot(normal, wide_low), dot(normal, wide_high)) - load_aligned<f32x8>(hull.offsets + first));
        for (u32 lane = 0; lane < 8 && first + lane < hull.face_count; ++lane) {
            if (separations[lane] > best.separation) {
                best = {separations[lane], first + lane};
            }
        }
    }
    return best;
}

bool is_in_hull(const Hull& hull, const Vec3& point) {
    const Wide3 wide_point = splat3(point);
    const f32x8 slop = splat<f32x8>(over_face_slop);
    for (u32 first = 0; first < hull.face_count; first += 8) {
        const f32x8 outside = dot(load_lanes(hull.normals, first), wide_point) - load_aligned<f32x8>(hull.offsets + first);
        if (any(less(slop, outside))) {
            return false;
        }
    }
    return true;
}

// The closest edge, and the one of the directions perpendicular to an edge and the axis that separates most.
struct EdgeSearch {
    f32 distance_square;
    u32 nearest;
    f32 separation;
    u32 separating;
};

EdgeSearch query_edges(const Hull& hull, const Core& core) {
    const f32x8 zero = splat<f32x8>(0.0f);
    const f32x8 min_square = splat<f32x8>(min_sine_square);
    const Wide3 center = splat3(core.center);
    const Wide3 axis = splat3(core.axis);
    const f32x8 half = splat<f32x8>(core.half);
    EdgeSearch best{-no_separation, 0, no_separation, 0};
    for (u32 first = 0; first < hull.edge_count; first += 8) {
        const Wide3 direction = load_lanes(hull.edge_directions, first);
        const Wide3 from = center - load_lanes(hull.edge_points, first);
        const f32x8 edge_length = load_aligned<f32x8>(hull.edge_lengths + first);
        const f32x8 cosine = dot(direction, axis);
        const f32x8 along_edge = dot(from, direction);
        const f32x8 along_core = dot(from, axis);
        const Wide3 normal = cross(direction, axis);
        const f32x8 sine_square = dot(normal, normal);

        // s is along the edge, t along the axis.
        const f32x8 guess = fnma(cosine, along_core, along_edge) / max(sine_square, min_square);
        const f32x8 start = max(min(guess, edge_length), zero);
        const f32x8 t = max(min(cosine * start - along_core, half), neg(half));
        const f32x8 s = max(min(fma(cosine, t, along_edge), edge_length), zero);
        const Wide3 gap = from + axis * t - direction * s;

        // Gauss map: if the great circle perpendicular to the axis passes between the two faces of the edge, this
        // direction is a face of the Minkowski difference.
        const Wide3 left = load_lanes(hull.edge_left, first);
        const Wide3 right = load_lanes(hull.edge_right, first);
        const auto crossing = mask_and(less(dot(left, axis) * dot(right, axis), zero), less(min_square, sine_square));
        const f32x8 along = dot(normal, from) / sqrt(max(sine_square, min_square));
        const f32x8 outward = select(less(dot(normal, left + right), zero), neg(along), along);

        alignas(simd_alignment) f32 squares[8];
        alignas(simd_alignment) f32 separations[8];
        // For a capsule that sticks out past the edge, the other edges at the corner are at the same distance too. The
        // parallel edge, which can give two points, is chosen.
        const auto parallel = less(sine_square, splat<f32x8>(parallel_sine * parallel_sine));
        store(squares, dot(gap, gap) * select(parallel, splat<f32x8>(0.999f), splat<f32x8>(1.0f)));
        store(separations, select(crossing, outward, splat<f32x8>(no_separation)));
        for (u32 lane = 0; lane < 8 && first + lane < hull.edge_count; ++lane) {
            if (squares[lane] < best.distance_square) {
                best.distance_square = squares[lane];
                best.nearest = first + lane;
            }
            if (separations[lane] > best.separation) {
                best.separation = separations[lane];
                best.separating = first + lane;
            }
        }
    }
    return best;
}

struct NearestPoints {
    f32 along_edge; // from the start of the edge
    Vec3 on_edge;
    f32 on_core; // along the axis
};

// The computation in query_edges for a single edge.
NearestPoints nearest_points(const Hull& hull, u32 edge, const Core& core) {
    const Vec3 direction = get_lane(hull.edge_directions, edge);
    const Vec3 start = get_lane(hull.edge_points, edge);
    const Vec3 from = core.center - start;
    const Vec3 normal = cross(direction, core.axis);
    const f32 sine_square = dot(normal, normal);
    const f32 cosine = dot(direction, core.axis);
    const f32 along_edge = dot(from, direction);
    const f32 along_core = dot(from, core.axis);
    const f32 divisor = sine_square > min_sine_square ? sine_square : min_sine_square;
    const f32 guess = clamp((along_edge - cosine * along_core) / divisor, 0.0f, hull.edge_lengths[edge]);
    const f32 t = clamp(cosine * guess - along_core, -core.half, core.half);
    const f32 s = clamp(cosine * t + along_edge, 0.0f, hull.edge_lengths[edge]);
    return {s, start + direction * s, t};
}

// The closest point, or the two ends of the shared length if the capsule lies along the edge. contact.normal must be
// ready.
void add_edge_points(const Hull& hull, u32 edge, const NearestPoints& nearest, const Core& core, f32 radius,
                     const Vec3& normal_in_core, HullContact& contact) {
    const Vec3 direction = get_lane(hull.edge_directions, edge);
    const f32 cosine = dot(direction, core.axis);
    const auto point_at = [&](f32 along, u32 id) -> HullContactPoint {
        const Vec3 on_edge = nearest.on_edge + direction * along;
        const f32 on_core = nearest.on_core + cosine * along;
        return {on_edge, core_axis * on_core - normal_in_core * radius,
                dot(contact.normal, core.at(on_core) - on_edge) - radius, id};
    };
    const Vec3 across = cross(direction, core.axis);
    if (dot(across, across) < parallel_sine * parallel_sine) {
        const Overlap overlap = find_overlap(direction, -nearest.along_edge, hull.edge_lengths[edge] - nearest.along_edge,
                                             core.axis, nearest.on_core, core.half, contact.normal, radius);
        if (overlap.upper - overlap.lower > min_point_spacing * radius) {
            // The id is the end of the axis, the same as for points on a face.
            const u32 lower_id = cosine > 0.0f ? 0u : 1u;
            const HullContactPoint ends[2] = {point_at(overlap.lower, lower_id), point_at(overlap.upper, 1u - lower_id)};
            for (const HullContactPoint& end : ends) {
                if (end.separation <= contact_margin) {
                    contact.points[contact.point_count++] = end;
                }
            }
        }
    }
    if (contact.point_count == 0) {
        contact.points[contact.point_count++] = point_at(0.0f, nearest.on_core < 0.0f ? 0u : 1u);
    }
}

// The two ends of the part of the axis that lies above the face.
void add_face_points(const Hull& hull, u32 face, const Core& core, f32 radius, const Vec3& normal_in_core,
                     HullContact& contact) {
    const Vec3 normal = get_lane(hull.normals, face);
    f32 lower = -core.half;
    f32 upper = core.half;
    const u32 start = hull.face_edge[face];
    u32 half_edge = start;
    do {
        const Vec3 stored = get_lane(hull.edge_directions, half_edge / 2);
        const Vec3 side = cross((half_edge & 1) != 0 ? -stored : stored, normal);
        const f32 offset = dot(side, get_lane(hull.vertices, hull.half_edge_origin[half_edge])) + clip_slop;
        const f32 outside = dot(side, core.center) - offset;
        const f32 rate = dot(side, core.axis);
        if (rate > 1e-6f) {
            const f32 limit = -outside / rate;
            upper = limit < upper ? limit : upper;
        } else if (rate < -1e-6f) {
            const f32 limit = -outside / rate;
            lower = limit > lower ? limit : lower;
        } else if (outside > 0.0f) {
            upper = lower - 1.0f; // the whole axis is outside
        }
        half_edge = hull.half_edge_next[half_edge];
    } while (half_edge != start);

    const auto add_point = [&](f32 t, u32 id) {
        const Vec3 point = core.at(t);
        const f32 height = dot(normal, point) - hull.offsets[face];
        if (height - radius <= contact_margin) {
            contact.points[contact.point_count++] = {point - normal * height, core_axis * t - normal_in_core * radius,
                                                     height - radius, id};
        }
    };
    const bool low_is_deeper = dot(normal, core.axis) > 0.0f;
    if (upper - lower > min_point_spacing * radius) {
        add_point(lower, 0);
        add_point(upper, 1);
    } else if (upper >= lower) {
        const f32 t = low_is_deeper ? lower : upper;
        add_point(t, t < 0.0f ? 0u : 1u);
    }
    if (contact.point_count == 0) {
        add_point(low_is_deeper ? -core.half : core.half, low_is_deeper ? 0u : 1u);
    }
}

// Looks at all faces and edges: GJK's iteration would lose millimeters in 32 bits between a 200 m floor and a 5 cm arm.
// On a box it takes one and two 8-wide registers.
HullContact collide_hull_capsule(const Hull& hull, const RoundShape& round, const Quat& rotation,
                                 const Vec3& position) {
    const Core core{position, rotate(rotation, core_axis), round.half_height};
    const Vec3 low = core.at(-core.half);
    const Vec3 high = core.at(core.half);
    const Quat to_core = conjugate(rotation);
    HullContact contact{};

    const FaceQuery face = query_faces(hull, low, high);
    contact.separation = face.separation - round.radius;
    if (contact.separation > contact_margin) {
        return contact;
    }
    const Vec3 face_normal = get_lane(hull.normals, face.face);
    const f32 slope = dot(face_normal, core.axis);
    const Vec3& deepest = slope > 0.0f ? low : high;
    // If the near end is above the face, the face's distance is the true distance and the edges need not be checked.
    bool use_face = face.separation > 0.0f && is_in_hull(hull, deepest - face_normal * face.separation);
    if (!use_face) {
        const EdgeSearch edge = query_edges(hull, core);
        const f32 distance = std::sqrt(edge.distance_square);
        const bool is_outside = face.separation > 0.0f || edge.separation > 0.0f;
        if (is_outside && distance > min_core_distance) {
            contact.separation = distance - round.radius;
            if (contact.separation > contact_margin) {
                return contact;
            }
            use_face = std::abs(slope) < parallel_sine && face.separation > distance - face_preference;
            if (!use_face) {
                const NearestPoints points = nearest_points(hull, edge.nearest, core);
                contact.normal = normalize(core.at(points.on_core) - points.on_edge);
                add_edge_points(hull, edge.nearest, points, core, round.radius, rotate(to_core, contact.normal), contact);
                return contact;
            }
        } else if (edge.separation > face.separation + face_preference) {
            // The axis is inside the hull, the shortest way out is over an edge.
            const Vec3 normal = normalize(cross(get_lane(hull.edge_directions, edge.separating), core.axis));
            const Vec3 outward = get_lane(hull.edge_left, edge.separating) + get_lane(hull.edge_right, edge.separating);
            contact.normal = dot(normal, outward) < 0.0f ? -normal : normal;
            contact.separation = edge.separation - round.radius;
            add_edge_points(hull, edge.separating, nearest_points(hull, edge.separating, core), core, round.radius,
                            rotate(to_core, contact.normal), contact);
            return contact;
        }
    }
    contact.normal = face_normal;
    contact.separation = face.separation - round.radius;
    add_face_points(hull, face.face, core, round.radius, rotate(to_core, face_normal), contact);
    return contact;
}

} // namespace

HullContact collide_round_shapes(const Shape& a, const Shape& b, const Quat& rotation, const Vec3& position) {
    WIMBLE_ASSERT(a.type != ShapeType::hull || b.type != ShapeType::hull);
    if (a.type == ShapeType::hull) {
        return collide_hull_capsule(*a.hull, b.round, rotation, position);
    }
    if (b.type != ShapeType::hull) {
        return collide_capsules(a.round, b.round, rotation, position);
    }
    const Quat to_b = conjugate(rotation);
    HullContact contact = collide_hull_capsule(*b.hull, a.round, to_b, -rotate(to_b, position));
    contact.normal = -rotate(rotation, contact.normal);
    for (u32 i = 0; i < contact.point_count; ++i) {
        std::swap(contact.points[i].on_a, contact.points[i].on_b);
    }
    return contact;
}

} // namespace wimble::physics
