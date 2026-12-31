#include "physics_judge/convex.h"

#include <algorithm>
#include <limits>
#include <utility>

namespace physics_judge {

namespace {

constexpr double infinity = std::numeric_limits<double>::infinity();

struct Range {
    double least;
    double most;
};
Range project(const Solid& solid, const Point& axis) {
    Range range{infinity, -infinity};
    for (const Point& point : solid.points) {
        const double value = dot(axis, point);
        range.least = value < range.least ? value : range.least;
        range.most = value > range.most ? value : range.most;
    }
    return range;
}

// The push along this axis that is enough to separate the cores, negative if they are apart. Every axis gives an upper
// bound of the true depth.
double overlap_on(const Point& axis, const Solid& a, const Solid& b) {
    const Range range_a = project(a, axis);
    const Range range_b = project(b, axis);
    return std::min(range_a.most - range_b.least, range_b.most - range_a.least);
}

// The axis on which the cores overlap least: all faces and all edge pairs.
double core_overlap(const Solid& a, const Solid& b) {
    double least = infinity;
    for (const Solid* const solid : {&a, &b}) {
        for (const Plane& plane : solid->planes) {
            least = std::min(least, overlap_on(plane.normal, a, b));
            if (least < 0.0) {
                return least;
            }
        }
    }
    for (const Point& edge_a : a.directions) {
        for (const Point& edge_b : b.directions) {
            const Point axis = cross(edge_a, edge_b);
            const double size = length(axis);
            if (size < 1e-9) {
                continue;
            }
            least = std::min(least, overlap_on(axis * (1.0 / size), a, b));
            if (least < 0.0) {
                return least;
            }
        }
    }
    return least;
}

double clamp_unit(double value) {
    return std::clamp(value, 0.0, 1.0);
}

double point_segment_distance(const Point& point, const Point& a, const Point& b) {
    const Point along = b - a;
    const double square = dot(along, along);
    const double t = square > 0.0 ? clamp_unit(dot(point - a, along) / square) : 0.0;
    return length(point - (a + along * t));
}

double segment_distance(const Point& a0, const Point& a1, const Point& b0, const Point& b1) {
    // If one of the closest points is an end it is one of these four, if both are inside it is the common
    // perpendicular.
    double least = std::min({point_segment_distance(a0, b0, b1), point_segment_distance(a1, b0, b1),
                             point_segment_distance(b0, a0, a1), point_segment_distance(b1, a0, a1)});
    const Point u = a1 - a0;
    const Point v = b1 - b0;
    const Point w = a0 - b0;
    const double uu = dot(u, u);
    const double uv = dot(u, v);
    const double vv = dot(v, v);
    const double determinant = uu * vv - uv * uv;
    if (determinant > 1e-12 * uu * vv) {
        const double s = (uv * dot(v, w) - vv * dot(u, w)) / determinant;
        const double t = (uu * dot(v, w) - uv * dot(u, w)) / determinant;
        if (s > 0.0 && s < 1.0 && t > 0.0 && t < 1.0) {
            least = std::min(least, length((a0 + u * s) - (b0 + v * t)));
        }
    }
    return least;
}

// Does any part of the segment lie inside the polyhedron.
bool enters(const Point& a, const Point& b, const Solid& solid) {
    double first = 0.0;
    double last = 1.0;
    for (const Plane& plane : solid.planes) {
        const double at_a = dot(plane.normal, a) - plane.offset;
        const double at_b = dot(plane.normal, b) - plane.offset;
        if (at_a > 0.0 && at_b > 0.0) {
            return false;
        }
        if (at_a > 0.0) {
            first = std::max(first, at_a / (at_a - at_b));
        } else if (at_b > 0.0) {
            last = std::min(last, at_a / (at_a - at_b));
        }
    }
    return first <= last;
}

// Distance from a segment outside the polyhedron to it.
double distance_outside(const Point& a, const Point& b, const Solid& solid) {
    double least = infinity;
    for (const Edge& edge : solid.edges) {
        least = std::min(least, segment_distance(a, b, solid.points[edge.a], solid.points[edge.b]));
    }
    for (const Point& end : {a, b}) {
        for (const Plane& plane : solid.planes) {
            const double height = dot(plane.normal, end) - plane.offset;
            if (height <= 0.0 || height >= least) {
                continue;
            }
            const Point foot = end - plane.normal * height;
            bool inside = true;
            for (const Plane& other : solid.planes) {
                inside = inside && dot(other.normal, foot) <= other.offset + 1e-9;
            }
            if (inside) {
                least = height;
            }
        }
    }
    return least;
}

void add_direction(Solid& solid, const Point& along) {
    const double size = length(along);
    if (size < 1e-12) {
        return;
    }
    const Point direction = along * (1.0 / size);
    for (const Point& known : solid.directions) {
        if (length(cross(known, direction)) < 1e-9) {
            return;
        }
    }
    solid.directions.push_back(direction);
}

} // namespace

Turn make_turn(const float (&q)[4]) {
    const Turn turn{static_cast<double>(q[0]), static_cast<double>(q[1]), static_cast<double>(q[2]),
                    static_cast<double>(q[3])};
    const double size = std::sqrt(turn.x * turn.x + turn.y * turn.y + turn.z * turn.z + turn.w * turn.w);
    return {turn.x / size, turn.y / size, turn.z / size, turn.w / size};
}

Point rotate(const Turn& turn, const Point& v) {
    const Point axis{turn.x, turn.y, turn.z};
    const Point twice = cross(axis, v) * 2.0;
    return v + twice * turn.w + cross(axis, twice);
}

Solid make_polyhedron(std::vector<Point> points) {
    constexpr double flat = 1e-6; // m, a point that deviates this much from the face's plane is on the face
    Solid solid;
    solid.points = std::move(points);
    const std::uint32_t count = static_cast<std::uint32_t>(solid.points.size());
    std::vector<std::vector<bool>> on_plane;
    std::vector<bool> on(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        for (std::uint32_t j = i + 1; j < count; ++j) {
            for (std::uint32_t k = j + 1; k < count; ++k) {
                Point normal = cross(solid.points[j] - solid.points[i], solid.points[k] - solid.points[i]);
                const double size = length(normal);
                if (size < 1e-10) {
                    continue; // all three on one line
                }
                normal = normal * (1.0 / size);
                double offset = dot(normal, solid.points[i]);
                double highest = -infinity;
                double lowest = infinity;
                for (const Point& point : solid.points) {
                    const double height = dot(normal, point) - offset;
                    highest = std::max(highest, height);
                    lowest = std::min(lowest, height);
                }
                if (highest > flat && lowest < -flat) {
                    continue; // there are points on both sides
                }
                if (highest > flat) {
                    normal = normal * -1.0;
                    offset = -offset;
                }
                for (std::uint32_t p = 0; p < count; ++p) {
                    on[p] = std::abs(dot(normal, solid.points[p]) - offset) <= flat;
                }
                if (std::find(on_plane.begin(), on_plane.end(), on) == on_plane.end()) {
                    on_plane.push_back(on);
                    solid.planes.push_back({normal, offset});
                }
            }
        }
    }
    // A pair of points shared by two faces is an edge.
    for (std::uint32_t a = 0; a < count; ++a) {
        for (std::uint32_t b = a + 1; b < count; ++b) {
            std::uint32_t shared = 0;
            for (const std::vector<bool>& plane : on_plane) {
                shared += plane[a] && plane[b] ? 1u : 0u;
            }
            if (shared >= 2) {
                solid.edges.push_back({a, b});
                add_direction(solid, solid.points[b] - solid.points[a]);
            }
        }
    }
    return solid;
}

Solid make_round(const Point& a, const Point& b, double radius) {
    Solid solid;
    solid.points = {a, b};
    solid.edges = {{0, 1}};
    solid.radius = radius;
    add_direction(solid, b - a);
    return solid;
}

Solid transform(const Solid& solid, const Turn& turn, const Point& position) {
    Solid result;
    result.radius = solid.radius;
    result.edges = solid.edges;
    result.points.reserve(solid.points.size());
    result.planes.reserve(solid.planes.size());
    result.directions.reserve(solid.directions.size());
    for (const Point& point : solid.points) {
        result.points.push_back(position + rotate(turn, point));
    }
    for (const Plane& plane : solid.planes) {
        const Point normal = rotate(turn, plane.normal);
        result.planes.push_back({normal, plane.offset + dot(normal, position)});
    }
    for (const Point& direction : solid.directions) {
        result.directions.push_back(rotate(turn, direction));
    }
    return result;
}

double overlap_depth(const Solid& a, const Solid& b) {
    const double radii = a.radius + b.radius;
    if (!a.planes.empty() && !b.planes.empty()) {
        return radii + core_overlap(a, b);
    }
    if (a.planes.empty() && b.planes.empty()) {
        return radii - segment_distance(a.points[0], a.points[1], b.points[0], b.points[1]);
    }
    const Solid& rounded = a.planes.empty() ? a : b;
    const Solid& solid = a.planes.empty() ? b : a;
    if (enters(rounded.points[0], rounded.points[1], solid)) {
        return radii + std::max(0.0, core_overlap(rounded, solid));
    }
    return radii - distance_outside(rounded.points[0], rounded.points[1], solid);
}

} // namespace physics_judge
