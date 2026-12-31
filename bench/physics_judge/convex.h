#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

// The judge's own collision math. It uses none of the engine's code and does not try to resemble it: it is not fast, it
// computes by brute force and in 64 bits. If an error of the engine were repeated here it would never show.
namespace physics_judge {

struct Point {
    double x;
    double y;
    double z;
};

inline Point operator+(const Point& a, const Point& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
inline Point operator-(const Point& a, const Point& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
inline Point operator*(const Point& a, double s) {
    return {a.x * s, a.y * s, a.z * s};
}
inline double dot(const Point& a, const Point& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Point cross(const Point& a, const Point& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(const Point& a) {
    return std::sqrt(dot(a, a));
}

struct Turn {
    double x;
    double y;
    double z;
    double w;
};
// Normalizes to unit length: the rotation in the record is 32 bit.
[[nodiscard]] Turn make_turn(const float (&q)[4]);
[[nodiscard]] Point rotate(const Turn& turn, const Point& v);

struct Plane {
    Point normal; // unit, outward
    double offset;
};

struct Edge {
    std::uint32_t a;
    std::uint32_t b;
};

// A body whose core is inflated by radius. A sphere is a single point, a capsule a single edge, a box and a rock a
// polyhedron with radius 0.
struct Solid {
    std::vector<Point> points;
    std::vector<Plane> planes; // empty for spheres and capsules
    std::vector<Edge> edges;
    std::vector<Point> directions; // unit directions of the edges, parallel ones once
    double radius = 0.0;
};

// The polyhedron around the points. Tries the plane of every triple.
[[nodiscard]] Solid make_polyhedron(std::vector<Point> points);
// A sphere if a and b are the same.
[[nodiscard]] Solid make_round(const Point& a, const Point& b, double radius);
[[nodiscard]] Solid transform(const Solid& solid, const Turn& turn, const Point& position);

// The shortest push that is enough to separate the two. Negative if they are apart: a lower bound of the distance
// between them.
[[nodiscard]] double overlap_depth(const Solid& a, const Solid& b);

} // namespace physics_judge
