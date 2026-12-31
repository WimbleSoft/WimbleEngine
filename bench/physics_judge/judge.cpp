#include "physics_judge/judge.h"

#include "physics_judge/convex.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <set>
#include <utility>
#include <vector>

namespace physics_judge {

using samples::physics::RecordData;
using samples::physics::SceneData;
using std::int64_t;
using std::size_t;
using std::uint32_t;
using std::uint64_t;
namespace format = physics_scene;

namespace {

constexpr double infinity = std::numeric_limits<double>::infinity();
// A body whose velocity changes by more than this in one step, gravity aside, had an impact in that step (the threshold
// of the engine's collision event).
constexpr double impact_speed = 0.5; // m/s
constexpr uint32_t steps_after_impact = 2;
constexpr double fall_limit = 5.0; // m
// The height field is solid below. A falling body counts as sunk down to this depth, and as fallen below it.
constexpr double terrain_depth = 20.0; // m

struct Box {
    Point lower{infinity, infinity, infinity};
    Point upper{-infinity, -infinity, -infinity};

    void include(const Point& point, double radius) {
        lower = {std::min(lower.x, point.x - radius), std::min(lower.y, point.y - radius),
                 std::min(lower.z, point.z - radius)};
        upper = {std::max(upper.x, point.x + radius), std::max(upper.y, point.y + radius),
                 std::max(upper.z, point.z + radius)};
    }
};

Box box_of(const Solid& solid) {
    Box box;
    for (const Point& point : solid.points) {
        box.include(point, solid.radius);
    }
    return box;
}

bool are_near(const Box& a, const Box& b) {
    return a.lower.x <= b.upper.x + touching && b.lower.x <= a.upper.x + touching &&
           a.lower.y <= b.upper.y + touching && b.lower.y <= a.upper.y + touching &&
           a.lower.z <= b.upper.z + touching && b.lower.z <= a.upper.z + touching;
}

Point to_point(const double (&v)[3]) {
    return {v[0], v[1], v[2]};
}
Point to_point(const float (&v)[3]) {
    return {static_cast<double>(v[0]), static_cast<double>(v[1]), static_cast<double>(v[2])};
}

// Reorders the values. values must not be empty.
double quantile(std::vector<double>& values, double part) {
    const double place = std::ceil(part * static_cast<double>(values.size())) - 1.0;
    const auto at = values.begin() + static_cast<std::ptrdiff_t>(std::max(0.0, place));
    std::nth_element(values.begin(), at, values.end());
    return *at;
}

Quantiles quantiles(std::vector<double>& values) {
    return {quantile(values, 0.99), *std::max_element(values.begin(), values.end())};
}

struct HeightField {
    Point corner;
    double cell;
    int64_t cells_x;
    int64_t cells_z;
    const float* heights;
    uint32_t body;

    [[nodiscard]] Point sample(int64_t x, int64_t z) const {
        return {corner.x + static_cast<double>(x) * cell,
                corner.y + static_cast<double>(heights[z * (cells_x + 1) + x]),
                corner.z + static_cast<double>(z) * cell};
    }
};

class Judge {
public:
    Judge(const SceneData& scene, const RecordData& record, uint32_t pair_count)
        : scene_(scene), record_(record), pair_count_(pair_count) {}

    [[nodiscard]] bool prepare(std::string& error);
    void measure(Judgement& result);

private:
    struct BodyShape {
        uint32_t body;
        uint32_t geometry;
        Solid solid; // at the body's origin
    };

    [[nodiscard]] bool add_shape(uint32_t body, const format::Shape& shape, std::string& error);
    [[nodiscard]] bool is_dynamic(size_t body) const { return scene_.bodies[body].type == format::body_dynamic; }
    [[nodiscard]] const format::Pose& pose(size_t frame, size_t body) const {
        return record_.poses[frame * scene_.bodies.size() + body];
    }
    [[nodiscard]] Point center(size_t frame, size_t body) const {
        const format::Pose& at = pose(frame, body);
        return to_point(at.position) + rotate(make_turn(at.rotation), to_point(scene_.bodies[body].center));
    }
    [[nodiscard]] uint32_t step_count() const { return static_cast<uint32_t>(record_.step_ns.size()); }
    [[nodiscard]] uint32_t settled_steps() const {
        return static_cast<uint32_t>(std::lround(settled_seconds / scene_.header.step_seconds));
    }
    // The first of the last settled_steps() frames. prepare checks that the frame before it exists too and that all are
    // consecutive.
    [[nodiscard]] size_t first_settled_frame() const { return record_.frame_steps.size() - settled_steps(); }
    [[nodiscard]] bool may_touch(uint32_t a, uint32_t b) const {
        return a != b && (is_dynamic(a) || is_dynamic(b)) && !jointed_.contains(std::minmax(a, b));
    }

    [[nodiscard]] bool is_finite() const;
    void measure_times(Judgement& result) const;
    [[nodiscard]] uint32_t count_fallen() const;
    void add_depths(size_t frame, std::vector<double>& depths, std::vector<DeepPair>& pairs) const;
    [[nodiscard]] double terrain_overlap(const HeightField& field, const Solid& solid, const Box& box) const;
    void measure_drift(Judgement& result) const;
    void measure_joints(Judgement& result) const;
    void measure_speed(Judgement& result) const;

    const SceneData& scene_;
    const RecordData& record_;
    uint32_t pair_count_;
    std::vector<BodyShape> shapes_;
    std::vector<HeightField> fields_;
    std::set<std::pair<uint32_t, uint32_t>> jointed_;
    double lowest_ = infinity; // the lowest place at the start of the scene
};

bool Judge::prepare(std::string& error) {
    if (record_.header.content_id != scene_.header.content_id) {
        error = "record belongs to another scene file";
        return false;
    }
    if (record_.header.body_count != scene_.bodies.size() ||
        record_.poses.size() != record_.frame_steps.size() * scene_.bodies.size()) {
        error = "record and scene have different bodies";
        return false;
    }
    if (step_count() != scene_.header.step_count) {
        error = "record has " + std::to_string(step_count()) + " steps, the scene " +
                std::to_string(scene_.header.step_count);
        return false;
    }
    if (!(scene_.header.step_seconds > 0.0) || step_count() < 2 || step_count() <= settled_steps()) {
        error = "scene is too short to settle";
        return false;
    }
    // settled + 1 consecutive frames, the last being the last step.
    const size_t frames = record_.frame_steps.size();
    const uint32_t needed = settled_steps() + 1;
    bool complete = frames >= needed;
    for (uint32_t i = 0; complete && i < needed; ++i) {
        complete = record_.frame_steps[frames - 1 - i] == step_count() - i;
    }
    if (!complete) {
        error = "the last " + std::to_string(needed) + " steps are not all recorded";
        return false;
    }

    for (const format::Joint& joint : scene_.joints) {
        jointed_.insert(std::minmax(joint.body_a, joint.body_b));
    }
    for (size_t i = 0; i < scene_.bodies.size(); ++i) {
        const format::Body& body = scene_.bodies[i];
        for (uint32_t k = 0; k < body.shape_count; ++k) {
            if (!add_shape(static_cast<uint32_t>(i), scene_.shapes[body.first_shape + k], error)) {
                return false;
            }
        }
    }
    return true;
}

bool Judge::add_shape(uint32_t body, const format::Shape& shape, std::string& error) {
    const format::Geometry& geometry = scene_.geometries[shape.geometry];
    const format::Body& owner = scene_.bodies[body];
    Solid solid;
    switch (geometry.kind) {
    case format::geometry_sphere:
        solid = make_round({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, static_cast<double>(geometry.radius));
        break;
    case format::geometry_capsule: {
        const double half = static_cast<double>(geometry.half_height);
        solid = make_round({0.0, -half, 0.0}, {0.0, half, 0.0}, static_cast<double>(geometry.radius));
        break;
    }
    case format::geometry_box: {
        const Point half = to_point(geometry.half_extents);
        std::vector<Point> corners;
        for (uint32_t i = 0; i < 8; ++i) {
            corners.push_back({(i & 1) != 0 ? half.x : -half.x, (i & 2) != 0 ? half.y : -half.y,
                               (i & 4) != 0 ? half.z : -half.z});
        }
        solid = make_polyhedron(std::move(corners));
        break;
    }
    case format::geometry_hull: {
        std::vector<Point> points;
        for (uint32_t i = 0; i < geometry.vertex_count; ++i) {
            const float* const v = scene_.vertices.data() + static_cast<size_t>(geometry.first_vertex + i) * 3;
            points.push_back({static_cast<double>(v[0]), static_cast<double>(v[1]), static_cast<double>(v[2])});
        }
        solid = make_polyhedron(std::move(points));
        break;
    }
    case format::geometry_height_field: {
        const auto is_turned = [](const float (&q)[4]) { return q[0] != 0.0f || q[1] != 0.0f || q[2] != 0.0f; };
        if (owner.type != format::body_fixed || is_turned(owner.rotation) || is_turned(shape.rotation)) {
            error = "the judge needs height fields to be fixed and level";
            return false;
        }
        const HeightField field{to_point(owner.position) + to_point(shape.offset),
                                static_cast<double>(geometry.cell_size),
                                static_cast<int64_t>(geometry.samples_x) - 1,
                                static_cast<int64_t>(geometry.samples_z) - 1,
                                scene_.heights.data() + geometry.first_height,
                                body};
        const float* const end = field.heights + static_cast<size_t>(geometry.samples_x) * geometry.samples_z;
        lowest_ = std::min(lowest_, field.corner.y + static_cast<double>(*std::min_element(field.heights, end)));
        fields_.push_back(field);
        return true;
    }
    default:
        // Two engines have no common definition of sinking into a one-sided shell, and S1-S4 have no triangle mesh.
        error = "the judge cannot measure triangle meshes";
        return false;
    }
    solid = transform(solid, make_turn(shape.rotation), to_point(shape.offset));
    const Solid placed = transform(solid, make_turn(owner.rotation), to_point(owner.position));
    lowest_ = std::min(lowest_, box_of(placed).lower.y);
    shapes_.push_back({body, geometry.kind, std::move(solid)});
    return true;
}

void Judge::measure(Judgement& result) {
    measure_times(result);
    result.finite = is_finite();
    if (!result.finite) {
        return;
    }
    result.fallen_bodies = count_fallen();

    std::vector<double> depths;
    const size_t last = record_.frame_steps.size() - 1;
    for (uint32_t back = 0; back < settled_steps(); back += penetration_stride) {
        add_depths(last - back, depths, result.deepest);
    }
    const size_t kept = std::min<size_t>(pair_count_, result.deepest.size());
    std::partial_sort(result.deepest.begin(), result.deepest.begin() + static_cast<std::ptrdiff_t>(kept),
                      result.deepest.end(), [](const DeepPair& a, const DeepPair& b) { return a.depth > b.depth; });
    result.deepest.erase(result.deepest.begin() + static_cast<std::ptrdiff_t>(kept), result.deepest.end());
    result.contacts = depths.size();
    if (!depths.empty()) {
        result.penetration = quantiles(depths);
    }
    measure_drift(result);
    measure_joints(result);
    measure_speed(result);

    result.passed = result.fallen_bodies == 0 && result.contacts != 0 &&
                    result.penetration.p99 <= max_penetration_p99 && result.penetration.most <= max_penetration &&
                    (!result.drift || *result.drift <= max_drift) &&
                    (!result.joint_gap ||
                     (result.joint_gap->p99 <= max_joint_gap_p99 && result.joint_gap->most <= max_joint_gap)) &&
                    (!result.median_speed || *result.median_speed <= max_median_speed);
}

bool Judge::is_finite() const {
    return std::all_of(record_.poses.begin(), record_.poses.end(), [](const format::Pose& at) {
        double square = 0.0;
        for (const float value : at.rotation) {
            square += static_cast<double>(value) * static_cast<double>(value);
        }
        return std::isfinite(at.position[0]) && std::isfinite(at.position[1]) && std::isfinite(at.position[2]) &&
               square > 0.9 && square < 1.1;
    });
}

void Judge::measure_times(Judgement& result) const {
    std::vector<double> times;
    for (size_t step = 1; step < record_.step_ns.size(); ++step) {
        times.push_back(static_cast<double>(record_.step_ns[step]) * 1e-6);
    }
    std::sort(times.begin(), times.end(), std::greater<double>());
    result.mean_ms = std::accumulate(times.begin(), times.end(), 0.0) / static_cast<double>(times.size());
    result.slowest_1_percent_ms = times[std::max<size_t>(1, times.size() / 100) - 1];
    result.worst_ms = times[0];
}

uint32_t Judge::count_fallen() const {
    uint32_t count = 0;
    const size_t last = record_.frame_steps.size() - 1;
    for (size_t body = 0; body < scene_.bodies.size(); ++body) {
        count += is_dynamic(body) && center(last, body).y < lowest_ - fall_limit ? 1u : 0u;
    }
    return count;
}

// The depths of all contacts of the frame. A contact is a pair of shapes, a height field counts as one shape too.
void Judge::add_depths(size_t frame, std::vector<double>& depths, std::vector<DeepPair>& pairs) const {
    struct Placed {
        uint32_t body;
        uint32_t geometry;
        Solid solid;
        Box box;
    };
    std::vector<Placed> placed;
    placed.reserve(shapes_.size());
    for (const BodyShape& shape : shapes_) {
        const format::Pose& at = pose(frame, shape.body);
        Solid solid = transform(shape.solid, make_turn(at.rotation), to_point(at.position));
        const Box box = box_of(solid);
        placed.push_back({shape.body, shape.geometry, std::move(solid), box});
    }
    const uint32_t step = record_.frame_steps[frame];
    const auto add = [&](uint32_t body_a, uint32_t geometry_a, const Placed& b, double depth) {
        if (depth > -touching) {
            depths.push_back(depth);
            if (pair_count_ != 0) {
                pairs.push_back({step, body_a, b.body, geometry_a, b.geometry, depth});
            }
        }
    };

    for (const HeightField& field : fields_) {
        for (const Placed& at : placed) {
            if (may_touch(at.body, field.body)) {
                add(field.body, format::geometry_height_field, at, terrain_overlap(field, at.solid, at.box));
            }
        }
    }
    // Sorted by x: only shapes that started before it and have not ended can touch a shape.
    std::sort(placed.begin(), placed.end(), [](const Placed& a, const Placed& b) { return a.box.lower.x < b.box.lower.x; });
    for (size_t i = 0; i < placed.size(); ++i) {
        for (size_t k = i + 1; k < placed.size() && placed[k].box.lower.x <= placed[i].box.upper.x + touching; ++k) {
            if (may_touch(placed[i].body, placed[k].body) && are_near(placed[i].box, placed[k].box)) {
                add(placed[i].body, placed[i].geometry, placed[k], overlap_depth(placed[i].solid, placed[k].solid));
            }
        }
    }
}

// The space below the surface is made of each triangle's prism extended downward: the prism the body is deepest in
// counts.
double Judge::terrain_overlap(const HeightField& field, const Solid& solid, const Box& box) const {
    const auto cell_at = [&field](double value, double corner, int64_t cells) {
        const double cell = std::floor((value - corner) / field.cell);
        return static_cast<int64_t>(std::clamp(cell, -1.0, static_cast<double>(cells)));
    };
    const int64_t first_x = std::max<int64_t>(0, cell_at(box.lower.x, field.corner.x, field.cells_x));
    const int64_t first_z = std::max<int64_t>(0, cell_at(box.lower.z, field.corner.z, field.cells_z));
    const int64_t last_x = std::min(field.cells_x - 1, cell_at(box.upper.x, field.corner.x, field.cells_x));
    const int64_t last_z = std::min(field.cells_z - 1, cell_at(box.upper.z, field.corner.z, field.cells_z));
    double deepest = -infinity;
    for (int64_t z = first_z; z <= last_z; ++z) {
        for (int64_t x = first_x; x <= last_x; ++x) {
            const Point from = field.sample(x, z);
            const Point to = field.sample(x + 1, z + 1);
            for (const Point& side : {field.sample(x, z + 1), field.sample(x + 1, z)}) {
                const double highest = std::max({from.y, to.y, side.y});
                if (box.lower.y > highest + touching) {
                    continue;
                }
                std::vector<Point> corners = {from, to, side};
                const double bottom = std::min({from.y, to.y, side.y}) - terrain_depth;
                for (size_t i = 0; i < 3; ++i) {
                    const Point top = corners[i];
                    corners.push_back({top.x, bottom, top.z});
                }
                deepest = std::max(deepest, overlap_depth(solid, make_polyhedron(std::move(corners))));
            }
        }
    }
    return deepest;
}

void Judge::measure_drift(Judgement& result) const {
    for (size_t body = 0; body < scene_.bodies.size(); ++body) {
        if ((scene_.bodies[body].flags & format::body_track_drift) == 0) {
            continue;
        }
        const Point start = to_point(scene_.bodies[body].position);
        double farthest = result.drift.value_or(0.0);
        for (size_t frame = 0; frame < record_.frame_steps.size(); ++frame) {
            const Point moved = to_point(pose(frame, body).position) - start;
            farthest = std::max(farthest, std::hypot(moved.x, moved.z));
        }
        result.drift = farthest;
    }
}

void Judge::measure_joints(Judgement& result) const {
    if (scene_.joints.empty()) {
        return;
    }
    const size_t body_count = scene_.bodies.size();
    const double dt = scene_.header.step_seconds;
    const Point gravity_move{0.0, -static_cast<double>(scene_.header.gravity) * dt * dt, 0.0};
    std::vector<Point> centers[3]; // of this frame, the previous one and the one before that
    for (std::vector<Point>& points : centers) {
        points.resize(body_count);
    }
    std::vector<uint32_t> free_after(body_count, 0); // up to and including this step its joint does not count
    std::vector<double> gaps;
    uint64_t excluded = 0;
    for (size_t frame = 0; frame < record_.frame_steps.size(); ++frame) {
        const uint32_t step = record_.frame_steps[frame];
        std::swap(centers[1], centers[2]);
        std::swap(centers[0], centers[1]);
        for (size_t body = 0; body < body_count; ++body) {
            centers[0][body] = center(frame, body);
        }
        // No impacts are looked for between the skipped steps: no measurement is dropped, the result can only come out
        // worse.
        if (frame >= 2 && record_.frame_steps[frame - 2] == step - 2) {
            for (size_t body = 0; body < body_count; ++body) {
                const Point change =
                    centers[0][body] - centers[1][body] * 2.0 + centers[2][body] - gravity_move;
                if (is_dynamic(body) && length(change) > impact_speed * dt) {
                    free_after[body] = step + steps_after_impact;
                }
            }
        }
        // A settled scene has no impacts. A joint that jitters there must not be dropped because its jitter looks like
        // an impact.
        const bool settled = frame >= first_settled_frame();
        for (const format::Joint& joint : scene_.joints) {
            if (!settled && (step <= free_after[joint.body_a] || step <= free_after[joint.body_b])) {
                ++excluded;
                continue;
            }
            const format::Pose& a = pose(frame, joint.body_a);
            const format::Pose& b = pose(frame, joint.body_b);
            const Point gap = to_point(b.position) - to_point(a.position) +
                              rotate(make_turn(b.rotation), to_point(joint.anchor_b)) -
                              rotate(make_turn(a.rotation), to_point(joint.anchor_a));
            gaps.push_back(length(gap));
        }
    }
    result.excluded_joint_ratio =
        static_cast<double>(excluded) / static_cast<double>(excluded + static_cast<uint64_t>(gaps.size()));
    result.joint_gap = quantiles(gaps);
}

void Judge::measure_speed(Judgement& result) const {
    // A scene that never stops.
    for (const format::Body& body : scene_.bodies) {
        if (body.type == format::body_kinematic &&
            (length(to_point(body.velocity)) > 0.0 || length(to_point(body.angular_velocity)) > 0.0)) {
            return;
        }
    }
    std::vector<double> speeds;
    for (size_t body = 0; body < scene_.bodies.size(); ++body) {
        if (!is_dynamic(body)) {
            continue;
        }
        Point before = center(first_settled_frame() - 1, body);
        for (size_t frame = first_settled_frame(); frame < record_.frame_steps.size(); ++frame) {
            const Point now = center(frame, body);
            speeds.push_back(length(now - before) / scene_.header.step_seconds);
            before = now;
        }
    }
    if (!speeds.empty()) {
        result.median_speed = quantile(speeds, 0.5);
    }
}

} // namespace

bool judge(const SceneData& scene, const RecordData& record, Judgement& result, std::string& error,
           uint32_t pair_count) {
    result = {};
    Judge worker(scene, record, pair_count);
    if (!worker.prepare(error)) {
        return false;
    }
    worker.measure(result);
    return true;
}

} // namespace physics_judge
