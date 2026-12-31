#include "physics/scene_file.h"
#include "physics/scene_world.h"
#include "physics_judge/convex.h"
#include "physics_judge/judge.h"
#include "support/job_scope.h"
#include "support/test.h"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

using namespace wimble;
using physics_judge::Judgement;
using physics_judge::Point;
using physics_judge::Solid;
using samples::physics::RecordData;
using samples::physics::SceneData;

namespace {

constexpr u32 step_count = 240;
constexpr u32 ground = 0;
constexpr u32 box = 1;
constexpr u32 ball = 2; // and 3, attached with a joint

u32 add_geometry(SceneData& scene, u32 kind, f32 radius, const Point& half_extents) {
    physics_scene::Geometry geometry{};
    geometry.kind = kind;
    geometry.radius = radius;
    geometry.half_extents[0] = static_cast<f32>(half_extents.x);
    geometry.half_extents[1] = static_cast<f32>(half_extents.y);
    geometry.half_extents[2] = static_cast<f32>(half_extents.z);
    scene.geometries.push_back(geometry);
    return static_cast<u32>(scene.geometries.size()) - 1;
}

void add_body(SceneData& scene, u32 type, u32 geometry, const Point& position) {
    physics_scene::Shape shape{};
    shape.geometry = geometry;
    shape.density = 1000.0f;
    shape.rotation[3] = 1.0f;
    physics_scene::Body body{};
    body.type = type;
    body.position[0] = position.x;
    body.position[1] = position.y;
    body.position[2] = position.z;
    body.rotation[3] = 1.0f;
    body.first_shape = static_cast<u32>(scene.shapes.size());
    body.shape_count = 1;
    scene.shapes.push_back(shape);
    scene.bodies.push_back(body);
}

SceneData empty_scene() {
    SceneData scene;
    scene.header.step_seconds = 1.0 / 60.0;
    scene.header.step_count = step_count;
    scene.header.gravity = 9.81f;
    scene.header.content_id = 7;
    scene.materials.push_back({0.6f, 0.0f});
    return scene;
}

// A box resting on the ground and two spheres 10 cm apart, attached to each other.
SceneData resting_scene() {
    SceneData scene = empty_scene();
    const u32 floor = add_geometry(scene, physics_scene::geometry_box, 0.0f, {5.0, 0.5, 5.0});
    const u32 cube = add_geometry(scene, physics_scene::geometry_box, 0.0f, {0.5, 0.5, 0.5});
    const u32 sphere = add_geometry(scene, physics_scene::geometry_sphere, 0.25f, {0.0, 0.0, 0.0});
    add_body(scene, physics_scene::body_fixed, floor, {0.0, -0.5, 0.0});
    add_body(scene, physics_scene::body_dynamic, cube, {0.0, 0.5, 0.0});
    add_body(scene, physics_scene::body_dynamic, sphere, {2.0, 0.25, 0.0});
    add_body(scene, physics_scene::body_dynamic, sphere, {2.625, 0.25, 0.0});
    scene.bodies[box].flags = physics_scene::body_track_drift;
    physics_scene::Joint joint{};
    joint.kind = physics_scene::joint_spherical;
    joint.body_a = ball;
    joint.body_b = ball + 1;
    joint.anchor_a[0] = 0.3125f;
    joint.anchor_b[0] = -0.3125f;
    joint.frame_a[3] = 1.0f;
    joint.frame_b[3] = 1.0f;
    joint.cone = 3.0f;
    joint.twist = 3.0f;
    scene.joints.push_back(joint);
    return scene;
}

// move(step, body) is the distance from the body's starting place.
template <class Move>
RecordData make_record(const SceneData& scene, const Move& move) {
    RecordData record;
    record.header.content_id = scene.header.content_id;
    record.header.body_count = static_cast<u32>(scene.bodies.size());
    for (u32 step = 1; step <= step_count; ++step) {
        record.step_ns.push_back(step * u64{1000});
        record.frame_steps.push_back(step);
        for (u32 body = 0; body < scene.bodies.size(); ++body) {
            const Point moved = move(step, body);
            const physics_scene::Body& source = scene.bodies[body];
            physics_scene::Pose pose{};
            pose.position[0] = source.position[0] + moved.x;
            pose.position[1] = source.position[1] + moved.y;
            pose.position[2] = source.position[2] + moved.z;
            pose.rotation[3] = 1.0f;
            record.poses.push_back(pose);
        }
    }
    return record;
}

Judgement judge(const SceneData& scene, const RecordData& record) {
    Judgement result;
    std::string error;
    const bool judged = physics_judge::judge(scene, record, result, error);
    REQUIRE_EQ(error, std::string());
    REQUIRE(judged);
    return result;
}

void require_near(double value, double expected, double tolerance) {
    REQUIRE_LE(std::abs(value - expected), tolerance);
}

Point still(u32, u32) {
    return {0.0, 0.0, 0.0};
}

Solid make_cube(double half) {
    std::vector<Point> corners;
    for (u32 i = 0; i < 8; ++i) {
        corners.push_back({(i & 1) != 0 ? half : -half, (i & 2) != 0 ? half : -half, (i & 4) != 0 ? half : -half});
    }
    return physics_judge::make_polyhedron(corners);
}

} // namespace

TEST_CASE(judge_finds_known_errors) {
    const SceneData scene = resting_scene();

    const Judgement clean = judge(scene, make_record(scene, still));
    REQUIRE(clean.passed);
    REQUIRE_EQ(clean.contacts, u64{3} * 20);
    require_near(clean.penetration.most, 0.0, 1e-9);
    REQUIRE_EQ(*clean.drift, 0.0);
    REQUIRE_EQ(clean.joint_gap->most, 0.0);
    REQUIRE_EQ(*clean.median_speed, 0.0);
    require_near(clean.mean_ms, 0.121, 1e-9); // from step 2 to 240
    require_near(clean.slowest_1_percent_ms, 0.239, 1e-9);
    require_near(clean.worst_ms, 0.240, 1e-9);

    // The box is 20 mm deep. The other measures stay clean.
    const Judgement sunk = judge(scene, make_record(scene, [](u32, u32 body) {
        return Point{0.0, body == box ? -0.020 : 0.0, 0.0};
    }));
    REQUIRE(!sunk.passed);
    require_near(sunk.penetration.p99, 0.020, 1e-9);
    REQUIRE_LE(*sunk.drift, physics_judge::max_drift);
    REQUIRE_LE(sunk.joint_gap->most, physics_judge::max_joint_gap_p99);
    REQUIRE_LE(*sunk.median_speed, physics_judge::max_median_speed);

    // The box slowly drifts 5 cm during the whole scene.
    const Judgement slid = judge(scene, make_record(scene, [](u32 step, u32 body) {
        return Point{0.0, 0.0, body == box ? 0.05 * step / step_count : 0.0};
    }));
    REQUIRE(!slid.passed);
    require_near(*slid.drift, 0.050, 1e-9);
    REQUIRE_LE(slid.penetration.most, physics_judge::max_penetration_p99);
    REQUIRE_LE(slid.joint_gap->most, physics_judge::max_joint_gap_p99);
    REQUIRE_LE(*slid.median_speed, physics_judge::max_median_speed);

    // The joint opens by 4 cm in the first second and stays so.
    const Judgement opened = judge(scene, make_record(scene, [](u32 step, u32 body) {
        return Point{body == ball + 1 ? 0.04 * (step < 60 ? step : 60) / 60.0 : 0.0, 0.0, 0.0};
    }));
    REQUIRE(!opened.passed);
    require_near(opened.joint_gap->p99, 0.040, 1e-9);
    require_near(opened.joint_gap->most, 0.040, 1e-9);
    REQUIRE_EQ(opened.excluded_joint_ratio, 0.0);
    REQUIRE_LE(opened.penetration.most, physics_judge::max_penetration_p99);
    REQUIRE_EQ(*opened.drift, 0.0);
    REQUIRE_LE(*opened.median_speed, physics_judge::max_median_speed);
}

TEST_CASE(judge_leaves_out_the_first_step_time) {
    const SceneData scene = resting_scene();
    RecordData record = make_record(scene, still);
    for (u64& ns : record.step_ns) {
        ns = 1'000'000;
    }
    record.step_ns[0] = 100'000'000;
    const Judgement result = judge(scene, record);
    require_near(result.mean_ms, 1.0, 1e-9);
    require_near(result.slowest_1_percent_ms, 1.0, 1e-9);
    require_near(result.worst_ms, 1.0, 1e-9);
}

TEST_CASE(judge_lists_the_deepest_pairs) {
    const SceneData scene = resting_scene();
    // The box goes a little deeper in every step: the deepest two contacts are those of the last two measurements.
    const RecordData record = make_record(scene, [](u32 step, u32 body) {
        return Point{0.0, body == box ? -0.0001 * step : 0.0, 0.0};
    });
    Judgement result;
    std::string error;
    REQUIRE(physics_judge::judge(scene, record, result, error, 2));
    REQUIRE_EQ(result.deepest.size(), usize{2});
    for (u32 i = 0; i < 2; ++i) {
        const physics_judge::DeepPair& pair = result.deepest[i];
        const u32 step = step_count - i * physics_judge::penetration_stride;
        REQUIRE_EQ(pair.step, step);
        REQUIRE_EQ(pair.body_a + pair.body_b, ground + box);
        REQUIRE_EQ(pair.geometry_a, u32{physics_scene::geometry_box});
        REQUIRE_EQ(pair.geometry_b, u32{physics_scene::geometry_box});
        require_near(pair.depth, 0.0001 * step, 1e-9);
    }
    REQUIRE(judge(scene, record).deepest.empty());
}

TEST_CASE(judge_finds_jitter_and_lost_bodies) {
    const SceneData scene = resting_scene();
    // All moving bodies go back and forth by 1 mm in every step: no place drifts but the speed is 0.06 m/s.
    const Judgement shaken = judge(scene, make_record(scene, [](u32 step, u32 body) {
        return Point{body != ground && step % 2 == 0 ? 0.001 : 0.0, 0.0, 0.0};
    }));
    REQUIRE(!shaken.passed);
    require_near(*shaken.median_speed, 0.060, 1e-6);

    // A box that fell through the ground has no contact.
    const Judgement lost = judge(scene, make_record(scene, [](u32 step, u32 body) {
        return Point{0.0, body == box ? -0.1 * step : 0.0, 0.0};
    }));
    REQUIRE(!lost.passed);
    REQUIRE_EQ(lost.fallen_bodies, 1u);

    RecordData broken = make_record(scene, still);
    broken.poses[5].position[1] = std::nan("");
    const Judgement not_finite = judge(scene, broken);
    REQUIRE(!not_finite.finite);
    REQUIRE(!not_finite.passed);
}

// The step of the impact and the two after it do not count, the fourth does.
TEST_CASE(judge_forgives_joint_only_at_impact) {
    const SceneData scene = resting_scene();
    const auto open_for = [&scene](u32 steps) {
        return judge(scene, make_record(scene, [steps](u32 step, u32 body) {
            return Point{body == ball + 1 && step >= 50 && step < 50 + steps ? 0.04 : 0.0, 0.0, 0.0};
        }));
    };
    const Judgement brief = open_for(3);
    REQUIRE(brief.passed);
    REQUIRE_GT(brief.excluded_joint_ratio, 0.0);
    // Open between steps 50 and 54: the velocity changes at 50 and 51, it is forgiven until 53.
    const Judgement longer = open_for(5);
    REQUIRE(!longer.passed);
    require_near(longer.joint_gap->most, 0.040, 1e-9);
}

TEST_CASE(judge_rejects_mismatched_record) {
    const SceneData scene = resting_scene();
    Judgement result;
    std::string error;
    RecordData other_scene = make_record(scene, still);
    other_scene.header.content_id = 8;
    REQUIRE(!physics_judge::judge(scene, other_scene, result, error));

    RecordData sparse = make_record(scene, still);
    const usize missing = 200;
    const auto first = sparse.poses.begin() + static_cast<std::ptrdiff_t>(missing * scene.bodies.size());
    sparse.poses.erase(first, first + static_cast<std::ptrdiff_t>(scene.bodies.size()));
    sparse.frame_steps.erase(sparse.frame_steps.begin() + static_cast<std::ptrdiff_t>(missing));
    REQUIRE(!physics_judge::judge(scene, sparse, result, error));
}

// Depths computed by hand.
TEST_CASE(judge_measures_depth) {
    using physics_judge::make_round;
    using physics_judge::overlap_depth;
    const Solid cube = make_cube(0.5);
    REQUIRE_EQ(cube.planes.size(), usize{6});
    REQUIRE_EQ(cube.edges.size(), usize{12});
    REQUIRE_EQ(cube.directions.size(), usize{3});

    const f32 no_turn[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    const Solid above = transform(cube, physics_judge::make_turn(no_turn), {0.3, 0.99, -0.2});
    require_near(overlap_depth(cube, above), 0.01, 1e-12);

    // One is turned 45 degrees around z, the other around x: two edges cross.
    const f32 about_z[4] = {0.0f, 0.0f, 0.382683432f, 0.923879533f};
    const f32 about_x[4] = {0.382683432f, 0.0f, 0.0f, 0.923879533f};
    const Solid lower = transform(cube, physics_judge::make_turn(about_z), {0.0, 0.0, 0.0});
    const Solid upper = transform(cube, physics_judge::make_turn(about_x), {0.0, std::sqrt(2.0) - 0.01, 0.0});
    require_near(overlap_depth(lower, upper), 0.01, 1e-6);

    // Diagonally off the edge, 0.1 m away.
    const Point corner{0.56, 0.58, 0.0};
    require_near(overlap_depth(make_round(corner, corner, 0.12), cube), 0.02, 1e-9);
    // Its center is 5 cm below the face.
    const Point inside{0.0, 0.45, 0.0};
    require_near(overlap_depth(cube, make_round(inside, inside, 0.1)), 0.15, 1e-9);
    // Two crossed capsules.
    require_near(overlap_depth(make_round({-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.1),
                               make_round({0.2, 0.15, -1.0}, {0.2, 0.15, 1.0}, 0.1)),
                 0.05, 1e-12);
}

TEST_CASE(judge_measures_depth_in_terrain) {
    // A 4 m square, slope one half in the x direction.
    SceneData scene = empty_scene();
    const u32 field = add_geometry(scene, physics_scene::geometry_height_field, 0.0f, {0.0, 0.0, 0.0});
    scene.geometries[field].samples_x = 5;
    scene.geometries[field].samples_z = 5;
    scene.geometries[field].cell_size = 1.0f;
    for (u32 z = 0; z < 5; ++z) {
        for (u32 x = 0; x < 5; ++x) {
            scene.heights.push_back(0.5f * static_cast<f32>(x));
        }
    }
    const u32 sphere = add_geometry(scene, physics_scene::geometry_sphere, 0.25f, {0.0, 0.0, 0.0});
    add_body(scene, physics_scene::body_fixed, field, {-2.0, 0.0, -2.0});
    const double slant = std::sqrt(1.25);
    const double reach = 0.25 - 0.005;
    add_body(scene, physics_scene::body_dynamic, sphere, {0.3 - 0.5 / slant * reach, 1.15 + reach / slant, 0.2});

    const Judgement resting = judge(scene, make_record(scene, still));
    REQUIRE(resting.passed);
    REQUIRE_EQ(resting.contacts, u64{20});
    require_near(resting.penetration.most, 0.005, 1e-6);

    // A body completely below the surface is sunk too.
    const Judgement below = judge(scene, make_record(scene, [](u32, u32 body) {
        return Point{0.0, body == 1 ? -3.0 : 0.0, 0.0};
    }));
    REQUIRE(!below.passed);
    REQUIRE_EQ(below.fallen_bodies, 0u);
    REQUIRE_GT(below.penetration.most, physics_judge::max_penetration);
}

// The engine itself, through the file: a scene at rest passes.
TEST_CASE(judge_passes_simulated_scene) {
    const SceneData scene = resting_scene();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    const auto world = std::make_unique<samples::physics::SceneWorld>();
    REQUIRE(world->init(scene, *jobs, 4));
    RecordData record;
    record.header.content_id = scene.header.content_id;
    record.header.body_count = static_cast<u32>(scene.bodies.size());
    for (u32 step = 1; step <= step_count; ++step) {
        world->world().step(*jobs);
        record.step_ns.push_back(world->world().stats().total_ns);
        world->append_frame(step, record);
    }

    char path[L_tmpnam];
    REQUIRE(std::tmpnam(path) != nullptr);
    REQUIRE(samples::physics::write_record(path, record));
    RecordData read;
    const bool is_read = samples::physics::read_record(path, read);
    std::remove(path);
    REQUIRE(is_read);
    REQUIRE(read.step_ns == record.step_ns);
    const Judgement result = judge(scene, read);
    REQUIRE_GT(result.contacts, u64{0});
    REQUIRE(result.passed);
}
