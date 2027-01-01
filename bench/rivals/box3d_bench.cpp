// Box3D with the scene files of the physics comparison. Writes the same record as the others, the judge reads it.
// Rules: docs/physics-details.md, "Chaos".
#include "rounds.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <vector>

#include "box3d/box3d.h"

namespace format = physics_scene;

namespace {

struct Options {
    rivals::RoundOptions rounds;
    int substeps = 4;
    int steps = 1; // how many times Box3D is stepped in one step of the scene
    bool continuous = true; // moving bodies are swept against static ones, Box3D's default
    bool recycle = true; // contacts of bodies that barely moved are kept, Box3D's default
};

b3Vec3 to_vec(const float (&v)[3]) {
    return {v[0], v[1], v[2]};
}
b3Pos to_pos(const double (&v)[3]) {
    return {static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2])};
}
b3Quat to_quat(const float (&q)[4]) {
    return b3NormalizeQuat({{q[0], q[1], q[2]}, q[3]});
}
// The twist of Box3D's joints is on Z, that of the scene on Y.
b3Quat z_to_y() {
    return b3MakeQuatFromAxisAngle({1.0f, 0.0f, 0.0f}, -0.5f * B3_PI);
}

// The large shapes are built once and shared by all rounds.
struct Parts {
    std::vector<b3HullData*> hulls; // null for the geometries that are not hulls
    std::vector<b3MeshData*> meshes;
    std::vector<b3HeightFieldData*> fields;
};

bool build_parts(const samples::physics::SceneData& scene, Parts& parts) {
    for (const format::Geometry& source : scene.geometries) {
        b3HullData* hull = nullptr;
        b3MeshData* mesh = nullptr;
        b3HeightFieldData* field = nullptr;
        const auto* const vertices = reinterpret_cast<const b3Vec3*>(scene.vertices.data()) + source.first_vertex;
        if (source.kind == format::geometry_hull) {
            hull = b3CreateHull(vertices, static_cast<int>(source.vertex_count), static_cast<int>(source.vertex_count));
            if (hull == nullptr) {
                std::fprintf(stderr, "Box3D could not build a hull of %u points\n", source.vertex_count);
                return false;
            }
        } else if (source.kind == format::geometry_mesh) {
            b3MeshDef def{};
            std::vector<std::int32_t> indices(scene.indices.begin() + source.first_index,
                                              scene.indices.begin() + source.first_index + source.index_count);
            def.vertices = const_cast<b3Vec3*>(vertices);
            def.stride = sizeof(b3Vec3);
            def.indices = indices.data();
            def.vertexCount = static_cast<int>(source.vertex_count);
            def.triangleCount = static_cast<int>(source.index_count / 3);
            def.identifyEdges = true;
            mesh = b3CreateMesh(&def, nullptr, 0);
            if (mesh == nullptr) {
                std::fprintf(stderr, "Box3D could not build a mesh of %u triangles\n", source.index_count / 3);
                return false;
            }
        } else if (source.kind == format::geometry_height_field) {
            // Box3D divides a cell along the other diagonal. Turned a quarter around Y the field has that of the scene:
            // its x is the scene's z backwards, its z is the scene's x.
            const float* const heights = scene.heights.data() + source.first_height;
            std::vector<float> turned(static_cast<std::size_t>(source.samples_x) * source.samples_z);
            for (std::uint32_t x = 0; x < source.samples_x; ++x) {
                for (std::uint32_t z = 0; z < source.samples_z; ++z) {
                    turned[x * source.samples_z + (source.samples_z - 1 - z)] = heights[z * source.samples_x + x];
                }
            }
            std::vector<std::uint8_t> materials(
                static_cast<std::size_t>(source.samples_x - 1) * (source.samples_z - 1), std::uint8_t{0});
            const auto [lowest, highest] = std::minmax_element(turned.begin(), turned.end());
            b3HeightFieldDef def{};
            def.heights = turned.data();
            def.materialIndices = materials.data();
            def.scale = {source.cell_size, 1.0f, source.cell_size};
            def.countX = static_cast<int>(source.samples_z);
            def.countZ = static_cast<int>(source.samples_x);
            def.globalMinimumHeight = *lowest;
            def.globalMaximumHeight = *highest;
            field = b3CreateHeightField(&def);
            if (field == nullptr) {
                std::fprintf(stderr, "Box3D could not build the height field\n");
                return false;
            }
        }
        parts.hulls.push_back(hull);
        parts.meshes.push_back(mesh);
        parts.fields.push_back(field);
    }
    return true;
}

class Box3dRun final : public rivals::SceneRun {
public:
    Box3dRun(const samples::physics::SceneData& scene, const Parts& parts, const Options& options)
        : source_(scene), options_(options) {
        b3WorldDef def = b3DefaultWorldDef();
        def.gravity = {0.0f, -scene.header.gravity, 0.0f};
        def.enableSleep = false;
        def.enableContinuous = options.continuous;
        def.workerCount = options.rounds.threads;
        world_ = b3CreateWorld(&def);
        for (const format::Body& body : scene.bodies) {
            add_body(body, parts);
        }
        for (const format::Joint& joint : scene.joints) {
            add_joint(joint);
        }
    }
    ~Box3dRun() override { b3DestroyWorld(world_); }

    void step(std::uint32_t step) override {
        const double seconds = source_.header.step_seconds / options_.steps;
        for (int part = 1; part <= options_.steps; ++part) {
            for (const std::size_t i : kinematic_) {
                const format::Pose pose = rivals::kinematic_pose(
                    source_.bodies[i], (step - 1) * source_.header.step_seconds + part * seconds);
                b3Body_SetTargetTransform(bodies_[i], {to_pos(pose.position), to_quat(pose.rotation)},
                                          static_cast<float>(seconds), true);
            }
            b3World_Step(world_, static_cast<float>(seconds), options_.substeps);
        }
    }
    void append_poses(samples::physics::RecordData& record) const override {
        for (std::size_t i = 0; i < bodies_.size(); ++i) {
            const format::Body& body = source_.bodies[i];
            if (body.type == format::body_fixed) { // its place in Box3D may be turned, see build_parts
                format::Pose& pose = record.poses.emplace_back();
                std::copy(body.position, body.position + 3, pose.position);
                std::copy(body.rotation, body.rotation + 4, pose.rotation);
                continue;
            }
            const b3Pos p = b3Body_GetPosition(bodies_[i]);
            const b3Quat q = b3Body_GetRotation(bodies_[i]);
            record.poses.push_back({{p.x, p.y, p.z}, {q.v.x, q.v.y, q.v.z, q.s}});
        }
    }

private:
    void add_body(const format::Body& body, const Parts& parts) {
        const format::Shape* const shapes = source_.shapes.data() + body.first_shape;
        b3BodyDef def = b3DefaultBodyDef();
        def.type = body.type == format::body_fixed       ? b3_staticBody
                   : body.type == format::body_kinematic ? b3_kinematicBody
                                                         : b3_dynamicBody;
        def.position = to_pos(body.position);
        def.rotation = to_quat(body.rotation);
        def.linearVelocity = to_vec(body.velocity);
        def.angularVelocity = to_vec(body.angular_velocity);
        def.enableSleep = false;
        if (body.shape_count == 1 && parts.fields[shapes[0].geometry] != nullptr) {
            const format::Geometry& field = source_.geometries[shapes[0].geometry];
            // The scenes do not turn or offset the terrain.
            def.position.z += static_cast<float>(field.samples_z - 1) * field.cell_size;
            def.rotation = b3MakeQuatFromAxisAngle({0.0f, 1.0f, 0.0f}, 0.5f * B3_PI);
        }
        const b3BodyId id = b3CreateBody(world_, &def);
        for (std::uint32_t i = 0; i < body.shape_count; ++i) {
            add_shape(id, shapes[i], parts);
        }
        if (body.type == format::body_dynamic) {
            const float (&m)[6] = body.inertia; // xx, yy, zz, xy, yz, zx
            b3MassData mass{};
            mass.mass = body.mass;
            mass.center = to_vec(body.center);
            mass.inertia = {{m[0], m[3], m[5]}, {m[3], m[1], m[4]}, {m[5], m[4], m[2]}};
            b3Body_SetMassData(id, mass);
            b3Body_SetLinearVelocity(id, to_vec(body.velocity)); // that of the center of mass, which has just moved
            b3Body_EnableContactRecycling(id, options_.recycle);
        } else if (body.type == format::body_kinematic) {
            kinematic_.push_back(bodies_.size());
        }
        bodies_.push_back(id);
    }

    void add_shape(b3BodyId id, const format::Shape& shape, const Parts& parts) {
        const format::Geometry& geometry = source_.geometries[shape.geometry];
        const format::Material& material = source_.materials[shape.material];
        const b3Transform place{to_vec(shape.offset), to_quat(shape.rotation)};
        b3ShapeDef def = b3DefaultShapeDef();
        def.density = shape.density;
        def.baseMaterial.friction = material.friction;
        def.baseMaterial.restitution = material.restitution;
        def.updateBodyMass = false;
        switch (geometry.kind) {
        case format::geometry_sphere: {
            const b3Sphere sphere{place.p, geometry.radius};
            b3CreateSphereShape(id, &def, &sphere);
            break;
        }
        case format::geometry_capsule: {
            const b3Vec3 up = b3RotateVector(place.q, {0.0f, geometry.half_height, 0.0f});
            const b3Capsule capsule{b3Sub(place.p, up), b3Add(place.p, up), geometry.radius};
            b3CreateCapsuleShape(id, &def, &capsule);
            break;
        }
        case format::geometry_box: {
            const float (&h)[3] = geometry.half_extents;
            const b3BoxHull box = b3MakeTransformedBoxHull(h[0], h[1], h[2], place);
            b3CreateHullShape(id, &def, &box.base);
            break;
        }
        case format::geometry_hull:
            b3CreateTransformedHullShape(id, &def, parts.hulls[shape.geometry], place, {1.0f, 1.0f, 1.0f});
            break;
        case format::geometry_mesh:
            b3CreateMeshShape(id, &def, parts.meshes[shape.geometry], {1.0f, 1.0f, 1.0f});
            break;
        default:
            b3CreateHeightFieldShape(id, &def, parts.fields[shape.geometry]);
            break;
        }
    }

    void add_joint(const format::Joint& source) {
        const auto base = [&](b3JointDef& def) {
            def.bodyIdA = bodies_[source.body_a];
            def.bodyIdB = bodies_[source.body_b];
            def.localFrameA = {to_vec(source.anchor_a), b3MulQuat(to_quat(source.frame_a), z_to_y())};
            def.localFrameB = {to_vec(source.anchor_b), b3MulQuat(to_quat(source.frame_b), z_to_y())};
            def.collideConnected = false;
        };
        // Friction: a motor towards zero speed that is never stronger than the friction torque.
        if (source.kind == format::joint_hinge) {
            b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
            base(def.base);
            def.enableLimit = true;
            def.lowerAngle = source.lower;
            def.upperAngle = source.upper;
            def.enableMotor = source.friction_torque > 0.0f;
            def.maxMotorTorque = source.friction_torque;
            b3CreateRevoluteJoint(world_, &def);
            return;
        }
        b3SphericalJointDef def = b3DefaultSphericalJointDef();
        base(def.base);
        def.enableConeLimit = source.cone < 3.1415f;
        def.coneAngle = source.cone;
        def.enableTwistLimit = source.twist < 3.1f; // Box3D takes at most 0.99 pi
        def.lowerTwistAngle = -source.twist;
        def.upperTwistAngle = source.twist;
        def.enableMotor = source.friction_torque > 0.0f;
        def.maxMotorTorque = source.friction_torque;
        b3CreateSphericalJoint(world_, &def);
    }

    const samples::physics::SceneData& source_;
    const Options& options_;
    b3WorldId world_{};
    std::vector<b3BodyId> bodies_; // in the order of the scene
    std::vector<std::size_t> kinematic_;
};

bool parse(int argc, char** argv, Options& options) {
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string_view name = argv[i];
        const int number = std::atoi(argv[i + 1]);
        if (rivals::parse_round_option(argv[i], argv[i + 1], options.rounds)) {
            continue;
        }
        if (name == "--substeps") {
            options.substeps = number;
        } else if (name == "--steps") {
            options.steps = number;
        } else if (name == "--continuous") {
            options.continuous = number != 0;
        } else if (name == "--recycle") {
            options.recycle = number != 0;
        } else {
            return false;
        }
    }
    return argc % 2 == 1 && rivals::complete(options.rounds) && options.substeps > 0 && options.steps > 0;
}

} // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parse(argc, argv, options)) {
        std::fprintf(stderr,
                     "usage: box3d_bench --scene <file> --out <record> [--substeps N] [--steps N] [--continuous 0|1] "
                     "[--recycle 0|1] [--threads T] [--rounds N] [--pace 60]\n");
        return 2;
    }
    samples::physics::SceneData scene;
    Parts parts;
    if (!samples::physics::read_scene(options.rounds.scene.c_str(), scene) || !build_parts(scene, parts)) {
        return 1;
    }
    char settings[64];
    std::snprintf(settings, sizeof(settings), "steps=%d substeps=%d continuous=%d recycle=%d", options.steps,
                  options.substeps, options.continuous ? 1 : 0, options.recycle ? 1 : 0);
    const auto make = [&]() -> rivals::SceneRun* { return new Box3dRun(scene, parts, options); };
    const bool written = rivals::run_rounds(
        scene, options.rounds, "box3d", settings,
        [](void* context) { return (*static_cast<decltype(make)*>(context))(); },
        const_cast<void*>(static_cast<const void*>(&make)));
    return written ? 0 : 1;
}
