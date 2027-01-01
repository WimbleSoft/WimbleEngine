// PhysX with the scene files of the physics comparison. Writes the same record as the others, the judge reads it.
// Rules: docs/physics-details.md, "Chaos".
#include "PxPhysicsAPI.h"
#include "rounds.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <vector>

#define NOMINMAX
#include <Windows.h>

using namespace physx;
namespace format = physics_scene;

namespace {

struct Options {
    rivals::RoundOptions rounds;
    std::string solver = "pgs";
    std::string wait = "sleep"; // sleep, yield, spin
    PxU32 iterations = 4;
    PxU32 velocity = 1;
    PxU32 batch = 128;
    PxU32 steps = 1; // how many times PhysX is stepped in one step of the scene
    PxU32 ccd = 0; // 1: sweeps (eENABLE_CCD), 2: speculative contacts
    float push_speed = 0.0f; // m/s, the largest speed at which overlapping bodies are pushed apart. 0: PhysX's default
    bool articulation = false; // joined bodies become articulations instead of bodies with D6 joints
};

// An error also means that PhysX dropped contacts: those runs must not be used.
class Errors : public PxErrorCallback {
public:
    void reportError(PxErrorCode::Enum code, const char* message, const char* file, int line) override {
        if (count_++ < 5) {
            std::fprintf(stderr, "physx %d: %s (%s:%d)\n", static_cast<int>(code), message, file, line);
        }
    }
    [[nodiscard]] PxU32 count() const { return count_; }

private:
    PxU32 count_ = 0;
};

PxVec3 to_vec(const float (&v)[3]) {
    return {v[0], v[1], v[2]};
}
PxVec3 to_vec(const double (&v)[3]) {
    return {static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2])};
}
PxQuat to_quat(const float (&q)[4]) {
    return PxQuat(q[0], q[1], q[2], q[3]).getNormalized();
}
// PhysX's capsules and the twist of its joints are on X, those of the scene on Y.
PxQuat x_to_y() {
    return PxQuat(PxHalfPi, PxVec3(0.0f, 0.0f, 1.0f));
}

PxFilterFlags filter_ccd(PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData,
                         PxPairFlags& flags, const void*, PxU32) {
    flags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eDETECT_CCD_CONTACT;
    return PxFilterFlag::eDEFAULT;
}
PxFilterFlags filter(PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData,
                     PxPairFlags& flags, const void*, PxU32) {
    flags = PxPairFlag::eCONTACT_DEFAULT;
    return PxFilterFlag::eDEFAULT;
}

// Built once, shared by all rounds.
struct Parts {
    std::vector<PxMaterial*> materials;
    std::vector<PxGeometryHolder> geometries;
    std::vector<PxTransform> places; // from the scene's axes to those of PhysX
};

bool build_parts(PxPhysics& physics, const samples::physics::SceneData& scene, Parts& parts) {
    for (const format::Material& source : scene.materials) {
        // The scene wants the square root of the product, PhysX has no such rule. With equal materials the average is
        // the same number.
        if (source.friction != scene.materials[0].friction) {
            std::fprintf(stderr, "materials with different friction are not supported\n");
            return false;
        }
        PxMaterial* const material = physics.createMaterial(source.friction, source.friction, source.restitution);
        material->setRestitutionCombineMode(PxCombineMode::eMAX);
        parts.materials.push_back(material);
    }
    const PxCookingParams cooking{physics.getTolerancesScale()};
    for (const format::Geometry& source : scene.geometries) {
        PxTransform place(PxIdentity);
        PxGeometryHolder holder;
        const PxVec3* const vertices = reinterpret_cast<const PxVec3*>(scene.vertices.data()) + source.first_vertex;
        switch (source.kind) {
        case format::geometry_sphere:
            holder.storeAny(PxSphereGeometry(source.radius));
            break;
        case format::geometry_capsule:
            holder.storeAny(PxCapsuleGeometry(source.radius, source.half_height));
            place.q = x_to_y();
            break;
        case format::geometry_box:
            holder.storeAny(PxBoxGeometry(to_vec(source.half_extents)));
            break;
        case format::geometry_hull: {
            PxConvexMeshDesc desc;
            desc.points.data = vertices;
            desc.points.count = source.vertex_count;
            desc.points.stride = sizeof(PxVec3);
            desc.flags = PxConvexFlag::eCOMPUTE_CONVEX;
            PxConvexMesh* const mesh = PxCreateConvexMesh(cooking, desc, physics.getPhysicsInsertionCallback());
            if (mesh == nullptr) {
                return false;
            }
            holder.storeAny(PxConvexMeshGeometry(mesh));
            break;
        }
        case format::geometry_mesh: {
            PxTriangleMeshDesc desc;
            desc.points.data = vertices;
            desc.points.count = source.vertex_count;
            desc.points.stride = sizeof(PxVec3);
            desc.triangles.data = scene.indices.data() + source.first_index;
            desc.triangles.count = source.index_count / 3;
            desc.triangles.stride = 3 * sizeof(PxU32);
            PxTriangleMesh* const mesh = PxCreateTriangleMesh(cooking, desc, physics.getPhysicsInsertionCallback());
            if (mesh == nullptr) {
                return false;
            }
            holder.storeAny(PxTriangleMeshGeometry(mesh));
            break;
        }
        case format::geometry_height_field: {
            const float* const heights = scene.heights.data() + source.first_height;
            const PxU32 count = source.samples_x * source.samples_z;
            const auto [lowest, highest] = std::minmax_element(heights, heights + count);
            const float middle = 0.5f * (*lowest + *highest);
            const float scale = std::max((*highest - *lowest) / 65534.0f, 1e-6f);
            std::vector<PxHeightFieldSample> samples(count); // rows along X
            for (PxU32 x = 0; x < source.samples_x; ++x) {
                for (PxU32 z = 0; z < source.samples_z; ++z) {
                    PxHeightFieldSample& sample = samples[x * source.samples_z + z];
                    sample.height =
                        static_cast<PxI16>(std::lround((heights[z * source.samples_x + x] - middle) / scale));
                    sample.materialIndex0 = 0;
                    sample.materialIndex1 = 0;
                    sample.setTessFlag();
                }
            }
            PxHeightFieldDesc desc;
            desc.nbRows = source.samples_x;
            desc.nbColumns = source.samples_z;
            desc.samples.data = samples.data();
            desc.samples.stride = sizeof(PxHeightFieldSample);
            PxHeightField* const field = PxCreateHeightField(desc, physics.getPhysicsInsertionCallback());
            if (field == nullptr) {
                return false;
            }
            holder.storeAny(PxHeightFieldGeometry(field, {}, scale, source.cell_size, source.cell_size));
            place.p.y = middle;
            break;
        }
        default:
            return false;
        }
        parts.geometries.push_back(holder);
        parts.places.push_back(place);
    }
    return true;
}

class PhysxRun final : public rivals::SceneRun {
public:
    PhysxRun(PxPhysics& physics, PxCpuDispatcher& dispatcher, const samples::physics::SceneData& scene,
             const Parts& parts, const Options& options)
        : source_(scene), steps_(options.steps) {
        PxSceneDesc desc(physics.getTolerancesScale());
        desc.gravity = {0.0f, -scene.header.gravity, 0.0f};
        desc.cpuDispatcher = &dispatcher;
        desc.filterShader = options.ccd == 1 ? filter_ccd : filter;
        desc.solverType = options.solver == "tgs" ? PxSolverType::eTGS : PxSolverType::ePGS;
        desc.broadPhaseType = PxBroadPhaseType::ePABP;
        desc.solverBatchSize = options.batch;
        if (options.ccd == 1) {
            desc.flags |= PxSceneFlag::eENABLE_CCD;
        }
        scene_ = physics.createScene(desc);

        actors_.resize(scene.bodies.size());
        if (options.articulation) {
            add_articulations(physics, parts, options);
        }
        for (size_t i = 0; i < scene.bodies.size(); ++i) {
            if (actors_[i] == nullptr) {
                add_body(physics, static_cast<PxU32>(i), parts, options);
            }
        }
        if (!options.articulation) {
            for (const format::Joint& joint : scene.joints) {
                add_joint(physics, joint);
            }
        }
    }
    ~PhysxRun() override {
        for (PxJoint* const joint : joints_) {
            joint->release();
        }
        for (PxArticulationReducedCoordinate* const articulation : articulations_) {
            articulation->release();
        }
        for (PxRigidActor* const actor : actors_) {
            if (articulations_.empty() || actor->is<PxArticulationLink>() == nullptr) {
                actor->release();
            }
        }
        scene_->release();
    }

    void step(PxU32 step) override {
        const double seconds = source_.header.step_seconds / steps_;
        for (PxU32 part = 1; part <= steps_; ++part) {
            move_kinematics((step - 1) * source_.header.step_seconds + part * seconds);
            scene_->simulate(static_cast<float>(seconds));
            scene_->fetchResults(true);
        }
    }
    void append_poses(samples::physics::RecordData& record) const override {
        for (PxRigidActor* const actor : actors_) {
            const PxTransform place = actor->getGlobalPose();
            record.poses.push_back({{place.p.x, place.p.y, place.p.z}, {place.q.x, place.q.y, place.q.z, place.q.w}});
        }
    }

private:
    void move_kinematics(double seconds) {
        for (size_t i = 0; i < actors_.size(); ++i) {
            const format::Body& body = source_.bodies[i];
            if (body.type == format::body_kinematic) {

                static_cast<PxRigidDynamic*>(actors_[i])->setKinematicTarget(
                    to_transform(rivals::kinematic_pose(body, seconds)));
            }
        }
    }
    static PxTransform to_transform(const format::Pose& pose) {
        return {to_vec(pose.position), to_quat(pose.rotation)};
    }

    void add_shapes(PxPhysics& physics, PxRigidActor& actor, const format::Body& body, const Parts& parts) {
        for (PxU32 i = 0; i < body.shape_count; ++i) {
            const format::Shape& shape = source_.shapes[body.first_shape + i];
            // Not put into the query tree: it would be a cost the others do not have.
            PxShape* const made = physics.createShape(parts.geometries[shape.geometry].any(),
                                                      *parts.materials[shape.material], true,
                                                      PxShapeFlag::eSIMULATION_SHAPE);
            made->setLocalPose(PxTransform(to_vec(shape.offset), to_quat(shape.rotation)) *
                               parts.places[shape.geometry]);
            actor.attachShape(*made);
            made->release();
        }
    }

    static void set_mass(PxRigidBody& target, const format::Body& body, const Options& options) {
        const float (&m)[6] = body.inertia; // xx, yy, zz, xy, yz, zx
        PxQuat axes;
        const PxVec3 inertia = PxDiagonalize(
            PxMat33(PxVec3(m[0], m[3], m[5]), PxVec3(m[3], m[1], m[4]), PxVec3(m[5], m[4], m[2])), axes);
        target.setMass(body.mass);
        target.setCMassLocalPose({to_vec(body.center), axes});
        target.setMassSpaceInertiaTensor(inertia);
        target.setLinearDamping(0.0f);
        target.setAngularDamping(0.0f);
        if (options.push_speed > 0.0f) {
            target.setMaxDepenetrationVelocity(options.push_speed);
        }
        if (options.ccd != 0 && (body.flags & format::body_no_sweep) == 0) {
            target.setRigidBodyFlag(
                options.ccd == 1 ? PxRigidBodyFlag::eENABLE_CCD : PxRigidBodyFlag::eENABLE_SPECULATIVE_CCD, true);
        }
    }

    void add_body(PxPhysics& physics, PxU32 index, const Parts& parts, const Options& options) {
        const format::Body& body = source_.bodies[index];
        const PxTransform place(to_vec(body.position), to_quat(body.rotation));
        if (body.type == format::body_fixed) {
            PxRigidStatic* const fixed = physics.createRigidStatic(place);
            add_shapes(physics, *fixed, body, parts);
            scene_->addActor(*fixed);
            actors_[index] = fixed;
            return;
        }
        PxRigidDynamic* const moving = physics.createRigidDynamic(place);
        add_shapes(physics, *moving, body, parts);
        if (body.type == format::body_kinematic) {
            moving->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
        } else {
            set_mass(*moving, body, options);
            moving->setSleepThreshold(0.0f);
            moving->setSolverIterationCounts(options.iterations, options.velocity);
        }
        scene_->addActor(*moving);
        if (body.type == format::body_dynamic) {
            moving->setLinearVelocity(to_vec(body.velocity));
            moving->setAngularVelocity(to_vec(body.angular_velocity));
        }
        actors_[index] = moving;
    }

    // Every group of bodies connected by joints becomes one articulation, which is what PhysX recommends for ragdolls.
    // The groups must be trees and the starting velocities of a group equal; the scenes are like that.
    void add_articulations(PxPhysics& physics, const Parts& parts, const Options& options) {
        std::vector<std::vector<PxU32>> joints_of(source_.bodies.size());
        for (size_t i = 0; i < source_.joints.size(); ++i) {
            joints_of[source_.joints[i].body_a].push_back(static_cast<PxU32>(i));
            joints_of[source_.joints[i].body_b].push_back(static_cast<PxU32>(i));
        }
        for (PxU32 root = 0; root < source_.bodies.size(); ++root) {
            if (joints_of[root].empty() || actors_[root] != nullptr) {
                continue;
            }
            PxArticulationReducedCoordinate* const articulation = physics.createArticulationReducedCoordinate();
            articulation->setSolverIterationCounts(options.iterations, options.velocity);
            articulation->setSleepThreshold(0.0f);
            add_link(physics, *articulation, nullptr, root, parts, options);
            std::vector<PxU32> waiting{root};
            while (!waiting.empty()) {
                const PxU32 parent = waiting.back();
                waiting.pop_back();
                for (const PxU32 index : joints_of[parent]) {
                    const format::Joint& joint = source_.joints[index];
                    const bool parent_is_a = joint.body_a == parent;
                    const PxU32 child = parent_is_a ? joint.body_b : joint.body_a;
                    if (actors_[child] != nullptr) {
                        continue;
                    }
                    PxArticulationLink& link = add_link(
                        physics, *articulation, static_cast<PxArticulationLink*>(actors_[parent]), child, parts,
                                                                                 options);
                    set_link_joint(*link.getInboundJoint(), joint, parent_is_a,
                                   to_quat(source_.bodies[parent].rotation), to_quat(source_.bodies[child].rotation));
                    waiting.push_back(child);
                }
            }
            scene_->addArticulation(*articulation);
            articulation->setRootLinearVelocity(to_vec(source_.bodies[root].velocity));
            articulation->setRootAngularVelocity(to_vec(source_.bodies[root].angular_velocity));
            articulations_.push_back(articulation);
        }
    }

    PxArticulationLink& add_link(PxPhysics& physics, PxArticulationReducedCoordinate& articulation,
                                 PxArticulationLink* parent, PxU32 index, const Parts& parts, const Options& options) {
        const format::Body& body = source_.bodies[index];
        PxArticulationLink* const link =
            articulation.createLink(parent, {to_vec(body.position), to_quat(body.rotation)});
        add_shapes(physics, *link, body, parts);
        set_mass(*link, body, options);
        actors_[index] = link;
        return *link;
    }

    static void set_link_joint(PxArticulationJointReducedCoordinate& joint, const format::Joint& source,
                               bool parent_is_a,
                               const PxQuat& parent_rotation, const PxQuat& child_rotation) {
        const PxTransform frame_a(to_vec(source.anchor_a), to_quat(source.frame_a) * x_to_y());
        const PxTransform frame_b(to_vec(source.anchor_b), to_quat(source.frame_b) * x_to_y());
        const PxTransform parent_frame = parent_is_a ? frame_a : frame_b;
        const PxTransform child_frame = parent_is_a ? frame_b : frame_a;
        joint.setParentPose(parent_frame);
        joint.setChildPose(child_frame);
        // PhysX places the links from the joint positions: the parts of a rotation vector, and it does not take them
        // from the starting places of the links itself.
        PxQuat turn = (parent_rotation * parent_frame.q).getConjugate() * (child_rotation * child_frame.q);
        if (turn.w < 0.0f) {
            turn = -turn;
        }
        float angle = 0.0f;
        PxVec3 direction(0.0f);
        turn.toRadiansAndUnitAxis(angle, direction);
        const PxVec3 position = direction * angle;
        const PxJointFrictionParams friction(source.friction_torque, source.friction_torque, 0.0f);
        const auto limit = [&](PxArticulationAxis::Enum axis, float lower, float upper) {
            joint.setMotion(axis, PxArticulationMotion::eLIMITED);
            joint.setLimitParams(axis, PxArticulationLimit(lower, upper));
            joint.setFrictionParams(axis, friction);
            joint.setJointPosition(axis, position[static_cast<PxU32>(axis)]); // eTWIST, eSWING1, eSWING2 are 0, 1, 2
        };
        if (source.kind == format::joint_hinge) {
            joint.setJointType(PxArticulationJointType::eREVOLUTE);
            limit(PxArticulationAxis::eTWIST, parent_is_a ? source.lower : -source.upper,
                  parent_is_a ? source.upper : -source.lower);
        } else {
            // The limits of the two swing axes are independent here: a pyramid in place of the cone.
            joint.setJointType(PxArticulationJointType::eSPHERICAL);
            limit(PxArticulationAxis::eTWIST, -source.twist, source.twist);
            limit(PxArticulationAxis::eSWING1, -source.cone, source.cone);
            limit(PxArticulationAxis::eSWING2, -source.cone, source.cone);
        }
    }

    void add_joint(PxPhysics& physics, const format::Joint& source) {
        const PxTransform frame_a(to_vec(source.anchor_a), to_quat(source.frame_a) * x_to_y());
        const PxTransform frame_b(to_vec(source.anchor_b), to_quat(source.frame_b) * x_to_y());
        PxD6Joint* const joint =
            PxD6JointCreate(physics, actors_[source.body_a], frame_a, actors_[source.body_b], frame_b);
        const bool hinge = source.kind == format::joint_hinge;
        const float lower = hinge ? source.lower : -source.twist;
        const float upper = hinge ? source.upper : source.twist;
        if (upper - lower < 2.0f * 3.1415f) {
            joint->setMotion(PxD6Axis::eTWIST, PxD6Motion::eLIMITED);
            joint->setTwistLimit(PxJointAngularLimitPair(lower, upper));
        } else {
            joint->setMotion(PxD6Axis::eTWIST, PxD6Motion::eFREE);
        }
        if (!hinge) {
            const bool limited = source.cone < 3.1415f;
            joint->setMotion(PxD6Axis::eSWING1, limited ? PxD6Motion::eLIMITED : PxD6Motion::eFREE);
            joint->setMotion(PxD6Axis::eSWING2, limited ? PxD6Motion::eLIMITED : PxD6Motion::eFREE);
            if (limited) {
                joint->setSwingLimit(PxJointLimitCone(source.cone, source.cone));
            }
        }
        if (source.friction_torque > 0.0f) {
            // As on the Chaos side: a drive towards zero speed that reaches the friction torque at friction_speed.
            constexpr float friction_speed = 0.01f; // rad/s
            const PxD6JointDrive drive(0.0f, source.friction_torque / friction_speed, source.friction_torque);
            joint->setDrive(hinge ? PxD6Drive::eTWIST : PxD6Drive::eSLERP, drive);
            joint->setDriveVelocity(PxVec3(0.0f), PxVec3(0.0f));
            joint->setConstraintFlag(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES, true);
        }
        joints_.push_back(joint);
    }

    const samples::physics::SceneData& source_;
    PxU32 steps_;
    PxScene* scene_ = nullptr;
    std::vector<PxRigidActor*> actors_; // in the order of the scene
    std::vector<PxJoint*> joints_;
    std::vector<PxArticulationReducedCoordinate*> articulations_;
};

bool parse(int argc, char** argv, Options& options) {
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string_view name = argv[i];
        const char* const value = argv[i + 1];
        const PxU32 number = static_cast<PxU32>(std::strtoul(value, nullptr, 10));
        if (rivals::parse_round_option(argv[i], value, options.rounds)) {
            continue;
        }
        if (name == "--solver") {
            options.solver = value;
        } else if (name == "--wait") {
            options.wait = value;
        } else if (name == "--iterations") {
            options.iterations = number;
        } else if (name == "--velocity") {
            options.velocity = number;
        } else if (name == "--batch") {
            options.batch = number;
        } else if (name == "--steps") {
            options.steps = number;
        } else if (name == "--ccd") {
            options.ccd = number;
        } else if (name == "--articulation") {
            options.articulation = number != 0;
        } else if (name == "--push-speed") {
            options.push_speed = static_cast<float>(number);
        } else {
            return false;
        }
    }
    return argc % 2 == 1 && rivals::complete(options.rounds) && options.steps != 0 &&
           (options.solver == "pgs" || options.solver == "tgs") &&
           (options.wait == "sleep" || options.wait == "yield" || options.wait == "spin");
}

PxDefaultCpuDispatcher* make_dispatcher(const Options& options) {
    DWORD_PTR process = 0;
    DWORD_PTR system = 0;
    GetProcessAffinityMask(GetCurrentProcess(), &process, &system);
    // The first thread of every core comes first (Windows numbers the two threads of a core next to each other), so the
    // calling thread, which PhysX keeps mostly asleep, finds a place of its own when the mask has more threads.
    std::vector<PxU32> masks;
    for (std::uint64_t half : {0x5555'5555ull, 0xAAAA'AAAAull}) {
        for (std::uint64_t left = process & half; left != 0 && masks.size() < options.rounds.threads; left &= left -
             1) {
            masks.push_back(static_cast<PxU32>(left & (~left + 1)));
        }
    }
    if (masks.size() < options.rounds.threads) {
        std::fprintf(stderr, "%u threads do not fit in the process mask\n", options.rounds.threads);
        return nullptr;
    }
    using Wait = PxDefaultCpuDispatcherWaitForWorkMode;
    const Wait::Enum wait = options.wait == "spin"    ? Wait::eYIELD_PROCESSOR
                            : options.wait == "yield" ? Wait::eYIELD_THREAD
                                                      : Wait::eWAIT_FOR_WORK;
    return PxDefaultCpuDispatcherCreate(options.rounds.threads, masks.data(), wait, options.wait == "spin" ? 32u : 0u);
}

} // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parse(argc, argv, options)) {
        std::fprintf(stderr,
                     "usage: physx_bench --scene <file> --out <record> [--solver pgs|tgs] [--iterations N] "
                     "[--velocity N] [--steps N] [--batch N] [--ccd 0|1|2] [--articulation 0|1] [--push-speed N] "
                     "[--wait sleep|yield|spin] [--threads T] [--rounds N] [--pace 60]\n");
        return 2;
    }
    samples::physics::SceneData scene;
    if (!samples::physics::read_scene(options.rounds.scene.c_str(), scene)) {
        return 1;
    }

    PxDefaultAllocator allocator;
    Errors errors;
    PxFoundation* const foundation = PxCreateFoundation(PX_PHYSICS_VERSION, allocator, errors);
    PxPhysics* const physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale());
    PxInitExtensions(*physics, nullptr);
    PxDefaultCpuDispatcher* const dispatcher = make_dispatcher(options);
    Parts parts;
    if (dispatcher == nullptr || !build_parts(*physics, scene, parts)) {
        return 1;
    }

    char settings[64];
    std::snprintf(settings, sizeof(settings), "%s steps=%u it=%u vel=%u batch=%u ccd=%u art=%d push=%g %s",
                  options.solver.c_str(), options.steps, options.iterations, options.velocity, options.batch,
                  options.ccd, options.articulation ? 1 : 0, static_cast<double>(options.push_speed),
                  options.wait.c_str());
    const auto make = [&]() -> rivals::SceneRun* {
        return new PhysxRun(*physics, *dispatcher, scene, parts, options);
    };
    const bool written = rivals::run_rounds(
        scene, options.rounds, "physx", settings,
        [](void* context) { return (*static_cast<decltype(make)*>(context))(); },
        const_cast<void*>(static_cast<const void*>(&make)));
    if (errors.count() != 0) {
        std::fprintf(stderr, "%u errors, the record must not be used\n", errors.count());
        return 1;
    }
    std::fflush(nullptr);
    return written ? 0 : 1; // the process ends here, the shared PhysX objects are not released one by one
}
