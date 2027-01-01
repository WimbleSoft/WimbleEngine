#include "PhysicsBench.h"

#include "Async/Fundamental/Scheduler.h"
#include "Async/TaskGraphInterfaces.h"
#include "Chaos/Box.h"
#include "Chaos/Capsule.h"
#include "Chaos/CollisionFilterData.h"
#include "Chaos/Convex.h"
#include "Chaos/Defines.h"
#include "Chaos/HeightField.h"
#include "Chaos/ImplicitObjectScaled.h"
#include "Chaos/ImplicitObjectTransformed.h"
#include "Chaos/ImplicitObjectUnion.h"
#include "Chaos/PBDJointConstraintData.h"
#include "Chaos/PBDJointConstraintTypes.h"
#include "Chaos/ParticleHandle.h"
#include "Chaos/PhysicalMaterials.h"
#include "Chaos/ShapeInstance.h"
#include "Chaos/Sphere.h"
#include "ChaosSolverConfiguration.h"
#include "ChaosSolversModule.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "PBDRigidsSolver.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

#include "scene_format.h"

namespace
{

namespace Format = physics_scene;
using Chaos::FSingleParticlePhysicsProxy;

constexpr double CmPerMeter = 100;
constexpr double SquareCmPerMeter = 1e4; // inertia and torque

struct FPhysicsOptions
{
	FString Scene;
	FString Out;
	int32 Iterations = 8;
	int32 Velocity = 2;
	int32 Projection = 1;
	int32 Partition = 0;
	FString Switches; // console variables, name=value joined with +
	int32 Rounds = 5;
	int32 Pace = 0;
	float FrictionSpeed = 0.01f; // rad/s, joint friction reaches its largest torque at this speed. 0: no friction
	int32 Ccd = 0; // 1: on moving bodies without body_no_sweep, 2: on all of them
	bool bMacd = false; // collision detection also sees the body's motion in the step
};

struct FSceneTables
{
	Format::SceneHeader Header{};
	TArray<Format::Material> Materials;
	TArray<Format::Geometry> Geometries;
	TArray<Format::Shape> Shapes;
	TArray<Format::Body> Bodies;
	TArray<Format::Joint> Joints;
	TArray<float> Vertices;
	TArray<uint32> Indices;
	TArray<float> Heights;
};

// The shared parts of the rounds that never change.
struct FSharedParts
{
	TArray<Chaos::FMaterialHandle> Materials;
	TArray<Chaos::FImplicitObjectPtr> BodyGeometries; // one per body, most point to the same object
};

struct FRound
{
	TArray<uint64> StepNs;
	TArray<uint64> UpdateNs;
	TArray<Format::Pose> LastPoses;
};

uint64 NowNs()
{
	return static_cast<uint64>(FPlatformTime::ToSeconds64(FPlatformTime::Cycles64()) * 1e9);
}

// --- Axes: right handed, Y up, meters <-> left handed, Z up, centimeters ---

template <class T>
Chaos::FVec3 ToCentimeters(const T (&V)[3])
{
	return Chaos::FVec3(CmPerMeter * V[0], CmPerMeter * V[2], CmPerMeter * V[1]);
}

// The rotation axis changes sign when mirrored.
Chaos::FVec3 ToAngular(const float (&W)[3])
{
	return Chaos::FVec3(-W[0], -W[2], -W[1]);
}

FQuat ToQuat(const FQuat& Q)
{
	return FQuat(-Q.X, -Q.Z, -Q.Y, Q.W).GetNormalized();
}
FQuat LoadQuat(const float (&Q)[4])
{
	return FQuat(Q[0], Q[1], Q[2], Q[3]);
}

Format::Pose ToPose(const Chaos::FVec3& X, const Chaos::FRotation3& R)
{
	Format::Pose Pose{};
	Pose.position[0] = X.X / CmPerMeter;
	Pose.position[1] = X.Z / CmPerMeter;
	Pose.position[2] = X.Y / CmPerMeter;
	Pose.rotation[0] = static_cast<float>(-R.X);
	Pose.rotation[1] = static_cast<float>(-R.Z);
	Pose.rotation[2] = static_cast<float>(-R.Y);
	Pose.rotation[3] = static_cast<float>(R.W);
	return Pose;
}

// --- Scene file ---

template <class T>
bool ReadTable(const TArray<uint8>& Bytes, int64& Offset, TArray<T>& Table, uint64 Count)
{
	if (Count > static_cast<uint64>(Bytes.Num() - Offset) / sizeof(T))
	{
		return false;
	}
	Table.SetNumUninitialized(static_cast<int32>(Count));
	FMemory::Memcpy(Table.GetData(), Bytes.GetData() + Offset, Count * sizeof(T));
	Offset += static_cast<int64>(Count * sizeof(T));
	return true;
}

// Does not check whether the numbers are valid, the writer of the file and the judge do.
bool ReadScene(const FString& Path, FSceneTables& Scene)
{
	TArray<uint8> Bytes;
	if (!FFileHelper::LoadFileToArray(Bytes, *Path) || Bytes.Num() < static_cast<int32>(sizeof(Format::SceneHeader)))
	{
		return false;
	}
	Format::SceneHeader& Header = Scene.Header;
	FMemory::Memcpy(&Header, Bytes.GetData(), sizeof(Header));
	if (Header.magic != Format::scene_magic || Header.version != Format::format_version || Header.step_count == 0)
	{
		return false;
	}
	int64 Offset = sizeof(Header);
	return ReadTable(Bytes, Offset, Scene.Materials, Header.material_count) &&
		ReadTable(Bytes, Offset, Scene.Geometries, Header.geometry_count) &&
		ReadTable(Bytes, Offset, Scene.Shapes, Header.shape_count) &&
		ReadTable(Bytes, Offset, Scene.Bodies, Header.body_count) &&
		ReadTable(Bytes, Offset, Scene.Joints, Header.joint_count) &&
		ReadTable(Bytes, Offset, Scene.Vertices, static_cast<uint64>(Header.vertex_count) * 3) &&
		ReadTable(Bytes, Offset, Scene.Indices, Header.index_count) &&
		ReadTable(Bytes, Offset, Scene.Heights, Header.height_count) && Offset == Bytes.Num();
}

// --- Geometry and material ---

// The collision margin Unreal gives to boxes and convex bodies, cm.
double CollisionMargin(const FVector& Size)
{
	return FMath::Min(0.05 * Size.GetMin(), 10.0);
}

// Returns empty for a triangle mesh: S1-S4 have none and the judge does not measure it either.
Chaos::FImplicitObjectPtr MakeGeometry(const FSceneTables& Scene, const Format::Geometry& Geometry)
{
	const double Radius = CmPerMeter * Geometry.radius;
	switch (Geometry.kind)
	{
	case Format::geometry_sphere:
		return Chaos::FImplicitObjectPtr(new Chaos::FImplicitSphere3(Chaos::FVec3(0, 0, 0), Radius));
	case Format::geometry_capsule:
	{
		const double Half = CmPerMeter * Geometry.half_height;
		return Chaos::FImplicitObjectPtr(new Chaos::FCapsule(Chaos::FVec3(0, 0, -Half), Chaos::FVec3(0, 0, Half), Radius));
	}
	case Format::geometry_box:
	{
		const Chaos::FVec3 Half = ToCentimeters(Geometry.half_extents);
		const double Margin = CollisionMargin(FVector(2 * Half.X, 2 * Half.Y, 2 * Half.Z));
		return Chaos::FImplicitObjectPtr(new Chaos::TBox<Chaos::FReal, 3>(
			Chaos::FVec3(-Half.X, -Half.Y, -Half.Z), Chaos::FVec3(Half.X, Half.Y, Half.Z), Margin));
	}
	case Format::geometry_hull:
	{
		TArray<Chaos::FVec3f> Points;
		Points.Reserve(static_cast<int32>(Geometry.vertex_count));
		FBox Bounds(ForceInit);
		for (uint32 I = 0; I < Geometry.vertex_count; ++I)
		{
			const float* const V = Scene.Vertices.GetData() + (static_cast<int64>(Geometry.first_vertex) + I) * 3;
			Points.Add(Chaos::FVec3f(100.0f * V[0], 100.0f * V[2], 100.0f * V[1]));
			Bounds += FVector(CmPerMeter * V[0], CmPerMeter * V[2], CmPerMeter * V[1]);
		}
		// The margin sits in the wrapper as in Unreal, the inner body has no margin.
		const TRefCountPtr<Chaos::FConvex> Convex(new Chaos::FConvex(Points, 0.0f));
		return Chaos::FImplicitObjectPtr(MakeImplicitObjectPtr<Chaos::TImplicitObjectInstanced<Chaos::FConvex>>(
			Convex, CollisionMargin(Bounds.GetSize())));
	}
	case Format::geometry_height_field:
	{
		const int32 Rows = static_cast<int32>(Geometry.samples_z);
		const int32 Columns = static_cast<int32>(Geometry.samples_x);
		TArray<Chaos::FReal> Heights;
		Heights.Reserve(Rows * Columns);
		for (int32 I = 0; I < Rows * Columns; ++I)
		{
			Heights.Add(CmPerMeter * Scene.Heights[static_cast<int32>(Geometry.first_height) + I]);
		}
		TArray<uint8> MaterialIndices;
		MaterialIndices.Add(0);
		const double Cell = CmPerMeter * Geometry.cell_size;
		return Chaos::FImplicitObjectPtr(
			new Chaos::FHeightField(MoveTemp(Heights), MoveTemp(MaterialIndices), Rows, Columns, Chaos::FVec3(Cell, Cell, 1)));
	}
	default:
		return Chaos::FImplicitObjectPtr();
	}
}

bool MakeSharedParts(const FSceneTables& Scene, FSharedParts& Parts)
{
	for (const Format::Material& Source : Scene.Materials)
	{
		// So that the product of the two materials gives Wimble's sqrt(a * b).
		const float Friction = FMath::Sqrt(Source.friction);
		const Chaos::FMaterialHandle Handle = Chaos::FPhysicalMaterialManager::Get().Create();
		auto* const Material = Handle.Get();
		using ECombine = decltype(Material->FrictionCombineMode);
		Material->Friction = Friction;
		Material->StaticFriction = Friction;
		Material->Restitution = Source.restitution;
		Material->FrictionCombineMode = ECombine::Multiply;
		Material->RestitutionCombineMode = ECombine::Max;
		Chaos::FPhysicalMaterialManager::Get().UpdateMaterial(Handle);
		Parts.Materials.Add(Handle);
	}

	TArray<Chaos::FImplicitObjectPtr> Geometries;
	for (const Format::Geometry& Geometry : Scene.Geometries)
	{
		Geometries.Add(MakeGeometry(Scene, Geometry));
	}
	for (const Format::Body& Body : Scene.Bodies)
	{
		TArray<Chaos::FImplicitObjectPtr> Children;
		for (uint32 I = 0; I < Body.shape_count; ++I)
		{
			const Format::Shape& Shape = Scene.Shapes[static_cast<int32>(Body.first_shape + I)];
			const Chaos::FImplicitObjectPtr& Geometry = Geometries[static_cast<int32>(Shape.geometry)];
			if (!Geometry.IsValid())
			{
				return false;
			}
			const bool bPlaced = Shape.offset[0] != 0 || Shape.offset[1] != 0 || Shape.offset[2] != 0 ||
				Shape.rotation[0] != 0 || Shape.rotation[1] != 0 || Shape.rotation[2] != 0;
			if (bPlaced)
			{
				const Chaos::FRigidTransform3 Transform(
					ToCentimeters(Shape.offset), Chaos::FRotation3(ToQuat(LoadQuat(Shape.rotation))));
				Children.Add(Chaos::FImplicitObjectPtr(
					new Chaos::TImplicitObjectTransformed<Chaos::FReal, 3>(Geometry, Transform)));
			}
			else
			{
				Children.Add(Geometry);
			}
		}
		if (Children.Num() == 1)
		{
			Parts.BodyGeometries.Add(Children[0]);
		}
		else
		{
			Parts.BodyGeometries.Add(Chaos::FImplicitObjectPtr(new Chaos::FImplicitObjectUnion(MoveTemp(Children))));
		}
	}
	return true;
}

// --- Mass ---

// The eigenvectors of the symmetric tensor go to the columns of Axes, its eigenvalues to the diagonal of Tensor
// (Jacobi). Axes is always a rotation, never a reflection.
void Diagonalize(double (&Tensor)[3][3], double (&Axes)[3][3])
{
	constexpr int32 Pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
	const double Limit = 1e-12 * (Tensor[0][0] + Tensor[1][1] + Tensor[2][2]);
	for (int32 Turn = 0; Turn < 48; ++Turn)
	{
		const int32 P = Pairs[Turn % 3][0];
		const int32 Q = Pairs[Turn % 3][1];
		if (FMath::Abs(Tensor[P][Q]) <= Limit)
		{
			continue;
		}
		const double Theta = (Tensor[Q][Q] - Tensor[P][P]) / (2 * Tensor[P][Q]);
		const double Tan = (Theta < 0 ? -1.0 : 1.0) / (FMath::Abs(Theta) + FMath::Sqrt(Theta * Theta + 1));
		const double Cos = 1 / FMath::Sqrt(Tan * Tan + 1);
		const double Sin = Tan * Cos;
		const auto Mix = [Cos, Sin](double& First, double& Second) {
			const double Old = First;
			First = Cos * Old - Sin * Second;
			Second = Sin * Old + Cos * Second;
		};
		for (int32 K = 0; K < 3; ++K)
		{
			Mix(Tensor[K][P], Tensor[K][Q]);
		}
		for (int32 K = 0; K < 3; ++K)
		{
			Mix(Tensor[P][K], Tensor[Q][K]);
		}
		for (int32 K = 0; K < 3; ++K)
		{
			Mix(Axes[K][P], Axes[K][Q]);
		}
	}
}

void SetMass(Chaos::FRigidBodyHandle_External& Handle, const Format::Body& Body)
{
	// xx, yy, zz, xy, yz, zx; y and z are swapped.
	const float* const I = Body.inertia;
	double Tensor[3][3] = {{I[0], I[5], I[3]}, {I[5], I[2], I[4]}, {I[3], I[4], I[1]}};
	double Axes[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
	Diagonalize(Tensor, Axes);
	const double Principal[3] = {
		SquareCmPerMeter * Tensor[0][0], SquareCmPerMeter * Tensor[1][1], SquareCmPerMeter * Tensor[2][2]};
	const FMatrix Rotation(FVector(Axes[0][0], Axes[1][0], Axes[2][0]), FVector(Axes[0][1], Axes[1][1], Axes[2][1]),
		FVector(Axes[0][2], Axes[1][2], Axes[2][2]), FVector::ZeroVector);

	Handle.SetM(Body.mass);
	Handle.SetInvM(1.0 / Body.mass);
	Handle.SetI(Chaos::TVec3<Chaos::FRealSingle>(
		static_cast<float>(Principal[0]), static_cast<float>(Principal[1]), static_cast<float>(Principal[2])));
	Handle.SetInvI(Chaos::TVec3<Chaos::FRealSingle>(
		static_cast<float>(1 / Principal[0]), static_cast<float>(1 / Principal[1]), static_cast<float>(1 / Principal[2])));
	Handle.SetCenterOfMass(ToCentimeters(Body.center));
	Handle.SetRotationOfMass(Chaos::FRotation3(FQuat(Rotation)));
}

// --- One round ---

// Where the kinematic body is after Seconds. It is not added up step by step, so no error builds up.
Chaos::FRigidTransform3 KinematicPlace(const Format::Body& Body, double Seconds)
{
	const FVector Move = ToCentimeters(Body.velocity) * Seconds;
	const FVector Spin = ToAngular(Body.angular_velocity);
	const double Speed = Spin.Size();
	FQuat Rotation = ToQuat(LoadQuat(Body.rotation));
	if (Speed > 0)
	{
		Rotation = FQuat(Spin / Speed, Speed * Seconds) * Rotation;
	}
	const FVector Place = FVector(ToCentimeters(Body.position)) + Move;
	return Chaos::FRigidTransform3(Chaos::FVec3(Place.X, Place.Y, Place.Z), Chaos::FRotation3(Rotation));
}

class FSceneRun
{
public:
	FSceneRun(const FSceneTables& InScene, const FSharedParts& InParts, const FPhysicsOptions& InOptions)
		: Scene(InScene), Parts(InParts), Options(InOptions)
	{
	}

	~FSceneRun()
	{
		if (Solver == nullptr)
		{
			return;
		}
		// The solver deletes the joint and the body's proxy.
		for (Chaos::FJointConstraint* const Joint : Joints)
		{
			Solver->UnregisterObject(Joint);
		}
		for (FSingleParticlePhysicsProxy* const Proxy : Proxies)
		{
			Solver->UnregisterObject(Proxy);
		}
		FChaosSolversModule::GetModule()->DestroySolver(Solver);
	}

	FSceneRun(const FSceneRun&) = delete;
	FSceneRun& operator=(const FSceneRun&) = delete;

	bool Init()
	{
		// SingleThread is only about who starts the step, the ParallelFors still spread over the workers. With TaskGraph the
		// calling thread waits idle and Chaos would run on 6 cores instead of 7.
		Solver = FChaosSolversModule::GetModule()->CreateSolver(nullptr, -1, Chaos::EThreadingMode::SingleThread);
		if (Solver == nullptr)
		{
			return false;
		}
		// The remaining fields are Unreal's defaults, the engine that builds a scene sets up the solver this way too.
		FChaosSolverConfiguration Config;
		Config.PositionIterations = Options.Iterations;
		Config.VelocityIterations = Options.Velocity;
		Config.ProjectionIterations = Options.Projection;
		Solver->ApplyConfig(Config);
		Solver->SetGenerateCollisionData(false);
		Solver->GetEvolution()->GetGravityForces().SetAcceleration(
			Chaos::FVec3(0, 0, -CmPerMeter * Scene.Header.gravity), 0);

		for (int32 I = 0; I < Scene.Bodies.Num(); ++I)
		{
			if (!AddBody(Scene.Bodies[I], Parts.BodyGeometries[I]))
			{
				return false;
			}
		}
		for (const Format::Joint& Joint : Scene.Joints)
		{
			AddJoint(Joint);
		}
		return true;
	}

	// Step starts at 1.
	void Advance(uint32 Step, FRound& Round)
	{
		const double Seconds = Step * Scene.Header.step_seconds;
		for (int32 I = 0; I < Scene.Bodies.Num(); ++I)
		{
			if (Scene.Bodies[I].type == Format::body_kinematic)
			{
				Proxies[I]->GetGameThreadAPI().SetKinematicTarget(KinematicPlace(Scene.Bodies[I], Seconds));
			}
		}
		const uint64 Start = NowNs();
		const FGraphEventRef Event = Solver->AdvanceAndDispatch_External(Scene.Header.step_seconds);
		if (Event.IsValid())
		{
			FTaskGraphInterface::Get().WaitUntilTaskCompletes(Event, ENamedThreads::GameThread);
		}
		const uint64 Stepped = NowNs();
		Solver->UpdateGameThreadStructures();
		Round.UpdateNs.Add(NowNs() - Stepped);
		Round.StepNs.Add(Stepped - Start);
	}

	void AppendPoses(uint32 Step, TArray<Format::Pose>& Poses) const
	{
		for (int32 I = 0; I < Scene.Bodies.Num(); ++I)
		{
			const Format::Body& Body = Scene.Bodies[I];
			if (Body.type == Format::body_dynamic)
			{
				const Chaos::FRigidBodyHandle_External& Handle = Proxies[I]->GetGameThreadAPI();
				Poses.Add(ToPose(Handle.X(), Handle.R()));
			}
			else if (Body.type == Format::body_kinematic)
			{
				// The solver does not write the kinematic body back to the game side. At the end of the step the body is exactly at
				// its target.
				const Chaos::FRigidTransform3 Place = KinematicPlace(Body, Step * Scene.Header.step_seconds);
				Poses.Add(ToPose(Place.GetTranslation(), Chaos::FRotation3(Place.GetRotation())));
			}
			else
			{
				Format::Pose Pose{};
				FMemory::Memcpy(Pose.position, Body.position, sizeof(Pose.position));
				FMemory::Memcpy(Pose.rotation, Body.rotation, sizeof(Pose.rotation));
				Poses.Add(Pose);
			}
		}
	}

private:
	bool AddBody(const Format::Body& Body, const Chaos::FImplicitObjectPtr& Geometry)
	{
		FSingleParticlePhysicsProxy* const Proxy = Body.type == Format::body_fixed
			? FSingleParticlePhysicsProxy::Create(Chaos::FGeometryParticle::CreateParticle())
			: FSingleParticlePhysicsProxy::Create(Chaos::FPBDRigidParticle::CreateParticle());
		Chaos::FRigidBodyHandle_External& Handle = Proxy->GetGameThreadAPI();
		Handle.SetGeometry(Geometry);
		Handle.SetX(ToCentimeters(Body.position));
		Handle.SetR(Chaos::FRotation3(ToQuat(LoadQuat(Body.rotation))));
		if (Body.type == Format::body_kinematic)
		{
			Handle.SetObjectState(Chaos::EObjectStateType::Kinematic);
		}
		else if (Body.type == Format::body_dynamic)
		{
			Handle.SetObjectState(Chaos::EObjectStateType::Dynamic);
			SetMass(Handle, Body);
			Handle.SetInertiaConditioningEnabled(true);
			Handle.SetV(ToCentimeters(Body.velocity));
			Handle.SetW(ToAngular(Body.angular_velocity));
			Handle.SetSleepType(Chaos::ESleepType::NeverSleep);
			Handle.SetCCDEnabled(Options.Ccd == 2 || (Options.Ccd == 1 && (Body.flags & Format::body_no_sweep) == 0));
			Handle.SetMACDEnabled(Options.bMacd);
		}

		const auto& Shapes = Handle.ShapesArray();
		const bool bComplete = Shapes.Num() == static_cast<int32>(Body.shape_count);
		if (bComplete)
		{
			// A shape with an empty filter never collides.
			Chaos::Filter::FCombinedShapeFilterData Filter;
			Filter.SetShapeFilterData(Chaos::Filter::FShapeFilterBuilder::BuildBlockAll());
			for (int32 I = 0; I < Shapes.Num(); ++I)
			{
				const Format::Shape& Source = Scene.Shapes[static_cast<int32>(Body.first_shape) + I];
				Shapes[I]->SetMaterial(Parts.Materials[static_cast<int32>(Source.material)]);
				Shapes[I]->SetSimEnabled(true);
				Shapes[I]->SetCombinedShapeFilterData(Filter);
			}
		}
		Solver->RegisterObject(Proxy);
		Proxies.Add(Proxy);
		return bComplete;
	}

	void AddJoint(const Format::Joint& Source)
	{
		using Chaos::EJointMotionType;
		const bool bHinge = Source.kind == Format::joint_hinge;
		FQuat FrameA = LoadQuat(Source.frame_a);
		double Twist = Source.twist;
		if (bHinge)
		{
			// Chaos's limit is symmetric: A's frame turns to the middle of the range.
			FrameA = FrameA * FQuat(FVector(0, 1, 0), 0.5 * (static_cast<double>(Source.lower) + Source.upper));
			Twist = 0.5 * (static_cast<double>(Source.upper) - Source.lower);
		}
		// In the converted frame the twist axis is Z. Chaos's is X: first the rotation that takes X to Z.
		const FQuat TwistToX(FVector(0, 1, 0), -UE_DOUBLE_HALF_PI);
		const Chaos::FRigidTransform3 PlaceA(ToCentimeters(Source.anchor_a), Chaos::FRotation3(ToQuat(FrameA) * TwistToX));
		const Chaos::FRigidTransform3 PlaceB(
			ToCentimeters(Source.anchor_b), Chaos::FRotation3(ToQuat(LoadQuat(Source.frame_b)) * TwistToX));

		Chaos::FJointConstraint* const Joint = new Chaos::FJointConstraint();
		Joint->SetParticleProxies(
			{Proxies[static_cast<int32>(Source.body_a)], Proxies[static_cast<int32>(Source.body_b)]});
		Joint->SetJointTransforms({PlaceA, PlaceB});
		Joint->SetCollisionEnabled(false);
		Joint->SetLinearMotionTypesX(EJointMotionType::Locked);
		Joint->SetLinearMotionTypesY(EJointMotionType::Locked);
		Joint->SetLinearMotionTypesZ(EJointMotionType::Locked);
		const EJointMotionType Swing = bHinge ? EJointMotionType::Locked : EJointMotionType::Limited;
		Joint->SetAngularMotionTypesX(Twist < 3.1415 ? EJointMotionType::Limited : EJointMotionType::Free);
		Joint->SetAngularMotionTypesY(Swing);
		Joint->SetAngularMotionTypesZ(Swing);
		const double Cone = bHinge ? 0.0 : static_cast<double>(Source.cone);
		Joint->SetAngularLimits(Chaos::FVec3(Twist, Cone, Cone));
		// Unreal's joint settings. In FJointConstraint's own constructor projection is off.
		Joint->SetProjectionEnabled(true);
		Joint->SetProjectionLinearAlpha(1);
		Joint->SetProjectionAngularAlpha(0);
		Joint->SetProjectionLinearTolerance(5);
		Joint->SetProjectionAngularTolerance(FMath::DegreesToRadians(180.0));
		Joint->SetMassConditioningEnabled(true);
		Joint->SetUseLinearSolver(true);
		Joint->SetShockPropagationEnabled(false);
		if (Source.friction_torque > 0 && Options.FrictionSpeed > 0)
		{
			// Friction: in rotation faster than FrictionSpeed the torque is always at its largest value.
			const double Torque = SquareCmPerMeter * Source.friction_torque;
			const double Damping = Torque / Options.FrictionSpeed;
			// Chaos ignores the SLerp drive on a joint with one angular axis locked.
			if (bHinge)
			{
				Joint->SetAngularTwistVelocityDriveEnabled(true);
			}
			else
			{
				Joint->SetAngularSLerpVelocityDriveEnabled(true);
			}
			Joint->SetAngularDriveVelocityTarget(Chaos::FVec3(0, 0, 0));
			Joint->SetAngularDriveDamping(Chaos::FVec3(Damping, Damping, Damping));
			Joint->SetAngularDriveMaxTorque(Chaos::FVec3(Torque, Torque, Torque));
			Joint->SetAngularDriveForceMode(Chaos::EJointForceMode::Force);
		}
		Solver->RegisterObject(Joint);
		Joints.Add(Joint);
	}

	const FSceneTables& Scene;
	const FSharedParts& Parts;
	const FPhysicsOptions& Options;
	Chaos::FPBDRigidsSolver* Solver = nullptr;
	TArray<FSingleParticlePhysicsProxy*> Proxies; // in the order of the scene
	TArray<Chaos::FJointConstraint*> Joints;
};

// If Record is not null the positions of each step are added to it, and the times of that round must not be used.
bool RunRound(const FSceneTables& Scene, const FSharedParts& Parts, const FPhysicsOptions& Options, bool bPaced,
	FRound& Round, TArray<Format::Pose>* Record)
{
	FSceneRun Run(Scene, Parts, Options);
	if (!Run.Init())
	{
		return false;
	}
	const uint32 Steps = Scene.Header.step_count;
	Round.StepNs.Reserve(static_cast<int32>(Steps));
	Round.UpdateNs.Reserve(static_cast<int32>(Steps));
	uint64 NextFrame = NowNs();
	for (uint32 Step = 1; Step <= Steps; ++Step)
	{
		// As in a game: the workers sleep between steps, and waking them counts towards the time.
		while (bPaced && NowNs() < NextFrame)
		{
			FPlatformProcess::YieldThread();
		}
		NextFrame += 1'000'000'000 / 60;
		Run.Advance(Step, Round);
		if (Record != nullptr)
		{
			Run.AppendPoses(Step, *Record);
		}
	}
	Run.AppendPoses(Steps, Round.LastPoses);
	return true;
}

// A scene that does not fall or turns into NaN is fast, but that is not what we want to measure.
bool HasMoved(const FSceneTables& Scene, const TArray<Format::Pose>& Poses)
{
	bool bMoved = false;
	for (int32 I = 0; I < Scene.Bodies.Num(); ++I)
	{
		double Farthest = 0;
		for (int32 Axis = 0; Axis < 3; ++Axis)
		{
			if (!FMath::IsFinite(Poses[I].position[Axis]))
			{
				return false;
			}
			Farthest = FMath::Max(Farthest, FMath::Abs(Poses[I].position[Axis] - Scene.Bodies[I].position[Axis]));
		}
		for (const float Value : Poses[I].rotation)
		{
			if (!FMath::IsFinite(Value))
			{
				return false;
			}
		}
		// The rounding of the unit conversion must not count as motion.
		bMoved = bMoved || (Scene.Bodies[I].type == Format::body_dynamic && Farthest > 1e-6);
	}
	return bMoved;
}

// --- Flow ---

bool SetVariable(const TCHAR* Name, int32 Value)
{
	IConsoleVariable* const Variable = IConsoleManager::Get().FindConsoleVariable(Name);
	if (Variable == nullptr)
	{
		return false;
	}
	Variable->Set(Value);
	return Variable->GetInt() == Value;
}

// False if one is unknown: an engine without it would be measured as if it were on.
bool SetSwitches(const FString& List)
{
	TArray<FString> Parts;
	List.ParseIntoArray(Parts, TEXT("+"));
	for (const FString& Part : Parts)
	{
		FString Name;
		FString Value;
		if (!Part.Split(TEXT("="), &Name, &Value) || !Value.IsNumeric() || !SetVariable(*Name, FCString::Atoi(*Value)))
		{
			return false;
		}
	}
	return true;
}

TArray<uint64> MedianSteps(const TArray<FRound>& Rounds, TArray<uint64> FRound::*Times)
{
	TArray<uint64> Medians;
	for (int32 Step = 0; Step < (Rounds[0].*Times).Num(); ++Step)
	{
		TArray<uint64> Values;
		for (const FRound& Round : Rounds)
		{
			Values.Add((Round.*Times)[Step]);
		}
		Values.Sort();
		Medians.Add(Values[Values.Num() / 2]);
	}
	return Medians;
}

template <class T>
void AppendBytes(TArray64<uint8>& Bytes, const T* Values, int64 Count)
{
	Bytes.Append(reinterpret_cast<const uint8*>(Values), Count * static_cast<int64>(sizeof(T)));
}

bool WriteRecord(const FSceneTables& Scene, const FPhysicsOptions& Options, int32 Threads, const TArray<uint64>& StepNs,
	const TArray<Format::Pose>& Poses)
{
	Format::RecordHeader Header{};
	Header.magic = Format::record_magic;
	Header.version = Format::format_version;
	Header.content_id = Scene.Header.content_id;
	FCStringAnsi::Snprintf(Header.engine, sizeof(Header.engine), "chaos");
	// Short names: the field is 64 bytes.
	FCStringAnsi::Snprintf(Header.settings, sizeof(Header.settings), "it=%d vel=%d proj=%d part=%d ccd=%d macd=%d fric_speed=%g",
		Options.Iterations, Options.Velocity, Options.Projection, Options.Partition, Options.Ccd, Options.bMacd ? 1 : 0,
		static_cast<double>(Options.FrictionSpeed));
	Header.body_count = Scene.Header.body_count;
	Header.step_count = Scene.Header.step_count;
	Header.frame_count = Scene.Header.step_count;
	Header.thread_count = static_cast<uint32>(Threads);
	Header.rounds = static_cast<uint32>(Options.Rounds);
	Header.pace_hz = static_cast<uint32>(Options.Pace);
	TArray<uint32> FrameSteps;
	for (uint32 Step = 1; Step <= Header.step_count; ++Step)
	{
		FrameSteps.Add(Step);
	}
	TArray64<uint8> Bytes;
	AppendBytes(Bytes, &Header, 1);
	AppendBytes(Bytes, StepNs.GetData(), StepNs.Num());
	AppendBytes(Bytes, Poses.GetData(), Poses.Num());
	AppendBytes(Bytes, FrameSteps.GetData(), FrameSteps.Num());
	return FFileHelper::SaveArrayToFile(TArrayView64<const uint8>(Bytes.GetData(), Bytes.Num()), *Options.Out);
}

// Returns null and fills Report if there is no error.
const TCHAR* Measure(const FPhysicsOptions& Options, int32 Threads, FString& Report)
{
	// Before the solver is created.
	if (!SetVariable(TEXT("p.Chaos.Solver.Sleep.Enabled"), 0) ||
		!SetVariable(TEXT("p.Chaos.Solver.PartitionManager.Partitioning"), Options.Partition) || !SetSwitches(Options.Switches))
	{
		return TEXT("console variable cannot be set");
	}
	FSceneTables Scene;
	if (!ReadScene(Options.Scene, Scene))
	{
		return TEXT("scene file cannot be read");
	}
	// The materials too: the solver copies the existing ones when it is created.
	FSharedParts Parts;
	if (!MakeSharedParts(Scene, Parts))
	{
		return TEXT("scene has a geometry this benchmark does not support");
	}

	TArray<FRound> Rounds;
	Rounds.SetNum(Options.Rounds);
	bool bSame = true;
	for (int32 I = 0; I < Options.Rounds; ++I)
	{
		if (!RunRound(Scene, Parts, Options, Options.Pace != 0, Rounds[I], nullptr))
		{
			return TEXT("scene cannot be built");
		}
		if (I == 0 && !HasMoved(Scene, Rounds[0].LastPoses))
		{
			return TEXT("no body moved or a pose is not finite");
		}
		bSame = bSame && FMemory::Memcmp(Rounds[0].LastPoses.GetData(), Rounds[I].LastPoses.GetData(),
							 Rounds[0].LastPoses.Num() * sizeof(Format::Pose)) == 0;
	}
	FRound Unused;
	TArray<Format::Pose> Poses;
	Poses.Reserve(static_cast<int32>(Scene.Header.step_count) * Scene.Bodies.Num());
	if (!RunRound(Scene, Parts, Options, false, Unused, &Poses))
	{
		return TEXT("scene cannot be built");
	}
	bSame = bSame && FMemory::Memcmp(Rounds[0].LastPoses.GetData(), Unused.LastPoses.GetData(),
						 Rounds[0].LastPoses.Num() * sizeof(Format::Pose)) == 0;

	const TArray<uint64> StepNs = MedianSteps(Rounds, &FRound::StepNs);
	if (!WriteRecord(Scene, Options, Threads, StepNs, Poses))
	{
		return TEXT("record cannot be written");
	}
	double UpdateNs = 0;
	for (const uint64 Value : MedianSteps(Rounds, &FRound::UpdateNs))
	{
		UpdateNs += static_cast<double>(Value);
	}
	Report = FString::Printf(
		TEXT("{\"update_ms\":%.6f,\"first_step_ms\":%.6f,\"rounds_identical\":%s,\"workers\":%u,\"shipping\":%s}"),
		UpdateNs / StepNs.Num() * 1e-6, static_cast<double>(StepNs[0]) * 1e-6, bSame ? TEXT("true") : TEXT("false"),
		LowLevelTasks::FScheduler::Get().GetNumWorkers(), UE_BUILD_SHIPPING ? TEXT("true") : TEXT("false"));
	return nullptr;
}

} // namespace

int32 RunPhysicsBench(int32 Threads)
{
	FPhysicsOptions Options;
	const TCHAR* const Line = FCommandLine::Get();
	FParse::Value(Line, TEXT("-scene="), Options.Scene);
	FParse::Value(Line, TEXT("-out="), Options.Out);
	FParse::Value(Line, TEXT("-iterations="), Options.Iterations);
	FParse::Value(Line, TEXT("-velocity="), Options.Velocity);
	FParse::Value(Line, TEXT("-projection="), Options.Projection);
	FParse::Value(Line, TEXT("-partition="), Options.Partition);
	FParse::Value(Line, TEXT("-rounds="), Options.Rounds);
	FParse::Value(Line, TEXT("-switches="), Options.Switches);
	FParse::Value(Line, TEXT("-pace="), Options.Pace);
	FParse::Value(Line, TEXT("-friction_speed="), Options.FrictionSpeed);
	FParse::Value(Line, TEXT("-ccd="), Options.Ccd);
	Options.bMacd = FParse::Param(Line, TEXT("macd"));
	if (Options.Ccd < 0 || Options.Ccd > 2 || Options.Scene.IsEmpty() || Options.Out.IsEmpty() || Options.Iterations < 1 || Options.Velocity < 0 ||
		Options.Projection < 0 || Options.Partition < 0 || Options.Partition > 2 || Options.Rounds < 1 ||
		(Options.Pace != 0 && Options.Pace != 60) || !(Options.FrictionSpeed >= 0))
	{
		return 2;
	}

	FString Report;
	const TCHAR* const Error = Measure(Options, Threads, Report);
	if (Error != nullptr)
	{
		Report = FString::Printf(TEXT("{\"error\":\"%s\"}"), Error);
	}
	const bool bSaved = FFileHelper::SaveStringToFile(
		Report, *(Options.Out + TEXT(".json")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	return Error == nullptr && bSaved ? 0 : 1;
}
