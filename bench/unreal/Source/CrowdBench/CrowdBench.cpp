#include "BenchTypes.h"
#include "PhysicsBench.h"

#include "Async/Fundamental/Scheduler.h"
#include "Async/ParallelFor.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformAffinity.h"
#include "HAL/PlatformMemory.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "MassEntityManager.h"
#include "MassEntityQuery.h"
#include "MassEntitySubsystem.h"
#include "MassExecutionContext.h"
#include "Misc/CommandLine.h"
#include "Misc/CoreDelegates.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Modules/ModuleManager.h"

#include <emmintrin.h>

// The Unreal versions of the crowd and of the light loop. Times are written raw, run.ps1 makes the summary.
//   -bench=crowd -variant=actors|mass|flat   -bench=light -variant=actors|mass
//   -agents=N -threads=T -out=<json> -state=<bin>
//   -chunk=<KB, 0 for the engine's default> -balance: balanced ParallelFor
//   -batchticks: tick.AllowBatchedTicks -pace=60: steps 1/60 second apart
// -bench=physics: PhysicsBench.h

namespace
{

using crowd_bench::Vec2;

constexpr int32 WarmupSteps = 60;
constexpr int32 MeasuredSteps = 300;

struct FOptions
{
	FString Bench;
	FString Variant;
	FString Out;
	FString State;
	int32 Agents = 0;
	int32 Threads = 1;
	int32 ChunkKb = 0;
	bool bBalance = false;
	bool bPaced = false;

	bool IsParallel() const { return Threads > 1; }
};

struct FStateRecord
{
	float X;
	float Z;
	float GoalX;
	float GoalZ;
	uint32 GoalCount;
};
static_assert(sizeof(FStateRecord) == 20);

struct FResult
{
	TArray<double> StepNs;
	TArray<double> BaselineNs;
	double EmptyWorldNs = 0;
	int32 EntitiesPerChunk = 0;
	uint64 BytesBefore = 0;
	uint64 BytesAfter = 0;
};

double NowNs()
{
	return FPlatformTime::ToSeconds64(FPlatformTime::Cycles64()) * 1e9;
}

uint64 PrivateBytes()
{
	return FPlatformMemory::GetStats().UsedVirtual;
}

double Median(TArray<double> Values)
{
	Values.Sort();
	return (Values[(Values.Num() - 1) / 2] + Values[Values.Num() / 2]) / 2;
}

template <class F>
void Run(bool bParallel, int32 Count, const F& Body, EParallelForFlags Flags = EParallelForFlags::None)
{
	if (bParallel && Count > 1)
	{
		ParallelFor(Count, Body, Flags);
		return;
	}
	for (int32 Index = 0; Index < Count; ++Index)
	{
		Body(Index);
	}
}

// --- Crowd ---

// The shared core of the Mass and flat array versions, the same split of work as samples/crowd/simulation.cpp: first
// all velocities, then all positions.
template <class P, class V, class G, class S>
void Steer(const crowd_bench::Grid& Grid, int32 Count, const P* Positions, const G* Goals, const S* Speeds, V* Velocities)
{
	for (int32 I = 0; I < Count; ++I)
	{
		const Vec2 Velocity = crowd_bench::steered(Grid, {Positions[I].X, Positions[I].Z}, {Goals[I].X, Goals[I].Z},
			Speeds[I].Value, {Velocities[I].X, Velocities[I].Z});
		Velocities[I].X = Velocity.x;
		Velocities[I].Z = Velocity.z;
	}
}

void Move(float Side, int32 Count, const FBenchAgentId* Ids, const FBenchVelocity* Velocities, FBenchPosition* Positions,
	FBenchGoal* Goals, FBenchGoalCount* GoalCounts, FBenchTransform* Transforms)
{
	for (int32 I = 0; I < Count; ++I)
	{
		const Vec2 Velocity{Velocities[I].X, Velocities[I].Z};
		const Vec2 Position = crowd_bench::moved({Positions[I].X, Positions[I].Z}, Velocity, Side);
		Positions[I].X = Position.x;
		Positions[I].Z = Position.z;
		if (crowd_bench::reached(Position, {Goals[I].X, Goals[I].Z}))
		{
			const uint32 Reached = GoalCounts[I].Value + 1;
			const Vec2 Goal = crowd_bench::goal_of(Ids[I].Value, Reached, Side);
			GoalCounts[I].Value = Reached;
			Goals[I].X = Goal.x;
			Goals[I].Z = Goal.z;
		}
		float* const M = Transforms[I].Values;
		const float Speed = crowd_bench::length(Velocity);
		if (Speed >= crowd_bench::min_turning_speed)
		{
			const float ForwardX = Velocity.x / Speed;
			const float ForwardZ = Velocity.z / Speed;
			const float Rows[12] = {ForwardZ, 0, ForwardX, Position.x, 0, 1, 0, 0, -ForwardX, 0, ForwardZ, Position.z};
			FMemory::Memcpy(M, Rows, sizeof(Rows));
		}
		else
		{
			M[3] = Position.x;
			M[11] = Position.z;
		}
	}
}

// A part of the grid, one or more position arrays in agent number order.
struct FSpan
{
	const FBenchPosition* Positions;
	int32 Count;
};

class FGridBuilder
{
public:
	void Init(uint32 Agents, float Side, TArray<FSpan> InSpans)
	{
		static_assert(sizeof(FBenchPosition) == sizeof(Vec2));
		Spans = MoveTemp(InSpans);
		// A part has at least 720 agents (four chunks of wimble) and there are at most 64 parts.
		const int32 PerSpan = FMath::Max(1, Spans[0].Count);
		SpansPerPart = FMath::Max(FMath::DivideAndRoundUp(720, PerSpan),
			FMath::DivideAndRoundUp<int32>(Spans.Num(), crowd_bench::Grid::max_parts));
		PartCount = FMath::DivideAndRoundUp(Spans.Num(), SpansPerPart);
		Buffers.SetNum(PartCount);
		Grid.init(Agents, Side, FMath::Max(PartCount, 2));
	}

	void Build(bool bParallel)
	{
		if (PartCount == 1)
		{
			// The shared grid was set up with two parts, the second is empty.
			Grid.count(1, nullptr, 0);
		}
		// A part can contain several arrays, while the shared grid takes a single array: the positions are gathered per part.
		Run(bParallel, PartCount, [this](int32 Part) {
			const FSpan Span = Gather(Part);
			Grid.count(Part, reinterpret_cast<const Vec2*>(Span.Positions), Span.Count);
		});
		Grid.place();
		Run(bParallel, PartCount, [this](int32 Part) {
			const FSpan Span = Gathered(Part);
			Grid.scatter(Part, reinterpret_cast<const Vec2*>(Span.Positions), Span.Count);
		});
		Run(bParallel, Grid.band_count(), [this](int32 Band) { Grid.sort_band(Band); });
	}

	crowd_bench::Grid Grid;

private:
	FSpan Gather(int32 Part)
	{
		if (SpansPerPart == 1)
		{
			return Spans[Part];
		}
		TArray<FBenchPosition>& Buffer = Buffers[Part];
		Buffer.Reset();
		const int32 End = FMath::Min((Part + 1) * SpansPerPart, Spans.Num());
		for (int32 I = Part * SpansPerPart; I < End; ++I)
		{
			Buffer.Append(Spans[I].Positions, Spans[I].Count);
		}
		return {Buffer.GetData(), Buffer.Num()};
	}
	FSpan Gathered(int32 Part) const
	{
		return SpansPerPart == 1 ? Spans[Part] : FSpan{Buffers[Part].GetData(), Buffers[Part].Num()};
	}

	TArray<FSpan> Spans;
	TArray<TArray<FBenchPosition>> Buffers;
	int32 SpansPerPart = 1;
	int32 PartCount = 1;
};

template <class FStep, class FWrite>
void Measure(const FOptions& Options, FResult& Result, const FStep& Step, const FWrite& WriteState)
{
	for (int32 I = 0; I < WarmupSteps; ++I)
	{
		Step();
	}
	Result.BytesAfter = PrivateBytes();
	TArray<FStateRecord> Records;
	Records.SetNumZeroed(Options.Agents);
	WriteState(Records);
	if (!Options.State.IsEmpty())
	{
		FFileHelper::SaveArrayToFile(
			TArrayView64<const uint8>(reinterpret_cast<const uint8*>(Records.GetData()), Records.Num() * sizeof(FStateRecord)),
			*Options.State);
	}
	Result.StepNs.Reserve(MeasuredSteps);
	double NextFrame = NowNs();
	for (int32 I = 0; I < MeasuredSteps; ++I)
	{
		// As in a game: the workers sleep between steps, and waking them counts towards the time.
		while (Options.bPaced && NowNs() < NextFrame)
		{
			FPlatformProcess::YieldThread();
		}
		NextFrame += 1e9 / 60;
		const double Start = NowNs();
		Step();
		Result.StepNs.Add(NowNs() - Start);
	}
}

FMassEntityManager& EntityManagerOf(UWorld& World)
{
	return World.GetSubsystem<UMassEntitySubsystem>()->GetMutableEntityManager();
}

FMassArchetypeCreationParams ArchetypeParams(const FOptions& Options)
{
	FMassArchetypeCreationParams Params;
	Params.ChunkMemorySize = Options.ChunkKb * 1024;
	return Params;
}

template <class F>
void ForEachChunk(const FOptions& Options, FMassEntityManager& Manager, FMassEntityQuery& Query, const F& Function)
{
	FMassExecutionContext Context = Manager.CreateExecutionContext(crowd_bench::time_step);
	if (Options.IsParallel())
	{
		Query.ParallelForEachEntityChunk(Context, Function,
			Options.bBalance ? FMassEntityQuery::EParallelExecutionFlags::AutoBalance : FMassEntityQuery::EParallelExecutionFlags::Default);
	}
	else
	{
		Query.ForEachEntityChunk(Context, Function);
	}
}

void RunCrowdMass(const FOptions& Options, UWorld& World, FResult& Result)
{
	FMassEntityManager& Manager = EntityManagerOf(World);
	const float Side = crowd_bench::side_of(Options.Agents);
	const UScriptStruct* const Types[] = {FBenchAgentId::StaticStruct(), FBenchPosition::StaticStruct(),
		FBenchVelocity::StaticStruct(), FBenchGoal::StaticStruct(), FBenchGoalCount::StaticStruct(),
		FBenchPreferredSpeed::StaticStruct(), FBenchTransform::StaticStruct()};
	const FMassArchetypeHandle Archetype = Manager.CreateArchetype(Types, ArchetypeParams(Options));
	TArray<FMassEntityHandle> Entities;
	Manager.BatchCreateEntities(Archetype, Options.Agents, Entities);
	Entities.Empty(); // Keep it out of the memory measurement.

	TArray<FSpan> Spans;
	FMassEntityQuery Setup(Manager.AsShared());
	Setup.AddRequirement<FBenchAgentId>(EMassFragmentAccess::ReadWrite);
	Setup.AddRequirement<FBenchPosition>(EMassFragmentAccess::ReadWrite);
	Setup.AddRequirement<FBenchGoal>(EMassFragmentAccess::ReadWrite);
	Setup.AddRequirement<FBenchPreferredSpeed>(EMassFragmentAccess::ReadWrite);
	FMassExecutionContext SetupContext = Manager.CreateExecutionContext(0);
	uint32 Next = 0;
	Setup.ForEachEntityChunk(SetupContext, [&](FMassExecutionContext& Chunk) {
		const TArrayView<FBenchAgentId> Ids = Chunk.GetMutableFragmentView<FBenchAgentId>();
		const TArrayView<FBenchPosition> Positions = Chunk.GetMutableFragmentView<FBenchPosition>();
		const TArrayView<FBenchGoal> Goals = Chunk.GetMutableFragmentView<FBenchGoal>();
		const TArrayView<FBenchPreferredSpeed> Speeds = Chunk.GetMutableFragmentView<FBenchPreferredSpeed>();
		for (int32 I = 0; I < Chunk.GetNumEntities(); ++I, ++Next)
		{
			const Vec2 Start = crowd_bench::start_of(Next, Side);
			const Vec2 Goal = crowd_bench::goal_of(Next, 0, Side);
			Ids[I].Value = Next;
			Positions[I].X = Start.x;
			Positions[I].Z = Start.z;
			Goals[I].X = Goal.x;
			Goals[I].Z = Goal.z;
			Speeds[I].Value = crowd_bench::preferred_speed_of(Next);
		}
		Spans.Add({Positions.GetData(), Chunk.GetNumEntities()});
	});
	Result.EntitiesPerChunk = Spans[0].Count;

	FGridBuilder Builder;
	Builder.Init(Options.Agents, Side, Spans);

	FMassEntityQuery Steered(Manager.AsShared());
	Steered.AddRequirement<FBenchPosition>(EMassFragmentAccess::ReadOnly);
	Steered.AddRequirement<FBenchGoal>(EMassFragmentAccess::ReadOnly);
	Steered.AddRequirement<FBenchPreferredSpeed>(EMassFragmentAccess::ReadOnly);
	Steered.AddRequirement<FBenchVelocity>(EMassFragmentAccess::ReadWrite);
	Steered.SetParallelCommandBufferEnabled(false);

	FMassEntityQuery Moved(Manager.AsShared());
	Moved.AddRequirement<FBenchAgentId>(EMassFragmentAccess::ReadOnly);
	Moved.AddRequirement<FBenchVelocity>(EMassFragmentAccess::ReadOnly);
	Moved.AddRequirement<FBenchPosition>(EMassFragmentAccess::ReadWrite);
	Moved.AddRequirement<FBenchGoal>(EMassFragmentAccess::ReadWrite);
	Moved.AddRequirement<FBenchGoalCount>(EMassFragmentAccess::ReadWrite);
	Moved.AddRequirement<FBenchTransform>(EMassFragmentAccess::ReadWrite);
	Moved.SetParallelCommandBufferEnabled(false);

	const auto Step = [&] {
		Builder.Build(Options.IsParallel());
		ForEachChunk(Options, Manager, Steered, [&Builder](FMassExecutionContext& Chunk) {
			Steer(Builder.Grid, Chunk.GetNumEntities(), Chunk.GetFragmentView<FBenchPosition>().GetData(),
				Chunk.GetFragmentView<FBenchGoal>().GetData(), Chunk.GetFragmentView<FBenchPreferredSpeed>().GetData(),
				Chunk.GetMutableFragmentView<FBenchVelocity>().GetData());
		});
		ForEachChunk(Options, Manager, Moved, [Side](FMassExecutionContext& Chunk) {
			Move(Side, Chunk.GetNumEntities(), Chunk.GetFragmentView<FBenchAgentId>().GetData(),
				Chunk.GetFragmentView<FBenchVelocity>().GetData(), Chunk.GetMutableFragmentView<FBenchPosition>().GetData(),
				Chunk.GetMutableFragmentView<FBenchGoal>().GetData(), Chunk.GetMutableFragmentView<FBenchGoalCount>().GetData(),
				Chunk.GetMutableFragmentView<FBenchTransform>().GetData());
		});
	};
	FMassEntityQuery Read(Manager.AsShared());
	Read.AddRequirement<FBenchAgentId>(EMassFragmentAccess::ReadOnly);
	Read.AddRequirement<FBenchPosition>(EMassFragmentAccess::ReadOnly);
	Read.AddRequirement<FBenchGoal>(EMassFragmentAccess::ReadOnly);
	Read.AddRequirement<FBenchGoalCount>(EMassFragmentAccess::ReadOnly);
	Measure(Options, Result, Step, [&](TArray<FStateRecord>& Records) {
		FMassExecutionContext Context = Manager.CreateExecutionContext(0);
		Read.ForEachEntityChunk(Context, [&Records](FMassExecutionContext& Chunk) {
			for (int32 I = 0; I < Chunk.GetNumEntities(); ++I)
			{
				const FBenchPosition& Position = Chunk.GetFragmentView<FBenchPosition>()[I];
				const FBenchGoal& Goal = Chunk.GetFragmentView<FBenchGoal>()[I];
				Records[Chunk.GetFragmentView<FBenchAgentId>()[I].Value] =
					{Position.X, Position.Z, Goal.X, Goal.Z, Chunk.GetFragmentView<FBenchGoalCount>()[I].Value};
			}
		});
	});
}

// Flat arrays and Unreal's ParallelFor: separates the compiler difference from the share of Mass.
void RunCrowdFlat(const FOptions& Options, FResult& Result)
{
	constexpr int32 Block = 256;
	const float Side = crowd_bench::side_of(Options.Agents);
	TArray<FBenchAgentId> Ids;
	TArray<FBenchPosition> Positions;
	TArray<FBenchVelocity> Velocities;
	TArray<FBenchGoal> Goals;
	TArray<FBenchGoalCount> GoalCounts;
	TArray<FBenchPreferredSpeed> Speeds;
	TArray<FBenchTransform> Transforms;
	Ids.SetNum(Options.Agents);
	Positions.SetNum(Options.Agents);
	Velocities.SetNum(Options.Agents);
	Goals.SetNum(Options.Agents);
	GoalCounts.SetNum(Options.Agents);
	Speeds.SetNum(Options.Agents);
	Transforms.SetNum(Options.Agents);
	for (int32 I = 0; I < Options.Agents; ++I)
	{
		const Vec2 Start = crowd_bench::start_of(I, Side);
		const Vec2 Goal = crowd_bench::goal_of(I, 0, Side);
		Ids[I].Value = I;
		Positions[I].X = Start.x;
		Positions[I].Z = Start.z;
		Goals[I].X = Goal.x;
		Goals[I].Z = Goal.z;
		Speeds[I].Value = crowd_bench::preferred_speed_of(I);
	}
	const int32 PartAgents = FMath::Max(1024, FMath::DivideAndRoundUp<int32>(Options.Agents, crowd_bench::Grid::max_parts));
	TArray<FSpan> Spans;
	for (int32 Begin = 0; Begin < Options.Agents; Begin += PartAgents)
	{
		Spans.Add({&Positions[Begin], FMath::Min(PartAgents, Options.Agents - Begin)});
	}
	FGridBuilder Builder;
	Builder.Init(Options.Agents, Side, Spans);
	const int32 Blocks = FMath::DivideAndRoundUp(Options.Agents, Block);
	const EParallelForFlags Flags = Options.bBalance ? EParallelForFlags::Unbalanced : EParallelForFlags::None;
	const auto Step = [&] {
		Builder.Build(Options.IsParallel());
		Run(Options.IsParallel(), Blocks, [&](int32 Index) {
			const int32 B = Index * Block;
			Steer(Builder.Grid, FMath::Min(Block, Options.Agents - B), &Positions[B], &Goals[B], &Speeds[B], &Velocities[B]);
		}, Flags);
		Run(Options.IsParallel(), Blocks, [&](int32 Index) {
			const int32 B = Index * Block;
			Move(Side, FMath::Min(Block, Options.Agents - B), &Ids[B], &Velocities[B], &Positions[B], &Goals[B], &GoalCounts[B], &Transforms[B]);
		}, Flags);
	};
	Measure(Options, Result, Step, [&](TArray<FStateRecord>& Records) {
		for (int32 I = 0; I < Options.Agents; ++I)
		{
			Records[I] = {Positions[I].X, Positions[I].Z, Goals[I].X, Goals[I].Z, GoalCounts[I].Value};
		}
	});
}

// --- Actors ---

void TickWorld(UWorld& World)
{
	++GFrameCounter;
	World.Tick(LEVELTICK_All, crowd_bench::time_step);
}

// The Tick of a world without actors, the actor times include this too.
double MeasureEmptyWorld(UWorld& World)
{
	TArray<double> Samples;
	for (int32 I = 0; I < WarmupSteps + MeasuredSteps; ++I)
	{
		const double Start = NowNs();
		TickWorld(World);
		if (I >= WarmupSteps)
		{
			Samples.Add(NowNs() - Start);
		}
	}
	return Median(MoveTemp(Samples));
}

template <class T>
T* SpawnAt(UWorld& World, const FVector& Location)
{
	FActorSpawnParameters Parameters;
	Parameters.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	return World.SpawnActor<T>(T::StaticClass(), FTransform(Location), Parameters);
}

void RunCrowdActors(const FOptions& Options, UWorld& World, FResult& Result)
{
	const float Side = crowd_bench::side_of(Options.Agents);
	crowd_bench::Grid Grid;
	Grid.init(Options.Agents, Side, 1);
	TArray<Vec2> Positions;
	Positions.SetNum(Options.Agents);
	TArray<ACrowdAgent*> Agents;
	Agents.Reserve(Options.Agents);
	for (int32 I = 0; I < Options.Agents; ++I)
	{
		const Vec2 Start = crowd_bench::start_of(I, Side);
		ACrowdAgent* const Agent = SpawnAt<ACrowdAgent>(World, FVector(Start.x, Start.z, 0));
		Agent->Setup(Grid, I, Side);
		Agents.Add(Agent);
	}
	const auto Step = [&] {
		for (int32 I = 0; I < Options.Agents; ++I)
		{
			Positions[I] = Agents[I]->GroundPosition();
		}
		Grid.build(Positions.GetData());
		TickWorld(World);
	};
	Measure(Options, Result, Step, [&](TArray<FStateRecord>& Records) {
		for (int32 I = 0; I < Options.Agents; ++I)
		{
			const Vec2 Position = Agents[I]->GroundPosition();
			Records[I] = {Position.x, Position.z, Agents[I]->Goal.x, Agents[I]->Goal.z, Agents[I]->GoalCount};
		}
	});
}

// --- Light loop, the same kernel and the same measurement as bench/ecs_bench.cpp ---

using FKernel = void (*)(float* Positions, const float* Velocities, int32 Count, float Dt);

void Integrate(float* Positions, const float* Velocities, int32 Count, float Dt)
{
	const __m128 Scale = _mm_set1_ps(Dt);
	int32 I = 0;
	for (; I + 4 <= Count; I += 4)
	{
		float* const Target = Positions + 2 * I;
		const float* const Source = Velocities + 2 * I;
		const __m128 Low = _mm_add_ps(_mm_loadu_ps(Target), _mm_mul_ps(_mm_loadu_ps(Source), Scale));
		const __m128 High = _mm_add_ps(_mm_loadu_ps(Target + 4), _mm_mul_ps(_mm_loadu_ps(Source + 4), Scale));
		_mm_storeu_ps(Target, Low);
		_mm_storeu_ps(Target + 4, High);
	}
	for (; I < Count; ++I)
	{
		Positions[2 * I] += Velocities[2 * I] * Dt;
		Positions[2 * I + 1] += Velocities[2 * I + 1] * Dt;
	}
}

FKernel volatile GKernel = Integrate;

void RunLightMass(const FOptions& Options, UWorld& World, FResult& Result)
{
	FMassEntityManager& Manager = EntityManagerOf(World);
	const UScriptStruct* const Types[] = {FBenchPosition::StaticStruct(), FBenchVelocity::StaticStruct()};
	const FMassArchetypeHandle Archetype = Manager.CreateArchetype(Types, ArchetypeParams(Options));
	TArray<FMassEntityHandle> Entities;
	Manager.BatchCreateEntities(Archetype, Options.Agents, Entities);

	FMassEntityQuery Query(Manager.AsShared());
	Query.AddRequirement<FBenchPosition>(EMassFragmentAccess::ReadWrite);
	Query.AddRequirement<FBenchVelocity>(EMassFragmentAccess::ReadOnly);
	Query.SetParallelCommandBufferEnabled(false);
	FMassEntityQuery Setup(Manager.AsShared());
	Setup.AddRequirement<FBenchVelocity>(EMassFragmentAccess::ReadWrite);
	FMassExecutionContext SetupContext = Manager.CreateExecutionContext(0);
	Setup.ForEachEntityChunk(SetupContext, [&Result](FMassExecutionContext& Chunk) {
		Result.EntitiesPerChunk = FMath::Max(Result.EntitiesPerChunk, Chunk.GetNumEntities());
		for (FBenchVelocity& Velocity : Chunk.GetMutableFragmentView<FBenchVelocity>())
		{
			Velocity.X = 1;
			Velocity.Z = 2;
		}
	});

	TArray<float, TAlignedHeapAllocator<64>> Positions;
	TArray<float, TAlignedHeapAllocator<64>> Velocities;
	Positions.SetNumZeroed(2 * Options.Agents);
	Velocities.Init(1.0f, 2 * Options.Agents);
	const int32 Parts = Options.IsParallel() ? FMath::DivideAndRoundUp(Options.Agents, Result.EntitiesPerChunk) : 1;
	const int32 PartAgents = Options.IsParallel() ? Result.EntitiesPerChunk : Options.Agents;

	const auto RunMass = [&] {
		const FKernel Kernel = GKernel;
		ForEachChunk(Options, Manager, Query, [Kernel](FMassExecutionContext& Chunk) {
			Kernel(&Chunk.GetMutableFragmentView<FBenchPosition>().GetData()->X, &Chunk.GetFragmentView<FBenchVelocity>().GetData()->X,
				Chunk.GetNumEntities(), crowd_bench::time_step);
		});
	};
	const auto RunBaseline = [&] {
		const FKernel Kernel = GKernel;
		Run(Options.IsParallel(), Parts, [&, Kernel](int32 Part) {
			const int32 Begin = Part * PartAgents;
			Kernel(Positions.GetData() + 2 * Begin, Velocities.GetData() + 2 * Begin,
				FMath::Min(PartAgents, Options.Agents - Begin), crowd_bench::time_step);
		}, Options.bBalance ? EParallelForFlags::Unbalanced : EParallelForFlags::None);
	};
	const auto Time = [](int32 Repeats, const auto& Body) {
		Body();
		const double Start = NowNs();
		for (int32 I = 0; I < Repeats; ++I)
		{
			Body();
		}
		return (NowNs() - Start) / Repeats;
	};
	const int32 Repeats = FMath::Max(1, static_cast<int32>(5e5 / FMath::Max(Time(10, RunBaseline), 1.0)));
	for (int32 Sample = 0; Sample < 10 + MeasuredSteps; ++Sample)
	{
		double Mass = 0;
		double Baseline = 0;
		if (Sample % 2 == 0)
		{
			Mass = Time(Repeats, RunMass);
			Baseline = Time(Repeats, RunBaseline);
		}
		else
		{
			Baseline = Time(Repeats, RunBaseline);
			Mass = Time(Repeats, RunMass);
		}
		if (Sample >= 10)
		{
			Result.StepNs.Add(Mass);
			Result.BaselineNs.Add(Baseline);
		}
	}
}

void RunLightActors(const FOptions& Options, UWorld& World, FResult& Result)
{
	for (int32 I = 0; I < Options.Agents; ++I)
	{
		SpawnAt<AMovingActor>(World, FVector(I % 1000, 0, 0))->Velocity = FVector(1, 2, 0);
	}
	Measure(Options, Result, [&World] { TickWorld(World); }, [](TArray<FStateRecord>&) {});
}

// --- Flow ---

// One thread per physical core like wimble: 1 and 8 threads in the first L3 group, 16 threads in both. With 32 the
// engine's own choice stays, 30 workers and the game thread. A process mask is not enough, Unreal gives its workers its
// own mask.
void PlaceThreads(int32 Threads, uint64 Mask)
{
	FPlatformProcess::SetThreadAffinityMask(Mask);
	if (Threads > 1)
	{
		LowLevelTasks::FScheduler::Get().RestartWorkers(2, Threads - 3, FThread::NonForkable,
			FPlatformAffinity::GetTaskThreadPriority(), FPlatformAffinity::GetTaskBPThreadPriority(), Mask, Mask);
	}
}

FString Join(const TArray<double>& Values)
{
	return FString::JoinBy(Values, TEXT(","), [](double Value) { return FString::Printf(TEXT("%.1f"), Value); });
}

int32 RunBench()
{
	FOptions Options;
	const TCHAR* const Line = FCommandLine::Get();
	FParse::Value(Line, TEXT("-bench="), Options.Bench);
	FParse::Value(Line, TEXT("-variant="), Options.Variant);
	FParse::Value(Line, TEXT("-out="), Options.Out);
	FParse::Value(Line, TEXT("-state="), Options.State);
	FParse::Value(Line, TEXT("-agents="), Options.Agents);
	FParse::Value(Line, TEXT("-threads="), Options.Threads);
	FParse::Value(Line, TEXT("-chunk="), Options.ChunkKb);
	Options.bBalance = FParse::Param(Line, TEXT("balance"));
	Options.bPaced = FCString::Stristr(Line, TEXT("-pace=60")) != nullptr;
	UWorld* const World = GWorld;
	if (Options.Agents <= 0 || Options.Out.IsEmpty() || World == nullptr || !World->HasBegunPlay())
	{
		return 2;
	}

	if (Options.Threads <= 16)
	{
		PlaceThreads(Options.Threads, Options.Threads <= 8 ? 0x5555 : 0x55555555);
	}
	if (FParse::Param(Line, TEXT("batchticks")))
	{
		IConsoleManager::Get().FindConsoleVariable(TEXT("tick.AllowBatchedTicks"))->Set(1);
	}

	FResult Result;
	const bool bActors = Options.Variant == TEXT("actors");
	if (bActors)
	{
		Result.EmptyWorldNs = MeasureEmptyWorld(*World);
	}
	Result.BytesBefore = PrivateBytes();
	const FString Name = Options.Bench + TEXT("_") + Options.Variant;
	if (Name == TEXT("crowd_actors")) { RunCrowdActors(Options, *World, Result); }
	else if (Name == TEXT("crowd_mass")) { RunCrowdMass(Options, *World, Result); }
	else if (Name == TEXT("crowd_flat")) { RunCrowdFlat(Options, Result); }
	else if (Name == TEXT("light_actors")) { RunLightActors(Options, *World, Result); }
	else if (Name == TEXT("light_mass")) { RunLightMass(Options, *World, Result); }
	else { return 3; }

	const FString Json = FString::Printf(
		TEXT("{\"bench\":\"%s\",\"variant\":\"%s\",\"agents\":%d,\"threads\":%d,\"chunk_kb\":%d,\"balance\":%s,")
		TEXT("\"workers\":%u,\"shipping\":%s,\"compiler\":%d,\"entities_per_chunk\":%d,\"empty_world_ns\":%.1f,")
		TEXT("\"bytes_before\":%llu,\"bytes_after\":%llu,\"step_ns\":[%s],\"baseline_ns\":[%s]}"),
		*Options.Bench, *Options.Variant, Options.Agents, Options.Threads, Options.ChunkKb,
		Options.bBalance ? TEXT("true") : TEXT("false"), LowLevelTasks::FScheduler::Get().GetNumWorkers(),
		UE_BUILD_SHIPPING ? TEXT("true") : TEXT("false"), _MSC_FULL_VER, Result.EntitiesPerChunk, Result.EmptyWorldNs,
		Result.BytesBefore, Result.BytesAfter, *Join(Result.StepNs), *Join(Result.BaselineNs));
	return FFileHelper::SaveStringToFile(Json, *Options.Out, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM) ? 0 : 4;
}

int32 RunPhysics()
{
	int32 Threads = 0;
	FParse::Value(FCommandLine::Get(), TEXT("-threads="), Threads);
	// The game thread, two foreground workers and at least one background worker.
	if (Threads < 4 || Threads > 16)
	{
		return 2;
	}
	// The first cores of the first L3 group: the core count does not exceed the thread count, wimble is run the same way.
	// With more than 8 threads both threads of each core.
	PlaceThreads(Threads, Threads > 8 ? (1ull << Threads) - 1 : 0x5555ull & ((1ull << (2 * Threads)) - 1));
	return RunPhysicsBench(Threads);
}

class FCrowdBenchModule : public FDefaultGameModuleImpl
{
public:
	virtual void StartupModule() override
	{
		// The editor and the cook load the module too, the measurement starts only on request.
		FString Bench;
		if (!GIsEditor && !IsRunningCommandlet() && FParse::Value(FCommandLine::Get(), TEXT("-bench="), Bench))
		{
			FCoreDelegates::OnFEngineLoopInitComplete.AddLambda([bPhysics = Bench == TEXT("physics")] {
				// Shutdown deletes the actors one by one, which takes long with 100,000: the output is written, the process ends
				// directly.
				FPlatformMisc::RequestExitWithStatus(true, static_cast<uint8>(bPhysics ? RunPhysics() : RunBench()));
			});
		}
	}
};

} // namespace

IMPLEMENT_PRIMARY_GAME_MODULE(FCrowdBenchModule, CrowdBench, "CrowdBench");
