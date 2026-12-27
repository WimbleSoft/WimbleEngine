#pragma once

#include "Mass/EntityElementTypes.h"
#include "GameFramework/Actor.h"

#include "crowd_model.h"

#include "BenchTypes.generated.h"

// Alanlar samples/crowd/components.h ile aynı boyuttadır: iki ECS aynı veriyi dolaşır.

USTRUCT()
struct FBenchAgentId : public FMassFragment
{
	GENERATED_BODY()
	uint32 Value = 0;
};

USTRUCT()
struct FBenchPosition : public FMassFragment
{
	GENERATED_BODY()
	float X = 0;
	float Z = 0;
};

USTRUCT()
struct FBenchVelocity : public FMassFragment
{
	GENERATED_BODY()
	float X = 0;
	float Z = 0;
};

USTRUCT()
struct FBenchGoal : public FMassFragment
{
	GENERATED_BODY()
	float X = 0;
	float Z = 0;
};

USTRUCT()
struct FBenchGoalCount : public FMassFragment
{
	GENERATED_BODY()
	uint32 Value = 0;
};

USTRUCT()
struct FBenchPreferredSpeed : public FMassFragment
{
	GENERATED_BODY()
	float Value = 0;
};

USTRUCT()
struct FBenchTransform : public FMassFragment
{
	GENERATED_BODY()
	float Values[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
};

// Unreal'ın alışılmış yolu: ajan başına bir actor ve bir Tick. Simülasyonun x ve z'si, Unreal'ın X ve Y'sidir.
UCLASS()
class ACrowdAgent : public AActor
{
	GENERATED_BODY()

public:
	ACrowdAgent();
	void Setup(const crowd_bench::Grid& InGrid, uint32 InAgent, float InSide);
	virtual void Tick(float DeltaSeconds) override;
	crowd_bench::Vec2 GroundPosition() const;

	crowd_bench::Vec2 Goal{};
	uint32 GoalCount = 0;

private:
	const crowd_bench::Grid* Grid = nullptr;
	crowd_bench::Vec2 Velocity{};
	float PreferredSpeed = 0;
	float Side = 0;
	uint32 Agent = 0;
};

// Hafif döngünün actor karşılığı: konum += hız * dt.
UCLASS()
class AMovingActor : public AActor
{
	GENERATED_BODY()

public:
	AMovingActor();
	virtual void Tick(float DeltaSeconds) override;

	FVector Velocity = FVector::ZeroVector;
};
