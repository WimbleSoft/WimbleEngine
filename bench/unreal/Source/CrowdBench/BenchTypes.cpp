#include "BenchTypes.h"

#include "Components/SceneComponent.h"

ACrowdAgent::ACrowdAgent()
{
	PrimaryActorTick.bCanEverTick = true;
	RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
}

void ACrowdAgent::Setup(const crowd_bench::Grid& InGrid, uint32 InAgent, float InSide)
{
	Grid = &InGrid;
	Agent = InAgent;
	Side = InSide;
	PreferredSpeed = crowd_bench::preferred_speed_of(InAgent);
	Goal = crowd_bench::goal_of(InAgent, 0, InSide);
}

crowd_bench::Vec2 ACrowdAgent::GroundPosition() const
{
	const FVector Location = GetActorLocation();
	return {static_cast<float>(Location.X), static_cast<float>(Location.Y)};
}

void ACrowdAgent::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	const crowd_bench::Vec2 Position = GroundPosition();
	Velocity = crowd_bench::steered(*Grid, Position, Goal, PreferredSpeed, Velocity);
	const crowd_bench::Vec2 Next = crowd_bench::moved(Position, Velocity, Side);
	if (crowd_bench::reached(Next, Goal))
	{
		++GoalCount;
		Goal = crowd_bench::goal_of(Agent, GoalCount, Side);
	}

	const FVector Location(Next.x, Next.z, 0);
	const float Speed = crowd_bench::length(Velocity);
	if (Speed >= crowd_bench::min_turning_speed)
	{
		// The orientation from half the angle around Z: no trigonometry needed.
		const double Cos = Velocity.x / Speed;
		const double HalfCos = FMath::Sqrt(FMath::Max(0.0, (1 + Cos) / 2));
		const double HalfSin = FMath::Sqrt(FMath::Max(0.0, (1 - Cos) / 2));
		SetActorLocationAndRotation(Location, FQuat(0, 0, Velocity.z < 0 ? -HalfSin : HalfSin, HalfCos));
	}
	else
	{
		SetActorLocation(Location);
	}
}

AMovingActor::AMovingActor()
{
	PrimaryActorTick.bCanEverTick = true;
	RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
}

void AMovingActor::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	SetActorLocation(GetActorLocation() + Velocity * DeltaSeconds);
}
