#include "DSTestHelpers.h"

#include "Engine/Engine.h"
#include "Engine/World.h"

namespace DS::Test
{
	FTestWorld::FTestWorld()
	{
		World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("DSTestWorld"));
		FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
		Context.SetCurrentWorld(World);
		World->InitializeActorsForPlay(FURL());
		World->BeginPlay();
	}

	FTestWorld::~FTestWorld()
	{
		if (World)
		{
			GEngine->DestroyWorldContext(World);
			World->DestroyWorld(false);
			World = nullptr;
		}
	}

	int32 FTestWorld::TickFixed(double Seconds, double Dt)
	{
		const int32 Ticks = FMath::CeilToInt32(Seconds / Dt);
		for (int32 i = 0; i < Ticks; ++i)
		{
			World->Tick(LEVELTICK_All, static_cast<float>(Dt));
		}
		return Ticks;
	}

	TUniquePtr<FTestWorld> SpawnTestWorld()
	{
		return MakeUnique<FTestWorld>();
	}
}
