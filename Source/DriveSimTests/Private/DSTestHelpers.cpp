#include "DSTestHelpers.h"

#include "Async/TaskGraphInterfaces.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/WorldSettings.h"

namespace DS::Test
{
	FTestWorld::FTestWorld()
	{
		World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("DSTestWorld"));
		FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
		Context.SetCurrentWorld(World);
		World->bShouldSimulatePhysics = true; // CreateWorld leaves it off; vehicle tests need Chaos stepping
		World->InitializeActorsForPlay(FURL());
		World->BeginPlay();
		// Without a game mode nothing starts play, so spawned actors would never BeginPlay or tick.
		if (!World->HasBegunPlay())
		{
			World->GetWorldSettings()->NotifyBeginPlay();
		}
	}

	FTestWorld::~FTestWorld()
	{
		if (World)
		{
			// Actors get EndPlay, so components can release physics-thread callbacks before the scene goes away.
			World->EndPlay(EEndPlayReason::Quit);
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
			Tick(Dt);
		}
		return Ticks;
	}

	void FTestWorld::Tick(double Dt)
	{
		// Tick functions run at most once per GFrameCounter value; the engine loop advances it every frame.
		++GFrameCounter;
		World->Tick(LEVELTICK_All, static_cast<float>(Dt));
		// The engine loop normally pumps game-thread tasks between frames; physics completion is one of them.
		FTaskGraphInterface::Get().ProcessThreadUntilIdle(ENamedThreads::GameThread);
	}

	TUniquePtr<FTestWorld> SpawnTestWorld()
	{
		return MakeUnique<FTestWorld>();
	}
}
