#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"

#include "Engine/World.h"
#include "Engine/Level.h"
#include "GameFramework/PlayerStart.h"

BEGIN_DEFINE_SPEC(FDSSmokeSpec, "DriveSim.Smoke",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSSmokeSpec)

void FDSSmokeSpec::Define()
{
	Describe("Sandbox map", [this]()
	{
		It("loads and contains a PlayerStart", [this]()
		{
			UWorld* Sandbox = LoadObject<UWorld>(nullptr, TEXT("/Game/DriveSim/Maps/Sandbox.Sandbox"));
			if (!TestNotNull(TEXT("Sandbox map loads"), Sandbox))
			{
				return;
			}
			int32 PlayerStarts = 0;
			for (const AActor* Actor : Sandbox->PersistentLevel->Actors)
			{
				PlayerStarts += (Actor && Actor->IsA<APlayerStart>()) ? 1 : 0;
			}
			TestEqual(TEXT("PlayerStart count"), PlayerStarts, 1);
		});
	});

	Describe("Test world", [this]()
	{
		It("ticks 120 fixed frames", [this]()
		{
			TUniquePtr<DS::Test::FTestWorld> World = DS::Test::SpawnTestWorld();
			const double Dt = 1.0 / 60.0;
			const int32 Ticks = World->TickFixed(120 * Dt, Dt);
			TestEqual(TEXT("tick count"), Ticks, 120);
			TestTrue(TEXT("world time advanced 2 s"), DS::Test::NearlyEqual(World->Get()->GetTimeSeconds(), 2.0, 1e-3));
		});
	});
}
