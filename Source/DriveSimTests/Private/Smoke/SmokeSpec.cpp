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

	Describe("ProvingGround map", [this]()
	{
		It("loads with a PlayerStart, the course meshes and the cameras", [this]()
		{
			UWorld* Map = LoadObject<UWorld>(nullptr, TEXT("/Game/DriveSim/Maps/ProvingGround.ProvingGround"));
			if (!TestNotNull(TEXT("ProvingGround map loads"), Map))
			{
				return;
			}
			int32 PlayerStarts = 0;
			TSet<FString> Labels;
			for (const AActor* Actor : Map->PersistentLevel->Actors)
			{
				if (!Actor) { continue; }
				PlayerStarts += Actor->IsA<APlayerStart>() ? 1 : 0;
				Labels.Add(Actor->GetActorLabel());
			}
			TestEqual(TEXT("PlayerStart count"), PlayerStarts, 1);
			for (const TCHAR* Label : { TEXT("Straight"), TEXT("SkidpadDry"), TEXT("SkidpadWet"), TEXT("BumpLane"), TEXT("Oval"),
				TEXT("Hill"), TEXT("JumpRamp"), TEXT("CrashWall"), TEXT("Cam_Overview") })
			{
				TestTrue(*FString::Printf(TEXT("has %s"), Label), Labels.Contains(Label));
			}
			TestTrue(*FString::Printf(TEXT("at least 150 actors (%d)"), Map->PersistentLevel->Actors.Num()), Map->PersistentLevel->Actors.Num() >= 150);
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
