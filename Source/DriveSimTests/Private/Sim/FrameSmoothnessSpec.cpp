#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Camera/CameraComponent.h"
#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// What the player sees under hard acceleration: the body and the camera should move by speed x frame time every
// frame. Physics steps at a fixed 2 ms on its own thread, so a frame holds a varying number of steps; anything that
// shows the raw step count instead of the interpolated pose jumps forward and back by a step's travel, worse with speed.

namespace
{
	struct FMotion
	{
		double WorstBody = 0.0;   // largest |frame velocity - smoothed velocity| / speed, body
		double WorstCamera = 0.0; // same for the camera
		double RmsBody = 0.0, RmsCamera = 0.0;
		double TopKmh = 0.0;
		int32 Frames = 0;
	};
}

BEGIN_DEFINE_SPEC(FDSFrameSmoothnessSpec, "DriveSim.Sim.FrameSmoothness", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSFrameSmoothnessSpec)

void FDSFrameSmoothnessSpec::Define()
{
	It("moves the body and the camera smoothly while accelerating flat out at uneven frame rates", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		DS::Test::SpawnGround(World, 1500.0, 0.0, 4000.0, 400.0);
		const FTransform Spawn(FVector(0.0, 0.0, DS::Units::MToCm(DS::Test::FullExtensionHeight(GetDefault<ADSVehiclePawn>()->GetSim()->GetParams()))));
		ADSVehiclePawn* Car = World->SpawnActorDeferred<ADSVehiclePawn>(ADSVehiclePawn::StaticClass(), Spawn);
		Car->bKeyboardDriving = false;
		Car->FinishSpawning(Spawn);
		UDSVehicleSimComponent* Sim = Car->GetSim();
		UCameraComponent* Camera = Car->FindComponentByClass<UCameraComponent>();
		if (!TestNotNull(TEXT("camera"), Camera)) { return; }
		for (int32 i = 0; i < 60; ++i) { TW->Tick(1.0 / 60.0); }

		// Frame times wander between 50 and 90 fps, as a real game's do.
		FRandomStream Rng(7);
		FMotion M;
		FVector PrevBody = Car->GetVisualRoot()->GetComponentLocation(), PrevCam = Camera->GetComponentLocation();
		double PrevBodyV = -1.0, PrevCamV = -1.0;
		double SumB = 0.0, SumC = 0.0;
		for (int32 f = 0; f < 600; ++f)
		{
			DS::FDSVehicleInputs In;
			In.Throttle = 1.0;
			Sim->SetDriverInputs(In);
			const double Dt = 1.0 / Rng.FRandRange(50.0, 90.0);
			TW->Tick(Dt);
			const FVector Body = Car->GetVisualRoot()->GetComponentLocation(), Cam = Camera->GetComponentLocation();
			const double BodyV = (Body - PrevBody).Size() / Dt * 0.01; // m/s
			const double CamV = (Cam - PrevCam).Size() / Dt * 0.01;
			const double Speed = Sim->GetState().Chassis.LinearVelocity.Length();
			PrevBody = Body;
			PrevCam = Cam;
			if (f > 30 && Speed > 10.0 && PrevBodyV > 0.0)
			{
				// Frame-to-frame change in apparent speed, beyond what the car's real acceleration explains (< 1.2 g).
				const double Allow = 1.2 * 9.81 * Dt;
				const double JumpB = FMath::Max(std::abs(BodyV - PrevBodyV) - Allow, 0.0) / Speed;
				const double JumpC = FMath::Max(std::abs(CamV - PrevCamV) - Allow, 0.0) / Speed;
				M.WorstBody = FMath::Max(M.WorstBody, JumpB);
				M.WorstCamera = FMath::Max(M.WorstCamera, JumpC);
				SumB += JumpB * JumpB;
				SumC += JumpC * JumpC;
				++M.Frames;
				M.TopKmh = Speed * 3.6;
			}
			PrevBodyV = BodyV;
			PrevCamV = CamV;
		}
		M.RmsBody = std::sqrt(SumB / FMath::Max(M.Frames, 1));
		M.RmsCamera = std::sqrt(SumC / FMath::Max(M.Frames, 1));
		AddInfo(FString::Printf(TEXT("%d frames up to %.0f km/h: apparent-speed jumps body worst %.1f %% rms %.1f %%, camera worst %.1f %% rms %.1f %%"),
			M.Frames, M.TopKmh, M.WorstBody * 100.0, M.RmsBody * 100.0, M.WorstCamera * 100.0, M.RmsCamera * 100.0));
		TestTrue(TEXT("the body's apparent speed never jumps by over 3 % between frames"), M.WorstBody < 0.03);
		TestTrue(TEXT("nor the camera's"), M.WorstCamera < 0.03);
	});
}
