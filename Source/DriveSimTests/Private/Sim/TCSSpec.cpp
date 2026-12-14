#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Data/DSPhysicalMaterial.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 7.4: traction control on the hero car: a wet launch with it on and off, and pulling away with one side on
// ice, where its brake intervention (EDL) does what the open differential cannot. Docs/Physics/13-aids.md.

namespace
{
	using namespace DS;

	constexpr double FrameDt = DS::Test::FTestCar::FrameDt;

	struct FTCSCar : DS::Test::FTestCar
	{
		// Wet asphalt everywhere, or dry with the left half ice.
		explicit FTCSCar(bool bSplitIce)
		{
			UWorld* World = TW->Get();
			auto Surface = [](UStaticMeshComponent* C, FName Id, float Wetness)
			{
				UDSPhysicalMaterial* M = NewObject<UDSPhysicalMaterial>(GetTransientPackage());
				M->SurfaceId = Id;
				M->Wetness = Wetness;
				C->SetPhysMaterialOverride(M);
			};
			if (bSplitIce)
			{
				DS::Test::SpawnGround(World, 400.0, 100.0, 1000.0, 200.0);
				Surface(DS::Test::SpawnGround(World, 400.0, -100.0, 1000.0, 200.0), TEXT("ice"), 0.f);
			}
			else { Surface(DS::Test::SpawnGround(World, 400.0, 0.0, 1000.0, 400.0), TEXT("asphalt"), 1.f); }
			Spawn();
			Sim->bRecordHistory = false;
		}

		FVec3d Forward() const { return State().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }); }
		double Speed() const { return Dot(State().Chassis.LinearVelocity, Forward()); }
		double Heading() const { const FVec3d F = Forward(); return std::atan2(F.Y, F.X); }
	};

	struct FLaunch
	{
		double Seconds = 0.0;   // to the speed, or the time limit
		double Kmh = 0.0;       // at the end
		double MeanSlip = 0.0;  // the driven wheels' true slip over the run after the first half second, (wr - v) / v
		double PeakSlip = 0.0;
		double EDLBar = 0.0;    // the most the brake intervention asked
	};

	// Flat out from rest to ToKmh (or for MaxSeconds), steering to hold the heading.
	FLaunch Launch(bool bSplitIce, uint8 TCSMode, double ToKmh, double MaxSeconds)
	{
		FTCSCar Car(bSplitIce);
		Car.Hold(1.0, [] { FDSVehicleInputs In; In.Brake = 1.0; return In; }());
		FLaunch L;
		double PrevHeading = Car.Heading(), SlipSum = 0.0;
		int32 N = 0;
		while (L.Seconds < MaxSeconds && Car.Speed() < ToKmh / 3.6)
		{
			const double Heading = Car.Heading();
			FDSVehicleInputs In;
			In.Throttle = 1.0;
			In.TCSMode = TCSMode;
			In.Steer = FMath::Clamp(-(4.0 * Heading + 0.5 * (Heading - PrevHeading) / FrameDt), -1.0, 1.0);
			PrevHeading = Heading;
			Car.Hold(FrameDt, In);
			L.Seconds += FrameDt;
			const double V = FMath::Max(Car.Speed(), 3.0);
			for (int w = RL; w <= RR; ++w)
			{
				const FDSWheelState& W = Car.State().Wheels[w];
				const double Slip = (W.Omega * W.RollingRadius - Car.Speed()) / V;
				L.PeakSlip = FMath::Max(L.PeakSlip, L.Seconds > 0.5 ? Slip : 0.0);
				if (L.Seconds > 0.5) { SlipSum += Slip; ++N; }
				L.EDLBar = FMath::Max(L.EDLBar, Car.State().TCS.EDLPressure[w] * 1e-5);
			}
		}
		L.Kmh = Car.Speed() * 3.6;
		L.MeanSlip = SlipSum / FMath::Max(N, 1);
		return L;
	}
}

BEGIN_DEFINE_SPEC(FDSTCSSpec, "DriveSim.Sim.TCS", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSTCSSpec)

void FDSTCSSpec::Define()
{
	It("launches on wet asphalt as quickly with traction control, with a tenth of the wheelspin", [this]()
	{
		const FLaunch On = Launch(false, 1, 60.0, 15.0), Off = Launch(false, 0, 60.0, 15.0);
		AddInfo(FString::Printf(TEXT("wet 0-60 km/h flat out: TCS on %.2f s (slip mean %.2f, peak %.2f, EDL up to %.0f bar); off %.2f s (mean %.2f, peak %.2f)"),
			On.Seconds, On.MeanSlip, On.PeakSlip, On.EDLBar, Off.Seconds, Off.MeanSlip, Off.PeakSlip));
		// The wet tyre gives about its peak force spinning too (the .tir's sliding friction), so holding the slip
		// buys control, not time: Docs/Physics/13-aids.md.
		TestTrue(*FString::Printf(TEXT("on is no slower, within 2 %% (%.2f s against %.2f s)"), On.Seconds, Off.Seconds), On.Seconds < 1.02 * Off.Seconds);
		TestTrue(*FString::Printf(TEXT("off spins the tyres: mean slip over 0.3 (%.2f)"), Off.MeanSlip), Off.MeanSlip > 0.3);
		TestTrue(*FString::Printf(TEXT("on holds the mean slip under a tenth of that, and 0.25 (%.2f)"), On.MeanSlip), On.MeanSlip < 0.25 && On.MeanSlip < 0.1 * Off.MeanSlip);
	});

	It("pulls away with the left wheels on ice: the brake intervention drives the wheel with grip", [this]()
	{
		const FLaunch On = Launch(true, 1, 1000.0, 3.0), Off = Launch(true, 0, 1000.0, 3.0);
		AddInfo(FString::Printf(TEXT("3 s flat out, left on ice, open differential: TCS on %.1f km/h (EDL up to %.0f bar); off %.1f km/h"),
			On.Kmh, On.EDLBar, Off.Kmh));
		TestTrue(*FString::Printf(TEXT("EDL brakes the wheel on ice (%.0f bar)"), On.EDLBar), On.EDLBar > 5.0);
		TestTrue(*FString::Printf(TEXT("and the car pulls away faster: %.1f against %.1f km/h"), On.Kmh, Off.Kmh), On.Kmh > 1.3 * Off.Kmh);
	});
}
