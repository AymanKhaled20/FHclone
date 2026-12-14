#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Data/DSPhysicalMaterial.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 7.1: what the aids' ECU believes against the truth: the reference speed through a stop, and the surface's
// friction learnt from the slip. Docs/Physics/13-aids.md.

namespace
{
	using namespace DS;

	constexpr double FrameDt = 1.0 / 60.0;
	constexpr double TestStartX = 600.0; // m: the test surface begins here

	double Forward(const FDSVehicleState& S) { return Dot(S.Chassis.LinearVelocity, S.Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 })); }

	struct FEstimatorRun
	{
		TUniquePtr<DS::Test::FTestWorld> TW;
		ADSVehiclePawn* Car = nullptr;

		explicit FEstimatorRun(FName Surface)
		{
			TW = DS::Test::SpawnTestWorld();
			UWorld* World = TW->Get();
			DS::Test::SpawnGround(World, TestStartX / 2.0 - 250.0, 0.0, TestStartX + 500.0, 200.0);
			UStaticMeshComponent* Test = DS::Test::SpawnGround(World, TestStartX + 1000.0, 0.0, 2000.0, 400.0);
			UDSPhysicalMaterial* M = NewObject<UDSPhysicalMaterial>(GetTransientPackage());
			M->SurfaceId = Surface;
			Test->SetPhysMaterialOverride(M);
			Car = DS::Test::SpawnCar(World, 0.0);
			Car->GetSim()->bRecordHistory = false;
		}

		const FDSVehicleState& State() const { return Car->GetSim()->GetState(); }

		void Tick(const FDSVehicleInputs& In)
		{
			Car->GetSim()->SetDriverInputs(In);
			TW->Tick(FrameDt);
		}

		// Holds Kmh until the whole car is on the test surface.
		bool RunOnto(double Kmh)
		{
			for (double T = 0.0; State().Wheels[RL].ContactPoint.X < TestStartX + 2.0 || State().Wheels[RR].ContactPoint.X < TestStartX + 2.0; T += FrameDt)
			{
				if (T > 60.0) { return false; }
				FDSVehicleInputs In;
				const double Err = Kmh / 3.6 - Forward(State());
				In.Throttle = FMath::Clamp(0.08 + 0.15 * Err, 0.0, 1.0);
				In.Brake = FMath::Clamp(-0.1 * Err, 0.0, 1.0);
				Tick(In);
			}
			return true;
		}
	};

	struct FStopTrace
	{
		double WorstSpeedError = 0.0; // share of the true speed, above 5 m/s
		double MuAfter1s = 0.0;
		bool bLocked = false;
	};

	// Brakes at Pedal from 100 km/h on the surface, without the aids acting, down to 10 km/h.
	FStopTrace Stop(FName Surface, double Pedal)
	{
		FStopTrace R;
		FEstimatorRun Run(Surface);
		if (!Run.RunOnto(100.0)) { R.WorstSpeedError = 1.0; return R; }
		FDSVehicleInputs In;
		In.Brake = Pedal;
		In.bABS = false;
		In.TCSMode = 0;
		double T = 0.0;
		for (int32 i = 0; i < 40 * 60 && Forward(Run.State()) > 10.0 / 3.6; ++i)
		{
			Run.Tick(In);
			T += FrameDt;
			const double V = Forward(Run.State());
			if (V > 5.0) { R.WorstSpeedError = FMath::Max(R.WorstSpeedError, FMath::Abs(Run.State().Estimate.RefSpeed - V) / V); }
			if (R.MuAfter1s == 0.0 && T >= 1.0) { R.MuAfter1s = Run.State().Estimate.Mu; }
			for (const FDSWheelState& W : Run.State().Wheels) { R.bLocked = R.bLocked || W.bLocked; }
		}
		return R;
	}
}

BEGIN_DEFINE_SPEC(FDSEstimatorSpec, "DriveSim.Sim.Estimator", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSEstimatorSpec)

void FDSEstimatorSpec::Define()
{
	It("tracks the car's speed through a firm stop on dry asphalt from its sensors alone, within 3 %", [this]()
	{
		const FStopTrace Firm = Stop(TEXT("asphalt"), 0.3);
		AddInfo(FString::Printf(TEXT("0.3 pedal: worst reference-speed error %.2f %%, %s"), 100.0 * Firm.WorstSpeedError, Firm.bLocked ? TEXT("locked") : TEXT("rolling")));
		TestTrue(*FString::Printf(TEXT("within 3 %% (%.2f %%)"), 100.0 * Firm.WorstSpeedError), Firm.WorstSpeedError < 0.03);
		// Every wheel locked leaves only the accelerometer, which the nose-dive tips into reading gravity: the
		// reference drifts low, as a real ECU's does. ABS never lets all four stay locked, so this is a record only.
		const FStopTrace Locked = Stop(TEXT("asphalt"), 1.0);
		AddInfo(FString::Printf(TEXT("full pedal, wheels locked: worst error %.1f %% (above 5 m/s)"), 100.0 * Locked.WorstSpeedError));
	});

	It("learns the surface's friction within a second of braking: ice against asphalt", [this]()
	{
		const FStopTrace Dry = Stop(TEXT("asphalt"), 1.0);
		const FStopTrace Ice = Stop(TEXT("ice"), 1.0);
		AddInfo(FString::Printf(TEXT("friction estimate 1 s into a locked stop: asphalt %.2f, ice %.2f"), Dry.MuAfter1s, Ice.MuAfter1s));
		TestTrue(*FString::Printf(TEXT("asphalt over 0.7 (%.2f)"), Dry.MuAfter1s), Dry.MuAfter1s > 0.7);
		TestTrue(*FString::Printf(TEXT("ice under 0.25 (%.2f)"), Ice.MuAfter1s), Ice.MuAfter1s < 0.25);
	});
}
