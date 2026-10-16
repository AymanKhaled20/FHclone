#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Testing/DSTestDriver.h"
#include "Vehicle/DSVehiclePawn.h"

#include <algorithm>

namespace
{
	using namespace DS::Robot;

	// Runs one manoeuvre file on flat ground with the default car and returns the robot's result.
	FResult RunRobot(const FManoeuvre& M, FString& OutTrace)
	{
		// Ground covering the path, the start and the bounds, plus a margin for run-off.
		double MinX = M.Start.X, MaxX = M.Start.X, MinY = M.Start.Y, MaxY = M.Start.Y;
		const double L = M.Path.Length();
		for (double S = 0.0; S <= L; S += 5.0)
		{
			const FVec2 P = M.Path.PointAt(S);
			MinX = std::min(MinX, P.X); MaxX = std::max(MaxX, P.X);
			MinY = std::min(MinY, P.Y); MaxY = std::max(MaxY, P.Y);
		}
		const double Margin = 150.0;
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get(), 0.5 * (MinX + MaxX), 0.5 * (MinY + MaxY), MaxX - MinX + 2.0 * Margin, MaxY - MinY + 2.0 * Margin);

		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), 0.0);
		Car->GetSim()->bRecordHistory = false;
		UDSTestDriver* Driver = NewObject<UDSTestDriver>(Car, TEXT("Robot"));
		Driver->bShowStatus = false;
		Driver->RegisterComponent();

		TW->TickFixed(0.2, 1.0 / 60.0); // let the sim create its state
		Driver->Start(M, true);
		const double Limit = M.MaxDuration + 5.0;
		int32 Frame = 0;
		for (double T = 0.0; T < Limit && Driver->GetRunner() && !Driver->GetRunner()->GetResult().bDone; T += 1.0 / 60.0, ++Frame)
		{
			TW->Tick(1.0 / 60.0);
			if (Frame % 30 == 0 && Driver->GetRunner())
			{
				// Lateral error every 0.5 s, for diagnosing a failed run.
				const DS::FDSVehicleInputs& In = Car->GetSim()->GetState().Inputs;
				OutTrace += FString::Printf(TEXT(" %.1f:%+.2f/%+.3f/%.2f/%.0f"), T, Driver->GetRunner()->LastLateral(), In.Steer, In.Throttle,
					Driver->GetRunner()->GetResult().MaxSpeedKmh);
			}
		}
		FResult R = Driver->GetRunner() ? Driver->GetRunner()->GetResult() : FResult();
		if (!R.bDone) { R.Failure = "the run did not finish"; }
		return R;
	}
}

BEGIN_DEFINE_SPEC(FDSRobotSpec, "DriveSim.Sim.Robot", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSRobotSpec)

void FDSRobotSpec::Define()
{
	It("finds the manoeuvre files", [this]()
	{
		TestTrue(*FString::Printf(TEXT("at least 10 manoeuvres in %s"), *UDSTestDriver::ManoeuvreDir()), UDSTestDriver::ListManoeuvres().Num() >= 10);
	});

	for (const FString& Name : UDSTestDriver::ListManoeuvres())
	{
		It(FString::Printf(TEXT("drives %s within its limits"), *Name), [this, Name]()
		{
			FManoeuvre M;
			FString Err;
			if (!TestTrue(*FString::Printf(TEXT("load %s: %s"), *Name, *Err), UDSTestDriver::LoadManoeuvre(Name, M, Err))) { return; }
			FString Trace;
			const FResult R = RunRobot(M, Trace);
			AddInfo(FString::Printf(TEXT("%s: %.1f s, %.0f m, top %.0f km/h, max lateral %.2f m, RMS %.3f m (%d samples)"),
				*Name, R.Duration, R.Progress, R.MaxSpeedKmh, R.MaxLateral, R.RmsLateral, R.MeasuredSamples));
			if (!R.bPassed) { AddInfo(TEXT("trace (s: lateral m / steer / throttle / top km/h):") + Trace); }
			TestTrue(*FString::Printf(TEXT("%s passed%s%hs"), *Name, R.bPassed ? TEXT("") : TEXT(": "), R.Failure.c_str()), R.bDone && R.bPassed);
			if (M.MaxRmsLateralError >= 0.0)
			{
				TestTrue(TEXT("measured some samples"), R.MeasuredSamples > 100);
			}
		});
	}
}
