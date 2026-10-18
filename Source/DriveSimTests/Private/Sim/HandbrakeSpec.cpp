#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// The handbrake at speed: a pull locks the rear wheels at once, the way a hydraulic drift handbrake does.

namespace
{
	using namespace DS;

	constexpr double FrameDt = 1.0 / 60.0;

	FVec3d BodyForward(const FDSVehicleState& S) { return S.Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }); }
	double Forward(const FDSVehicleState& S) { return Dot(S.Chassis.LinearVelocity, BodyForward(S)); }
	double YawRate(const FDSVehicleState& S) { return Dot(S.Chassis.AngularVelocity, S.Chassis.Rotation.Rotate({ 0.0, 0.0, 1.0 })); }

	template <typename F>
	void Drive(DS::Test::FTestWorld& TW, ADSVehiclePawn* Car, double Seconds, F&& Fn)
	{
		const int32 Frames = FMath::CeilToInt32(Seconds / FrameDt);
		for (int32 i = 0; i < Frames; ++i)
		{
			Car->GetSim()->SetDriverInputs(Fn(Car->GetSim()->GetState()));
			TW.Tick(FrameDt);
		}
	}

	FDSVehicleInputs HoldSpeed(const FDSVehicleState& S, double Target)
	{
		const double Err = Target - Forward(S);
		FDSVehicleInputs In;
		In.Throttle = FMath::Clamp(0.08 + 0.15 * Err, 0.0, 1.0);
		In.Brake = FMath::Clamp(-0.1 * Err, 0.0, 1.0);
		return In;
	}

	struct FPullRun
	{
		double LockTime = -1.0;     // s after the pull until both rear wheels turn at under 10 % of road speed
		double SpinTime = -1.0;     // s until the heading has turned 30 degrees
		FString Trace;              // every 0.1 s: t / km/h / rear wheel speed share / yaw deg/s
	};

	// 100 km/h, then lift and pull the handbrake with the wheel at Steer.
	FPullRun PullAt100(double Steer)
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get(), 1500.0, 0.0, 4000.0, 600.0);
		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), 0.0);
		Car->GetSim()->bRecordHistory = false;
		Drive(*TW, Car, 14.0, [](const FDSVehicleState& S) { return HoldSpeed(S, 100.0 / 3.6); });

		FPullRun R;
		const FVec3d Fwd0 = BodyForward(Car->GetSim()->GetState());
		double T = 0.0, NextTrace = 0.0;
		Drive(*TW, Car, 4.0, [&](const FDSVehicleState& S)
		{
			const double V = std::max(Forward(S), 0.1);
			const double Share = 0.5 * (S.Wheels[RL].Omega * S.Wheels[RL].RollingRadius + S.Wheels[RR].Omega * S.Wheels[RR].RollingRadius) / V;
			const double Heading = std::acos(FMath::Clamp(Dot(BodyForward(S), Fwd0), -1.0, 1.0));
			if (R.LockTime < 0.0 && Share < 0.1) { R.LockTime = T; }
			if (R.SpinTime < 0.0 && Heading > FMath::DegreesToRadians(30.0)) { R.SpinTime = T; }
			if (T >= NextTrace)
			{
				R.Trace += FString::Printf(TEXT(" %.1f/%.0f/%.2f/%.0f"), T, V * 3.6, Share, FMath::RadiansToDegrees(YawRate(S)));
				NextTrace += 0.1;
			}
			T += FrameDt;
			FDSVehicleInputs In;
			In.Handbrake = 1.0;
			In.Steer = Steer;
			return In;
		});
		return R;
	}
}

BEGIN_DEFINE_SPEC(FDSHandbrakeSpec, "DriveSim.Sim.Handbrake", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSHandbrakeSpec)

void FDSHandbrakeSpec::Define()
{
	It("locks the rear wheels within 0.3 s of a pull at 100 km/h", [this]()
	{
		const FPullRun Straight = PullAt100(0.0);
		AddInfo(FString::Printf(TEXT("straight: rears locked after %.2f s, 30 deg turned after %.2f s;%s"), Straight.LockTime, Straight.SpinTime, *Straight.Trace));
		TestTrue(TEXT("rear wheels lock within 0.3 s"), Straight.LockTime >= 0.0 && Straight.LockTime <= 0.3);
	});

	It("rotates the car promptly with a little steer, as a handbrake turn does", [this]()
	{
		const FPullRun Turn = PullAt100(0.1);
		AddInfo(FString::Printf(TEXT("steer 0.1: rears locked after %.2f s, 30 deg turned after %.2f s;%s"), Turn.LockTime, Turn.SpinTime, *Turn.Trace));
		TestTrue(TEXT("rear wheels lock within 0.3 s"), Turn.LockTime >= 0.0 && Turn.LockTime <= 0.3);
		TestTrue(TEXT("the car has turned 30 degrees within 1.5 s"), Turn.SpinTime >= 0.0 && Turn.SpinTime <= 1.5);
	});
}
