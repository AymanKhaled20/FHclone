#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Sim/Chassis/DSAero.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 6.1 on the hero car: the spoiler's stages on a run up to 230 km/h and back, and the lift unloading the axles
// at speed. Docs/Physics/14-aero.md.

namespace
{
	using namespace DS;

	constexpr double FrameDt = DS::Test::FTestCar::FrameDt;

	struct FAeroCar : DS::Test::FTestCar
	{
		FAeroCar()
		{
			DS::Test::SpawnGround(TW->Get(), 2500.0, 0.0, 6000.0, 400.0);
			Spawn();
			Sim->bRecordHistory = false;
		}
		double Kmh() const { return 3.6 * Dot(State().Chassis.LinearVelocity, State().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 })); }
		double AxleLoad(int Axle) const { return State().Wheels[2 * Axle].Fz + State().Wheels[2 * Axle + 1].Fz; }
		double HoldLine() const
		{
			const FVec3d F = State().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 });
			return FMath::Clamp(-(2.0 * std::atan2(F.Y, F.X) + 0.005 * State().Chassis.CoGPosition.Y), -0.1, 0.1);
		}
	};
}

BEGIN_DEFINE_SPEC(FDSAeroSpec, "DriveSim.Sim.Aero", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSAeroSpec)

void FDSAeroSpec::Define()
{
	It("gives the hero car lift per axle and an active spoiler from the data", [this]()
	{
		const FDSAeroParams& A = GetDefault<ADSVehiclePawn>()->GetSim()->GetParams().Aero;
		AddInfo(FString::Printf(TEXT("Cd*A %.3f m^2; Cl*A %.3f / %.3f m^2; spoiler at %.0f / %.0f km/h; centre %.2f m above the CoG"),
			A.DragArea, A.LiftArea[0], A.LiftArea[1], A.SpoilerSpeed[0] * 3.6, A.SpoilerSpeed[1] * 3.6, A.CentreHeight));
		TestTrue(TEXT("active spoiler"), HasActiveSpoiler(A));
		TestTrue(TEXT("lift on both axles"), A.LiftArea[0] > 0.0 && A.LiftArea[1] > 0.0);
	});

	It("deploys the spoiler at 90 and 170 km/h on the way up, and lifts the axles less with it at speed", [this]()
	{
		FAeroCar Car;
		double Deploy[3] = { -1.0, -1.0, -1.0 };
		Car.Hold(1.0, [] { FDSVehicleInputs B; B.Brake = 1.0; return B; }()); // settled at rest
		int Stage = Car.State().SpoilerStage;
		double Load[2] = { Car.AxleLoad(0), Car.AxleLoad(1) };
		FDSVehicleInputs In;
		for (int i = 0; i < 60 * 40 && Car.Kmh() < 230.0; ++i)
		{
			In.Throttle = 1.0;
			In.Steer = Car.HoldLine();
			Car.Hold(FrameDt, In);
			if (Car.State().SpoilerStage != Stage) { Stage = Car.State().SpoilerStage; Deploy[Stage] = Car.Kmh(); }
		}
		// Steady at 230 km/h for two seconds: the axle loads against the car at rest.
		double Sum[2] = { 0.0, 0.0 }, Lift[2] = { 0.0, 0.0 };
		int N = 0;
		for (int i = 0; i < 120; ++i)
		{
			In.Throttle = FMath::Clamp(0.5 + 0.1 * (230.0 - Car.Kmh()), 0.0, 1.0);
			In.Steer = Car.HoldLine();
			Car.Hold(FrameDt, In);
			for (int a = 0; a < 2; ++a) { Sum[a] += Car.AxleLoad(a); Lift[a] += Car.State().AeroLift[a]; }
			++N;
		}
		AddInfo(FString::Printf(TEXT("spoiler: eco at %.0f km/h, performance at %.0f km/h; at %.0f km/h lift %.0f / %.0f N, axle loads %.0f / %.0f N (at rest %.0f / %.0f N)"),
			Deploy[1], Deploy[2], Car.Kmh(), Lift[0] / N, Lift[1] / N, Sum[0] / N, Sum[1] / N, Load[0], Load[1]));
		TestTrue(TEXT("eco deploys near 90 km/h"), FMath::Abs(Deploy[1] - 90.0) < 3.0);
		TestTrue(TEXT("performance deploys near 170 km/h"), FMath::Abs(Deploy[2] - 170.0) < 3.0);
		TestTrue(TEXT("the front lifts at speed: lighter than at rest"), Sum[0] / N < Load[0] - 0.5 * Lift[0] / N && Lift[0] > 0.0);
		TestTrue(TEXT("with the spoiler up the rear has slight downforce"), Lift[1] / N < 0.0);
		// Back down: the spoiler retracts below 70 km/h.
		In = FDSVehicleInputs();
		In.Brake = 0.3;
		double Retract = -1.0;
		for (int i = 0; i < 60 * 20 && Car.Kmh() > 30.0; ++i)
		{
			In.Steer = Car.HoldLine();
			Car.Hold(FrameDt, In);
			if (Retract < 0.0 && Car.State().SpoilerStage == 0) { Retract = Car.Kmh(); }
		}
		AddInfo(FString::Printf(TEXT("retracted at %.0f km/h"), Retract));
		TestTrue(TEXT("retracts between 60 and 70 km/h"), Retract > 60.0 && Retract < 71.0);
	});
}
