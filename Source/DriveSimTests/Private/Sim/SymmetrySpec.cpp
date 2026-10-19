#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// A healthy car with the wheel straight goes straight: the left tyres mirror the right-side .tir data.

namespace
{
	using namespace DS;

	constexpr double FrameDt = 1.0 / 60.0;

	FVec3d BodyForward(const FDSVehicleState& S) { return S.Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }); }
	double Forward(const FDSVehicleState& S) { return Dot(S.Chassis.LinearVelocity, BodyForward(S)); }
}

BEGIN_DEFINE_SPEC(FDSSymmetrySpec, "DriveSim.Sim.Symmetry", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSSymmetrySpec)

void FDSSymmetrySpec::Define()
{
	It("holds a straight line at 60 km/h with the wheel centred: under 0.5 m drift in 40 s", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get(), 1500.0, 0.0, 4000.0, 600.0);
		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), 0.0);
		Car->GetSim()->bRecordHistory = false;

		FVec3d Start, Dir;
		double MaxDrift = 0.0, Heading = 0.0;
		const int32 Frames = FMath::CeilToInt32(50.0 / FrameDt);
		for (int32 i = 0; i < Frames; ++i)
		{
			const FDSVehicleState& S = Car->GetSim()->GetState();
			if (i == FMath::CeilToInt32(10.0 / FrameDt))
			{
				Start = S.Chassis.Position;
				Dir = BodyForward(S);
			}
			else if (i > FMath::CeilToInt32(10.0 / FrameDt))
			{
				const FVec3d D = S.Chassis.Position - Start;
				const FVec3d Right = Cross({ 0.0, 0.0, 1.0 }, Dir).Normalized();
				const double Drift = Dot(D, Right);
				if (std::abs(Drift) > std::abs(MaxDrift)) { MaxDrift = Drift; }
				Heading = FMath::RadiansToDegrees(std::asin(FMath::Clamp(Dot(Cross(Dir, BodyForward(S)), { 0.0, 0.0, 1.0 }), -1.0, 1.0)));
			}
			FDSVehicleInputs In;
			const double Err = 60.0 / 3.6 - Forward(S);
			In.Throttle = FMath::Clamp(0.08 + 0.15 * Err, 0.0, 1.0);
			In.Brake = FMath::Clamp(-0.1 * Err, 0.0, 1.0);
			Car->GetSim()->SetDriverInputs(In);
			TW->Tick(FrameDt);
		}
		AddInfo(FString::Printf(TEXT("40 s at 60 km/h: max drift %+.2f m (+ right), heading change %+.2f deg"), MaxDrift, Heading));
		TestTrue(TEXT("drift under 0.5 m"), std::abs(MaxDrift) < 0.5);
		TestTrue(TEXT("heading change under 0.5 deg"), std::abs(Heading) < 0.5);
	});
}
