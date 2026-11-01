#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "Sim/DSUnits.h"
#include "Vehicle/DSVehiclePawn.h"

// Phase 3.3 in the world: the hero car on the transient tyre at and near standstill (Plans/PhasePlans/Phase-03).

namespace
{
	constexpr double StepsPerSecond = 500.0;

	double Forward(const DS::FDSVehicleState& S, const DS::FVec3d& V) { return DS::Dot(V, S.Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 })); }

	ADSVehiclePawn* SpawnCarAt(UWorld* World, const FVector& LocationCm, const FRotator& Rotation)
	{
		ADSVehiclePawn* Car = World->SpawnActor<ADSVehiclePawn>(LocationCm, Rotation);
		Car->bKeyboardDriving = false;
		Car->GetSim()->bRecordHistory = true;
		return Car;
	}

	// Runs the car with inputs from Fn(state) for Seconds at 60 fps.
	template <typename F>
	void Drive(DS::Test::FTestWorld& TW, ADSVehiclePawn* Car, double Seconds, F&& Fn)
	{
		const double FrameDt = 1.0 / 60.0;
		const int32 Frames = FMath::CeilToInt32(Seconds / FrameDt);
		for (int32 i = 0; i < Frames; ++i)
		{
			Car->GetSim()->SetDriverInputs(Fn(Car->GetSim()->GetState()));
			TW.Tick(FrameDt);
		}
	}
}

BEGIN_DEFINE_SPEC(FDSTyreTransientSpec, "DriveSim.Sim.TyreTransient", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSTyreTransientSpec)

void FDSTyreTransientSpec::Define()
{
	It("holds on a 20 % grade with the handbrake on: drift under 1 cm per minute", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		const double Grade = 0.20;
		const double Theta = FMath::Atan(Grade);

		// 1 m thick slab pitched nose-up about its centre at z = -0.5 m; its top face crosses x = 0 at Z0.
		AStaticMeshActor* Ground = World->SpawnActor<AStaticMeshActor>(FVector(0.0, 0.0, -50.0), FRotator(FMath::RadiansToDegrees(Theta), 0.0, 0.0));
		UStaticMeshComponent* Mesh = Ground->GetStaticMeshComponent();
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube")));
		Mesh->SetWorldScale3D(FVector(400.0, 400.0, 1.0));
		Mesh->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
		const double Z0 = 0.5 / FMath::Cos(Theta) - 0.5;

		const FVector Normal(-FMath::Sin(Theta), 0.0, FMath::Cos(Theta));
		const double Height = DS::Test::FullExtensionHeight(GetDefault<ADSVehiclePawn>()->GetSim()->GetParams()) + 0.05;
		const FVector Spawn = DS::Units::MToCm(1.0) * (FVector(0.0, 0.0, Z0) + Normal * Height);
		ADSVehiclePawn* Car = SpawnCarAt(World, Spawn, FRotator(FMath::RadiansToDegrees(Theta), 0.0, 0.0));

		DS::FDSVehicleInputs Park;
		Park.Handbrake = 1.0;
		Drive(*TW, Car, 66.0, [&](const DS::FDSVehicleState&) { return Park; });

		const TArray<DS::FDSVehicleState>& H = Car->GetSim()->GetHistory();
		const int64 SettleStep = static_cast<int64>(5.0 * StepsPerSecond);
		const DS::FDSVehicleState* Start = H.FindByPredicate([&](const DS::FDSVehicleState& S) { return S.StepIndex >= SettleStep; });
		const int64 LastStep = H.Num() > 0 ? H.Last().StepIndex : -1;
		if (!TestTrue(*FString::Printf(TEXT("ran a minute past the 5 s settle (%d states, last step %lld)"), H.Num(), LastStep),
			Start != nullptr && LastStep >= SettleStep + 60 * 500 - 10)) { return; }

		double MaxSpeed = 0.0;
		for (const DS::FDSVehicleState& S : H)
		{
			if (S.StepIndex >= SettleStep) { MaxSpeed = FMath::Max(MaxSpeed, S.Chassis.LinearVelocity.Length()); }
		}
		const double Minutes = (H.Last().SimTime - Start->SimTime) / 60.0;
		const double Drift = (H.Last().Chassis.Position - Start->Chassis.Position).Length() / Minutes;
		// The road slope the tyres stand on, from the contact normals (the body squats a little further on its springs).
		double Slope = 0.0;
		for (const DS::FDSWheelState& W : H.Last().Wheels) { Slope += FMath::RadiansToDegrees(FMath::Acos(W.ContactNormal.Z)) / DS::NumWheels; }
		AddInfo(FString::Printf(TEXT("road slope %.2f deg, drift %.3f mm/min, max speed after settle %.2e m/s"), Slope, Drift * 1e3, MaxSpeed));
		TestTrue(*FString::Printf(TEXT("the tyres stand on the 11.3 deg slope (%.2f deg)"), Slope), FMath::Abs(Slope - FMath::RadiansToDegrees(Theta)) < 0.2);
		TestTrue(*FString::Printf(TEXT("drift %.3f mm/min < 10 mm/min"), Drift * 1e3), Drift < 0.01);
		TestTrue(*FString::Printf(TEXT("no oscillation once settled (max speed %.2e m/s < 2 mm/s)"), MaxSpeed), MaxSpeed < 0.002);
	});

	It("pulls away from rest at 5 % throttle without a jerk over 0.5 g", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get());
		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), 0.0);
		Drive(*TW, Car, 2.0, [](const DS::FDSVehicleState&) { return DS::FDSVehicleInputs(); });
		const int64 LaunchStep = Car->GetSim()->GetState().StepIndex;
		DS::FDSVehicleInputs In;
		In.Throttle = 0.05;
		Drive(*TW, Car, 5.0, [&](const DS::FDSVehicleState&) { return In; });

		double MaxAccel = 0.0;
		const TArray<DS::FDSVehicleState>& H = Car->GetSim()->GetHistory();
		for (const DS::FDSVehicleState& S : H)
		{
			if (S.StepIndex > LaunchStep + 1) { MaxAccel = FMath::Max(MaxAccel, FMath::Abs(Forward(S, S.ChassisAcceleration))); }
		}
		const double Speed = Forward(H.Last(), H.Last().Chassis.LinearVelocity);
		AddInfo(FString::Printf(TEXT("speed after 5 s %.2f m/s, peak longitudinal acceleration %.3f g"), Speed, MaxAccel / 9.81));
		TestTrue(*FString::Printf(TEXT("moves off (%.2f m/s)"), Speed), Speed > 0.5);
		TestTrue(*FString::Printf(TEXT("peak acceleration %.3f g < 0.5 g"), MaxAccel / 9.81), MaxAccel < 0.5 * 9.81);
	});

	It("creeps at 0.5 m/s without stick-slip chatter", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get());
		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), 0.0);
		Drive(*TW, Car, 2.0, [](const DS::FDSVehicleState&) { return DS::FDSVehicleInputs(); });

		// A gentle speed controller on throttle and brake, like a driver parking. The PDK creeps faster than this,
		// so the brake holds it back.
		const double Target = 0.5;
		Drive(*TW, Car, 20.0, [&](const DS::FDSVehicleState& S)
		{
			const double Err = Target - Forward(S, S.Chassis.LinearVelocity);
			DS::FDSVehicleInputs In;
			In.Throttle = FMath::Clamp(0.02 + 0.2 * Err, 0.0, 1.0);
			In.Brake = FMath::Clamp(-2.0 * Err, 0.0, 1.0);
			return In;
		});

		const TArray<DS::FDSVehicleState>& H = Car->GetSim()->GetHistory();
		const double From = H.Last().SimTime - 10.0;
		double MinV = 1e9, MaxV = -1e9, MaxAccel = 0.0;
		int32 LockedSteps = 0;
		for (const DS::FDSVehicleState& S : H)
		{
			if (S.SimTime < From) { continue; }
			const double V = Forward(S, S.Chassis.LinearVelocity);
			MinV = FMath::Min(MinV, V);
			MaxV = FMath::Max(MaxV, V);
			MaxAccel = FMath::Max(MaxAccel, FMath::Abs(Forward(S, S.ChassisAcceleration)));
			for (const DS::FDSWheelState& W : S.Wheels) { LockedSteps += W.bLocked ? 1 : 0; }
		}
		AddInfo(FString::Printf(TEXT("last 10 s: speed %.3f .. %.3f m/s, peak |a| %.3f m/s^2, locked wheel-steps %d"), MinV, MaxV, MaxAccel, LockedSteps));
		TestTrue(*FString::Printf(TEXT("holds 0.5 m/s within 0.1 (%.3f .. %.3f)"), MinV, MaxV), MinV > Target - 0.1 && MaxV < Target + 0.1);
		TestTrue(*FString::Printf(TEXT("smooth: peak |a| %.3f m/s^2 < 0.5"), MaxAccel), MaxAccel < 0.5);
		TestEqual(TEXT("no wheel ever sticks"), LockedSteps, 0);
	});
}
