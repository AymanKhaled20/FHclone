#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 4.2: the fuel's weight sits at the tank (front axle) and changes with the level; the pump API reaches the
// physics thread.

namespace
{
	using namespace DS;

	constexpr double FrameDt = 1.0 / 60.0;

	struct FAxleLoads
	{
		double Front = 0.0; // N
		double Rear = 0.0;
	};

	FAxleLoads Settle(DS::Test::FTestWorld& TW, UDSVehicleSimComponent* Sim, double Seconds)
	{
		for (int32 i = 0; i < FMath::CeilToInt32(Seconds / FrameDt); ++i) { TW.Tick(FrameDt); }
		// Average over the last half second, so suspension ringing cancels.
		FAxleLoads L;
		const int32 N = 30;
		for (int32 i = 0; i < N; ++i)
		{
			TW.Tick(FrameDt);
			const FDSVehicleState& S = Sim->GetState();
			L.Front += (S.Wheels[FL].Fz + S.Wheels[FR].Fz) / N;
			L.Rear += (S.Wheels[RL].Fz + S.Wheels[RR].Fz) / N;
		}
		return L;
	}
}

BEGIN_DEFINE_SPEC(FDSFuelSpec, "DriveSim.Sim.Fuel", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSFuelSpec)

void FDSFuelSpec::Define()
{
	It("carries the fuel at the tank: emptying it lightens the front axle by its weight", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		DS::Test::SpawnGround(World);
		const FTransform Spawn(FVector(0.0, 0.0, DS::Units::MToCm(DS::Test::FullExtensionHeight(GetDefault<ADSVehiclePawn>()->GetSim()->GetParams()))));
		ADSVehiclePawn* Car = World->SpawnActorDeferred<ADSVehiclePawn>(ADSVehiclePawn::StaticClass(), Spawn);
		Car->bKeyboardDriving = false;
		Car->FinishSpawning(Spawn);
		UDSVehicleSimComponent* Sim = Car->GetSim();
		const FDSVehicleParams& P = Sim->GetParams();

		const FAxleLoads Full = Settle(*TW, Sim, 3.0);
		const double FullLitres = Sim->GetFuelLitres();
		Sim->SetFuelLitres(0.0);
		const FAxleLoads Empty = Settle(*TW, Sim, 3.0);
		const double Weight = FullLitres * P.Fuel.DensityKgPerLitre * DS::Units::StandardGravity;
		const double TankShare = (P.Fuel.TankPosition.X - P.Wheels[RL].Hardpoint.X) / (P.Wheels[FL].Hardpoint.X - P.Wheels[RL].Hardpoint.X);
		AddInfo(FString::Printf(TEXT("full %.1f l: front %.0f N, rear %.0f N; empty: front %.0f N, rear %.0f N; fuel weight %.0f N, %.2f of it on the front axle"),
			FullLitres, Full.Front, Full.Rear, Empty.Front, Empty.Rear, Weight, TankShare));

		TestTrue(TEXT("spawns with a full tank"), std::abs(FullLitres - P.Fuel.TankLitres) < 1e-6);
		TestTrue(TEXT("the level reached the physics thread"), Sim->GetFuelLitres() == 0.0);
		const double Lost = (Full.Front + Full.Rear) - (Empty.Front + Empty.Rear);
		TestTrue(*FString::Printf(TEXT("total load falls by the fuel's weight, within 3 %% (%.0f vs %.0f N)"), Lost, Weight), std::abs(Lost / Weight - 1.0) < 0.03);
		TestTrue(*FString::Printf(TEXT("the front axle takes its lever-rule share, within 5 %% of the fuel weight (%.0f vs %.0f N)"), Full.Front - Empty.Front, TankShare * Weight),
			std::abs((Full.Front - Empty.Front) - TankShare * Weight) < 0.05 * Weight);

		Sim->Refuel(20.0);
		Sim->Refuel(100.0);
		TW->Tick(FrameDt);
		TW->Tick(FrameDt);
		TestTrue(*FString::Printf(TEXT("two pump stops fill to the brim, no further (%.2f l)"), Sim->GetFuelLitres()), std::abs(Sim->GetFuelLitres() - P.Fuel.TankLitres) < 1e-6);
	});
}
