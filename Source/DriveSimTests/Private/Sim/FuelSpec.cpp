#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Sim/Powertrain/DSFuel.h"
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

		// In neutral: in D the PDK creeps while the engine runs, and an empty tank stops it.
		DS::FDSVehicleInputs Neutral;
		Neutral.Gear = 0;
		Sim->SetDriverInputs(Neutral);
		const FAxleLoads Full = Settle(*TW, Sim, 3.0);
		const double FullLitres = Sim->GetFuelLitres();
		Sim->SetFuelLitres(0.0);
		const FAxleLoads Empty = Settle(*TW, Sim, 3.0);
		const double Weight = FullLitres * P.Fuel.DensityKgPerLitre * DS::Units::StandardGravity;
		const double TankShare = (P.Fuel.TankPosition.X - P.Wheels[RL].Hardpoint.X) / (P.Wheels[FL].Hardpoint.X - P.Wheels[RL].Hardpoint.X);
		AddInfo(FString::Printf(TEXT("full %.1f l: front %.0f N, rear %.0f N; empty: front %.0f N, rear %.0f N; fuel weight %.0f N, %.2f of it on the front axle"),
			FullLitres, Full.Front, Full.Rear, Empty.Front, Empty.Rear, Weight, TankShare));

		TestTrue(TEXT("spawns with a full tank (less 3 s of idling)"), FullLitres < P.Fuel.TankLitres && FullLitres > P.Fuel.TankLitres - 0.01);
		TestTrue(TEXT("the level reached the physics thread"), Sim->GetFuelLitres() == 0.0);
		const double Lost = (Full.Front + Full.Rear) - (Empty.Front + Empty.Rear);
		TestTrue(*FString::Printf(TEXT("total load falls by the fuel's weight, within 3 %% (%.0f vs %.0f N)"), Lost, Weight), std::abs(Lost / Weight - 1.0) < 0.03);
		TestTrue(*FString::Printf(TEXT("the front axle takes its lever-rule share, within 5 %% of the fuel weight (%.0f vs %.0f N)"), Full.Front - Empty.Front, TankShare * Weight),
			std::abs((Full.Front - Empty.Front) - TankShare * Weight) < 0.05 * Weight);

		Sim->Refuel(20.0);
		Sim->Refuel(100.0);
		// The edit makes a round trip through the async physics thread, which can take more than a frame or two.
		for (int32 i = 0; i < 30 && Sim->GetFuelLitres() == 0.0; ++i) { TW->Tick(FrameDt); }
		TW->Tick(FrameDt);
		TestTrue(*FString::Printf(TEXT("two pump stops fill to the brim, no further (%.2f l)"), Sim->GetFuelLitres()), std::abs(Sim->GetFuelLitres() - P.Fuel.TankLitres) < 1e-6);
	});

	It("burns fuel as it drives: hard acceleration pulls the range down, a steady 100 km/h costs 6-10 l/100 km", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		DS::Test::SpawnGround(World, 3000.0, 0.0, 8000.0, 400.0); // a long straight
		const FTransform Spawn(FVector(0.0, 0.0, DS::Units::MToCm(DS::Test::FullExtensionHeight(GetDefault<ADSVehiclePawn>()->GetSim()->GetParams()))));
		ADSVehiclePawn* Car = World->SpawnActorDeferred<ADSVehiclePawn>(ADSVehiclePawn::StaticClass(), Spawn);
		Car->bKeyboardDriving = false;
		Car->FinishSpawning(Spawn);
		UDSVehicleSimComponent* Sim = Car->GetSim();
		const FDSVehicleParams& P = Sim->GetParams();
		TestTrue(TEXT("the hero car has an engine and gearbox"), P.HasEngine());
		Settle(*TW, Sim, 1.0);

		auto Drive = [&](double Seconds, double TargetKmh)
		{
			for (int32 i = 0; i < FMath::CeilToInt32(Seconds / FrameDt); ++i)
			{
				const FDSVehicleState& S = Sim->GetState();
				const double Err = TargetKmh / 3.6 - S.Chassis.LinearVelocity.Length();
				FDSVehicleInputs In;
				In.Throttle = TargetKmh > 150.0 ? 1.0 : FMath::Clamp(0.1 + 0.3 * Err, 0.0, 1.0);
				In.Brake = FMath::Clamp(-0.05 * (Err + 1.0), 0.0, 1.0); // brakes back down from a higher speed (hydraulic brakes, 5.4)
				Sim->SetDriverInputs(In);
				TW->Tick(FrameDt);
			}
		};
		const double Range0 = Sim->GetRangeEstimateKm();
		const double L0 = Sim->GetFuelLitres();
		Drive(8.0, 999.0); // flat out
		const double Range1 = Sim->GetRangeEstimateKm();
		const double L1 = Sim->GetFuelLitres();
		const double KmhFlatOut = Sim->GetState().Chassis.LinearVelocity.Length() * 3.6;
		Drive(20.0, 100.0); // brake back to 100 km/h and settle
		const double L2 = Sim->GetFuelLitres();
		FVec3d X2 = Sim->GetState().Chassis.CoGPosition;
		Drive(30.0, 100.0);
		const double L3 = Sim->GetFuelLitres();
		const double Km = (Sim->GetState().Chassis.CoGPosition - X2).Length() * 1e-3;
		const double Per100 = (L2 - L3) / Km * 100.0;
		const FDSVehicleState& S = Sim->GetState();
		AddInfo(FString::Printf(TEXT("flat out 8 s to %.0f km/h: %.3f l, range %.0f -> %.0f km; 100 km/h in gear %d at %.0f rpm: %.2f l/100 km over %.2f km; range now %.0f km"),
			KmhFlatOut, L0 - L1, Range0, Range1, S.Powertrain.Gearbox.Gear, S.Powertrain.Engine.Omega * 60.0 / (2.0 * UE_DOUBLE_PI), Per100, Km, Sim->GetRangeEstimateKm()));

		TestTrue(TEXT("flat out burns fuel (over 0.1 l in 8 s)"), L0 - L1 > 0.1);
		TestTrue(TEXT("and pulls the range down"), Range1 < Range0);
		TestTrue(TEXT("cruises in 7th or 8th"), S.Powertrain.Gearbox.Gear >= 7);
		TestTrue(*FString::Printf(TEXT("steady 100 km/h costs 6-10 l/100 km (%.2f)"), Per100), Per100 > 6.0 && Per100 < 10.0);
	});
}
