#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

// Phase 4.3 in the car: flooring it from a light cruise, the push builds as the turbo spools, and lifting blows off.
// The gear is held on the paddles (4.4) so the PDK's kick-down does not hide the lag.

BEGIN_DEFINE_SPEC(FDSTurboSpec, "DriveSim.Sim.Turbo", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSTurboSpec)

void FDSTurboSpec::Define()
{
	It("pulls harder as the boost builds after a full-throttle step, and blows off on the lift", [this]()
	{
		constexpr double FrameDt = 1.0 / 60.0;
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		DS::Test::SpawnGround(World, 3000.0, 0.0, 8000.0, 400.0);
		const FTransform Spawn(FVector(0.0, 0.0, DS::Units::MToCm(DS::Test::FullExtensionHeight(GetDefault<ADSVehiclePawn>()->GetSim()->GetParams()))));
		ADSVehiclePawn* Car = World->SpawnActorDeferred<ADSVehiclePawn>(ADSVehiclePawn::StaticClass(), Spawn);
		Car->bKeyboardDriving = false;
		Car->FinishSpawning(Spawn);
		UDSVehicleSimComponent* Sim = Car->GetSim();
		Sim->bRecordHistory = true;
		// The paddles hold the gear once cruising, so a kick-down does not hide the lag.
		uint8 Mode = static_cast<uint8>(DS::EDSGearboxMode::Auto);
		auto Drive = [&](double Throttle, double Seconds)
		{
			DS::FDSVehicleInputs In;
			In.Throttle = Throttle;
			In.GearboxMode = Mode;
			for (int32 i = 0; i < FMath::CeilToInt32(Seconds / FrameDt); ++i) { Sim->SetDriverInputs(In); TW->Tick(FrameDt); }
		};

		// Up to about 75 km/h, then a light cruise for the boost to settle.
		Drive(0.5, 4.0);
		Drive(0.12, 3.0);
		const DS::FDSVehicleState Cruise = Sim->GetState();
		const double CruiseKmh = Cruise.Chassis.LinearVelocity.Length() * 3.6;

		// Floor it in the cruising gear: forward acceleration over the first tenth of a second against a second in.
		Mode = static_cast<uint8>(DS::EDSGearboxMode::Manual);
		const int32 FloorStart = Sim->GetHistory().Num();
		Drive(1.0, 1.5);
		const TArray<DS::FDSVehicleState> H(Sim->GetHistory().GetData() + FloorStart, Sim->GetHistory().Num() - FloorStart);
		auto AccelAt = [&H](double From, double To)
		{
			const DS::FDSVehicleState* A = nullptr;
			const DS::FDSVehicleState* B = nullptr;
			for (const DS::FDSVehicleState& S : H)
			{
				const double T = S.SimTime - H[0].SimTime;
				if (!A && T >= From) { A = &S; }
				if (T <= To) { B = &S; }
			}
			return A && B && B->SimTime > A->SimTime
				? (B->Chassis.LinearVelocity.Length() - A->Chassis.LinearVelocity.Length()) / (B->SimTime - A->SimTime) : 0.0;
		};
		if (!TestTrue(TEXT("history recorded"), H.Num() > 400)) { return; }
		const double Early = AccelAt(0.02, 0.12), Late = AccelAt(1.0, 1.2);
		double BoostAt1s = 0.0;
		for (const DS::FDSVehicleState& S : H) { if (S.SimTime - H[0].SimTime <= 1.0) { BoostAt1s = S.Powertrain.Turbo.Boost; } }
		AddInfo(FString::Printf(TEXT("from %.0f km/h (boost %.2f bar, gear %d): %.2f m/s^2 at once, %.2f m/s^2 after 1 s (boost %.2f bar, gear %d)"),
			CruiseKmh, Cruise.Powertrain.Turbo.Boost, Cruise.Powertrain.Gearbox.Gear, Early, Late, BoostAt1s, H.Last().Powertrain.Gearbox.Gear));
		TestTrue(*FString::Printf(TEXT("cruise has no boost (%.2f bar)"), Cruise.Powertrain.Turbo.Boost), Cruise.Powertrain.Turbo.Boost < 0.1);
		TestTrue(*FString::Printf(TEXT("boost builds (%.2f bar after 1 s)"), BoostAt1s), BoostAt1s > 0.5);
		TestTrue(*FString::Printf(TEXT("lag: the first tenth pulls under 80 %% of a second in (%.2f vs %.2f)"), Early, Late), Early > 0.0 && Early < 0.8 * Late);

		// Lift: the blow-off valve opens once.
		const int32 LiftStart = Sim->GetHistory().Num();
		Drive(0.0, 0.5);
		int32 BlowOffs = 0;
		for (int32 i = LiftStart; i < Sim->GetHistory().Num(); ++i) { BlowOffs += Sim->GetHistory()[i].Powertrain.BlowOff > 0.0 ? 1 : 0; }
		TestEqual(TEXT("one blow-off on the lift"), BlowOffs, 1);
		TestTrue(*FString::Printf(TEXT("boost vented (%.2f bar)"), Sim->GetState().Powertrain.Turbo.Boost), Sim->GetState().Powertrain.Turbo.Boost < 0.1);
	});
}
