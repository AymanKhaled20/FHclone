#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "DSGameMode.h"
#include "Engine/World.h"
#include "UI/DSHUD.h"
#include "Vehicle/DSVehiclePawn.h"

// The basic driving HUD reads speed, gear and fuel straight from the sim.

BEGIN_DEFINE_SPEC(FDSHudSpec, "DriveSim.Sim.Hud", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSHudSpec)

void FDSHudSpec::Define()
{
	It("is the game mode's HUD", [this]()
	{
		TestTrue(TEXT("HUD class"), GetDefault<ADSGameMode>()->HUDClass == ADSHUD::StaticClass());
	});

	It("shows the car's speed, gear and fuel, and warns on low fuel", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		DS::Test::SpawnGround(World, 1500.0, 0.0, 4000.0, 400.0);
		const FTransform Spawn(FVector(0.0, 0.0, DS::Units::MToCm(DS::Test::FullExtensionHeight(GetDefault<ADSVehiclePawn>()->GetSim()->GetParams()))));
		ADSVehiclePawn* Car = World->SpawnActorDeferred<ADSVehiclePawn>(ADSVehiclePawn::StaticClass(), Spawn);
		Car->bKeyboardDriving = false;
		Car->FinishSpawning(Spawn);
		UDSVehicleSimComponent* Sim = Car->GetSim();
		DS::FDSVehicleInputs OnBrake; // held on the brake, the PDK opens its clutch and the engine idles
		OnBrake.Brake = 1.0;
		Sim->SetDriverInputs(OnBrake);
		for (int32 i = 0; i < 60; ++i) { TW->Tick(1.0 / 60.0); }

		FDSHudReadout R = MakeHudReadout(*Sim);
		TestEqual(TEXT("parked: 0 km/h"), R.SpeedKmh, 0);
		TestTrue(*FString::Printf(TEXT("full tank (%.1f l, %.0f %%)"), R.FuelLitres, R.FuelFraction * 100.0), R.FuelFraction > 0.99);
		TestTrue(*FString::Printf(TEXT("idling (%d rpm)"), R.Rpm), R.Rpm > 500 && R.Rpm < 1200);
		TestFalse(TEXT("not low"), R.bFuelLow);

		DS::FDSVehicleInputs In;
		In.Throttle = 1.0;
		for (int32 i = 0; i < 300; ++i) { Sim->SetDriverInputs(In); TW->Tick(1.0 / 60.0); }
		R = MakeHudReadout(*Sim);
		const int32 Kmh = FMath::RoundToInt32(Sim->GetState().Chassis.LinearVelocity.Length() * 3.6);
		TestTrue(*FString::Printf(TEXT("speed %d km/h matches the car (%d)"), R.SpeedKmh, Kmh), R.SpeedKmh > 60 && FMath::Abs(R.SpeedKmh - Kmh) <= 1);
		TestTrue(*FString::Printf(TEXT("in a forward gear (%s)"), *R.Gear), R.Gear != TEXT("N") && R.Gear != TEXT("R") && R.Gear != TEXT("1"));

		Sim->SetFuelLitres(5.0);
		for (int32 i = 0; i < 10; ++i) { Sim->SetDriverInputs(In); TW->Tick(1.0 / 60.0); }
		R = MakeHudReadout(*Sim);
		TestTrue(*FString::Printf(TEXT("5 l shows as low (%.1f l)"), R.FuelLitres), R.bFuelLow && R.FuelLitres < 5.01);
	});
}
