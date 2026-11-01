#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "DSHUD.generated.h"

class UDSVehicleSimComponent;

// What the driving HUD shows, read from the sim (testable without a canvas).
struct FDSHudReadout
{
	int32 SpeedKmh = 0;
	FString Gear;            // "1".."8", "N", "R"
	int32 Rpm = 0;
	bool bHasEngine = true;
	bool bEngineRunning = true;
	bool bTurbo = false;
	double Boost = 0.0;        // bar gauge
	double BoostFraction = 0.0; // of the steady full-load peak
	double FuelLitres = 0.0;
	double FuelFraction = 0.0; // of the tank
	int32 RangeKm = 0;
	bool bFuelLow = false;
	bool bStarving = false;
};

DRIVESIM_API FDSHudReadout MakeHudReadout(const UDSVehicleSimComponent& Sim);

// Basic driving HUD until the real one (Phase 18): speed, gear and rpm, boost, and fuel with range, bottom right.
UCLASS()
class DRIVESIM_API ADSHUD : public AHUD
{
	GENERATED_BODY()

public:
	virtual void DrawHUD() override;
};
