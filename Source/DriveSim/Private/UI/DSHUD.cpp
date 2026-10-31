#include "UI/DSHUD.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "CanvasItem.h"

FDSHudReadout MakeHudReadout(const UDSVehicleSimComponent& Sim)
{
	const DS::FDSVehicleState& S = Sim.GetState();
	const DS::FDSVehicleParams& P = Sim.GetParams();
	FDSHudReadout R;
	R.SpeedKmh = FMath::RoundToInt32(S.Chassis.LinearVelocity.Length() * 3.6);
	const int DriverGear = Sim.GetDriverInputs().Gear;
	R.Gear = DriverGear < 0 ? TEXT("R") : DriverGear == 0 ? TEXT("N") : FString::FromInt(S.Engine.Gear);
	R.bEngineRunning = S.Engine.bRunning;
	R.Rpm = R.bEngineRunning ? FMath::RoundToInt32(S.Engine.Omega * 60.0 / (2.0 * UE_DOUBLE_PI)) : 0;
	R.FuelLitres = S.Fuel.Litres;
	R.FuelFraction = P.Fuel.TankLitres > 0.0 ? FMath::Clamp(S.Fuel.Litres / P.Fuel.TankLitres, 0.0, 1.0) : 0.0;
	R.RangeKm = FMath::RoundToInt32(Sim.GetRangeEstimateKm());
	R.bFuelLow = Sim.IsFuelLow();
	R.bStarving = S.FuelSupply.bStarving;
	return R;
}

void ADSHUD::DrawHUD()
{
	Super::DrawHUD();
	const APawn* Pawn = GetOwningPawn();
	const UDSVehicleSimComponent* Sim = Pawn ? Pawn->FindComponentByClass<UDSVehicleSimComponent>() : nullptr;
	if (!Canvas || !Sim) { return; }
	const FDSHudReadout R = MakeHudReadout(*Sim);

	const UFont* Big = GEngine->GetLargeFont();
	const UFont* Small = GEngine->GetSmallFont();
	const FLinearColor Panel(0.04f, 0.04f, 0.04f, 0.65f);
	const FColor Ink(0xfc, 0xfc, 0xfa), Ink2(0xbf, 0xbf, 0xba), Amber(0xed, 0xa1, 0x00);

	const float W = 260.f, H = 150.f, Pad = 14.f;
	const float X0 = Canvas->ClipX - W - 24.f, Y0 = Canvas->ClipY - H - 24.f;
	FCanvasTileItem Bg(FVector2D(X0, Y0), FVector2D(W, H), Panel);
	Bg.BlendMode = SE_BLEND_Translucent;
	Canvas->DrawItem(Bg);

	// Speed, big, with gear and rpm beside it.
	Canvas->SetDrawColor(Ink);
	Canvas->DrawText(Big, FString::FromInt(R.SpeedKmh), X0 + Pad, Y0 + Pad, 2.5f, 2.5f);
	Canvas->SetDrawColor(Ink2);
	Canvas->DrawText(Small, TEXT("km/h"), X0 + Pad, Y0 + Pad + 62.f);
	Canvas->SetDrawColor(Ink);
	Canvas->DrawText(Big, R.Gear, X0 + W - Pad - 40.f, Y0 + Pad, 2.f, 2.f);
	Canvas->SetDrawColor(R.bEngineRunning ? Ink2 : Amber);
	Canvas->DrawText(Small, R.bEngineRunning ? FString::Printf(TEXT("%d rpm"), R.Rpm) : FString(TEXT("engine off")),
		X0 + W - Pad - 80.f, Y0 + Pad + 62.f);

	// Fuel bar and range.
	const float BarY = Y0 + 102.f, BarW = W - 2.f * Pad, BarH = 10.f;
	const FColor FuelInk = R.bFuelLow || R.bStarving ? Amber : Ink;
	FCanvasTileItem Track(FVector2D(X0 + Pad, BarY), FVector2D(BarW, BarH), FLinearColor(1.f, 1.f, 1.f, 0.18f));
	Track.BlendMode = SE_BLEND_Translucent;
	Canvas->DrawItem(Track);
	FCanvasTileItem Fill(FVector2D(X0 + Pad, BarY), FVector2D(BarW * static_cast<float>(R.FuelFraction), BarH), FLinearColor(FuelInk));
	Canvas->DrawItem(Fill);
	Canvas->SetDrawColor(FuelInk);
	Canvas->DrawText(Small, FString::Printf(TEXT("Fuel %.1f l   range %d km%s"), R.FuelLitres, R.RangeKm,
		R.bStarving ? TEXT("   STARVING") : R.bFuelLow ? TEXT("   LOW") : TEXT("")), X0 + Pad, BarY + 16.f);
}
