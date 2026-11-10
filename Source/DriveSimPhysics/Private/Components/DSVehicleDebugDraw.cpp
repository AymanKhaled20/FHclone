#include "DSVehicleDebugDraw.h"

#if ENABLE_DRAW_DEBUG

#include "CanvasItem.h"
#include "Components/DSVehicleSimComponent.h"
#include "Debug/DebugDrawService.h"
#include "DrawDebugHelpers.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Sim/DSUnits.h"

namespace DS::Debug
{
	namespace
	{
		TAutoConsoleVariable<int32> CVarForces(TEXT("ds.debug.forces"), 0,
			TEXT("1: draw per-wheel Fz (blue) and tyre force (orange) arrows, CoG and velocity (yellow), on top of the car. 2: also friction circles (green)."));
		TAutoConsoleVariable<bool> CVarGraph(TEXT("ds.debug.graph"), false,
			TEXT("Draw live slip-angle and slip-ratio traces for the viewed vehicle."));
		TAutoConsoleVariable<bool> CVarTyres(TEXT("ds.debug.tyres"), false,
			TEXT("Show tyre temperatures, pressure, grip and tread depth for the viewed vehicle."));

		constexpr double ForceScaleCm = 0.02; // 1 m of arrow per 5 kN
		constexpr double GraphSeconds = 5.0;
		const TCHAR* const WheelNames[NumWheels] = { TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR") };

		// Chart palette categorical slots 1-4 (fixed order; one per wheel in the graph).
		const FColor Slot1(0x2a, 0x78, 0xd6);
		const FColor Slot2(0xeb, 0x68, 0x34);
		const FColor Slot3(0x1b, 0xaf, 0x7a);
		const FColor Slot4(0xed, 0xa1, 0x00);
		const FColor WheelColours[NumWheels] = { Slot1, Slot2, Slot3, Slot4 };

		FVector ToUE(const FVec3d& V) { return FVector(V.X, V.Y, V.Z) * 100.0; }
		FVector ToUEDir(const FVec3d& V) { return FVector(V.X, V.Y, V.Z); }
	}

	bool ForcesEnabled() { return CVarForces.GetValueOnGameThread() > 0; }
	bool GraphEnabled() { return CVarGraph.GetValueOnGameThread(); }
	bool TyresEnabled() { return CVarTyres.GetValueOnGameThread(); }

	void DrawForces(const UWorld* World, const FDSVehicleParams& P, const FDSVehicleState& S)
	{
		if (!World) { return; }
		const FDSChassisState& C = S.Chassis;
		const FVec3d BodyUp = C.Rotation.Rotate({ 0.0, 0.0, 1.0 });
		const bool bCircles = CVarForces.GetValueOnGameThread() >= 2;
		constexpr uint8 OnTop = SDPG_Foreground; // drawn over the wheels and body

		for (int w = 0; w < NumWheels; ++w)
		{
			const FDSWheelState& W = S.Wheels[w];
			if (!W.bContact) { continue; }

			// Same wheel frame as the model: steered heading projected on the contact plane.
			const FVec3d N = W.ContactNormal;
			const FVec3d Heading = C.Rotation.Rotate({ std::cos(W.SteerAngle), std::sin(W.SteerAngle), 0.0 });
			const FVec3d Fwd = (Heading - N * Dot(Heading, N)).Normalized();
			const FVec3d Right = Cross(N, Fwd);

			const FVector Patch = ToUE(W.ContactPoint) + ToUEDir(N) * 2.0;
			DrawDebugDirectionalArrow(World, Patch, Patch + ToUEDir(N) * (W.Fz * ForceScaleCm), 12.f, Slot1, false, -1.f, OnTop, 2.f);

			const FVec3d Tyre = Fwd * W.Fx + Right * W.Fy;
			DrawDebugDirectionalArrow(World, Patch, Patch + ToUEDir(Tyre) * ForceScaleCm, 12.f, Slot2, false, -1.f, OnTop, 3.f);

			if (!bCircles) { continue; }
			const double Limit = P.Tyre.Mu * W.Fz;
			DrawDebugCircle(World, Patch, Limit * ForceScaleCm, 32, Slot3, false, -1.f, 0, 1.5f,
				ToUEDir(Fwd), ToUEDir(Right), false);
		}

		const FVector CoG = ToUE(C.CoGPosition);
		DrawDebugSphere(World, CoG, 6.f, 8, Slot4, false, -1.f, OnTop, 1.5f);
		DrawDebugDirectionalArrow(World, CoG, CoG + ToUE(C.LinearVelocity) * 0.25, 20.f, Slot4, false, -1.f, OnTop, 2.f);
		DrawDebugLine(World, CoG, CoG + ToUEDir(BodyUp) * 40.0, Slot4, false, -1.f, OnTop, 1.f);
	}

	FSlipGraph::FSlipGraph(const UDSVehicleSimComponent* InOwner)
		: Owner(InOwner)
	{
		DrawHandle = UDebugDrawService::Register(TEXT("Game"), FDebugDrawDelegate::CreateRaw(this, &FSlipGraph::Draw));
	}

	FSlipGraph::~FSlipGraph()
	{
		UDebugDrawService::Unregister(DrawHandle);
	}

	void FSlipGraph::AddSample(const FDSVehicleState& State)
	{
		FSample& S = Samples.AddDefaulted_GetRef();
		S.Time = State.SimTime;
		for (int w = 0; w < NumWheels; ++w)
		{
			S.SlipAngleDeg[w] = static_cast<float>(Units::RadToDeg(State.Wheels[w].SlipAngle));
			S.SlipRatio[w] = static_cast<float>(State.Wheels[w].SlipRatio);
		}
		const int32 FirstKept = Samples.IndexOfByPredicate([&S](const FSample& X) { return X.Time >= S.Time - GraphSeconds; });
		if (FirstKept > 0)
		{
			Samples.RemoveAt(0, FirstKept, EAllowShrinking::No);
		}
	}

	void FSlipGraph::Draw(UCanvas* Canvas, APlayerController* PC)
	{
		const UDSVehicleSimComponent* Sim = Owner.Get();
		if (!Canvas || !Sim || Samples.Num() < 2) { return; }
		// Only the vehicle the local player is driving.
		if (!PC || PC->GetPawn() != Sim->GetOwner()) { return; }

		const UFont* Font = GEngine->GetSmallFont();
		const FLinearColor Panel(0.04f, 0.04f, 0.04f, 0.65f);
		const FLinearColor Ink(0.99f, 0.99f, 0.98f);
		const FLinearColor Ink2(0.75f, 0.75f, 0.73f);
		const FLinearColor Grid(1.f, 1.f, 1.f, 0.18f);
		const double Now = Samples.Last().Time;

		struct FPanelSpec { const TCHAR* Title; float Range; bool bAngle; };
		const FPanelSpec Panels[2] = { { TEXT("Slip angle (deg)"), 12.f, true }, { TEXT("Slip ratio"), 0.3f, false } };
		const float X0 = 24.f, W = 500.f, H = 120.f, Gap = 34.f;
		float Y0 = 120.f;

		for (const FPanelSpec& Spec : Panels)
		{
			FCanvasTileItem Bg(FVector2D(X0 - 8.f, Y0 - 22.f), FVector2D(W + 16.f, H + 30.f), Panel);
			Bg.BlendMode = SE_BLEND_Translucent;
			Canvas->DrawItem(Bg);
			Canvas->SetDrawColor(Ink.ToFColor(true));
			Canvas->DrawText(Font, Spec.Title, X0, Y0 - 19.f);

			const float MidY = Y0 + H * 0.5f;
			auto ToY = [&](float V) { return MidY - FMath::Clamp(V / Spec.Range, -1.f, 1.f) * H * 0.5f; };
			auto ToX = [&](double T) { return X0 + static_cast<float>((T - (Now - GraphSeconds)) / GraphSeconds) * W; };

			for (float G : { -Spec.Range, 0.f, Spec.Range })
			{
				FCanvasLineItem L(FVector2D(X0, ToY(G)), FVector2D(X0 + W, ToY(G)));
				L.SetColor(Grid);
				Canvas->DrawItem(L);
				Canvas->SetDrawColor(Ink2.ToFColor(true));
				Canvas->DrawText(Font, (Spec.bAngle ? FString::Printf(TEXT("%+.0f"), G) : FString::Printf(TEXT("%+.2f"), G)), X0 + W - 34.f, ToY(G) - 12.f);
			}

			for (int w = 0; w < NumWheels; ++w)
			{
				for (int32 i = 1; i < Samples.Num(); ++i)
				{
					const FSample& A = Samples[i - 1];
					const FSample& B = Samples[i];
					const float VA = Spec.bAngle ? A.SlipAngleDeg[w] : A.SlipRatio[w];
					const float VB = Spec.bAngle ? B.SlipAngleDeg[w] : B.SlipRatio[w];
					FCanvasLineItem L(FVector2D(ToX(A.Time), ToY(VA)), FVector2D(ToX(B.Time), ToY(VB)));
					L.SetColor(FLinearColor(WheelColours[w]));
					L.LineThickness = 2.f;
					Canvas->DrawItem(L);
				}
			}
			Y0 += H + Gap;
		}

		// Legend: colour swatch plus wheel name and its current value, in text ink.
		float LX = X0;
		for (int w = 0; w < NumWheels; ++w)
		{
			FCanvasTileItem Swatch(FVector2D(LX, Y0 - 16.f), FVector2D(14.f, 4.f), FLinearColor(WheelColours[w]));
			Canvas->DrawItem(Swatch);
			Canvas->SetDrawColor(Ink.ToFColor(true));
			Canvas->DrawText(Font, FString::Printf(TEXT("%s %+.1f deg %+.2f"), WheelNames[w],
				Samples.Last().SlipAngleDeg[w], Samples.Last().SlipRatio[w]), LX + 18.f, Y0 - 22.f);
			LX += 125.f;
		}
	}

	FTyrePanel::FTyrePanel(const UDSVehicleSimComponent* InOwner)
		: Owner(InOwner)
	{
		DrawHandle = UDebugDrawService::Register(TEXT("Game"), FDebugDrawDelegate::CreateRaw(this, &FTyrePanel::Draw));
	}

	FTyrePanel::~FTyrePanel()
	{
		UDebugDrawService::Unregister(DrawHandle);
	}

	void FTyrePanel::Draw(UCanvas* Canvas, APlayerController* PC)
	{
		const UDSVehicleSimComponent* Sim = Owner.Get();
		if (!Canvas || !Sim || !Sim->HasState()) { return; }
		if (!PC || PC->GetPawn() != Sim->GetOwner()) { return; }

		const UFont* Font = GEngine->GetSmallFont();
		const FLinearColor Panel(0.04f, 0.04f, 0.04f, 0.65f);
		const FLinearColor Ink(0.99f, 0.99f, 0.98f);
		const FLinearColor Ink2(0.75f, 0.75f, 0.73f);
		const FDSVehicleState& S = Sim->GetState();
		const float CellW = 210.f, CellH = 116.f, Pad = 8.f;
		const float X0 = Canvas->ClipX - 2.f * CellW - 3.f * Pad - 16.f, Y0 = 120.f;

		FCanvasTileItem Bg(FVector2D(X0, Y0 - 22.f), FVector2D(2.f * CellW + 3.f * Pad, 2.f * CellH + 3.f * Pad + 22.f + 144.f), Panel);
		Bg.BlendMode = SE_BLEND_Translucent;
		Canvas->DrawItem(Bg);
		Canvas->SetDrawColor(Ink.ToFColor(true));
		Canvas->DrawText(Font, TEXT("Tyres: surface / carcass / gas (C)"), X0 + Pad, Y0 - 19.f);

		// Laid out like the car seen from above: fronts on top.
		for (int w = 0; w < NumWheels; ++w)
		{
			const FDSWheelState& W = S.Wheels[w];
			const float X = X0 + Pad + (w % 2) * (CellW + Pad);
			const float Y = Y0 + Pad + (w / 2) * (CellH + Pad);
			const FDSTyreThermalState& T = W.TyreThermal;
			Canvas->SetDrawColor(Ink.ToFColor(true));
			Canvas->DrawText(Font, FString::Printf(TEXT("%s  %.0f / %.0f / %.0f"), WheelNames[w],
				T.Surface - CelsiusZero, T.Carcass - CelsiusZero, T.Gas - CelsiusZero), X, Y);
			Canvas->SetDrawColor(Ink2.ToFColor(true));
			Canvas->DrawText(Font, FString::Printf(TEXT("%.0f kPa   grip %.0f %%"), W.TyrePressure * 1e-3, W.TyreGrip * 100.0), X, Y + 20.f);
			Canvas->DrawText(Font, FString::Printf(TEXT("tread %.2f mm   slip %.1f kW"), W.TreadDepth * 1e3, W.SlipPower * 1e-3), X, Y + 40.f);
			const FDSSurface& Surf = Sim->GetSurfaceTable().Get(W.SurfaceId);
			Canvas->DrawText(Font, W.RoadShare < 0.95
				? FString::Printf(TEXT("%hs   AQUAPLANING %.0f %%"), Surf.Name.c_str(), (1.0 - W.RoadShare) * 100.0)
				: FString::Printf(TEXT("%hs%s   road %.0f %%"), Surf.Name.c_str(), W.Wetness > 0.05 ? TEXT(" (wet)") : TEXT(""), W.SurfaceGrip * 100.0), X, Y + 60.f);
			if (W.TyreDamage.LeakArea > 0.0 || W.bOnRim)
			{
				Canvas->SetDrawColor(FColor(0xed, 0xa1, 0x00));
				Canvas->DrawText(Font, W.bOnRim ? TEXT("FLAT: on the rim") : TEXT("PUNCTURED: losing air"), X, Y + 80.f);
			}
		}

		// Fuel and where the weight sits: the tank is over the front axle.
		const FDSVehicleParams& P = Sim->GetParams();
		const float YF = Y0 + 2.f * CellH + 3.f * Pad;
		const bool bLow = S.Fuel.Litres < P.Fuel.LowFuelLitres;
		Canvas->SetDrawColor(bLow || S.FuelSupply.bStarving ? FColor(0xed, 0xa1, 0x00) : Ink.ToFColor(true));
		Canvas->DrawText(Font, FString::Printf(TEXT("Fuel %.1f l (%.1f kg)   range %.0f km%s%s"), S.Fuel.Litres, S.FuelMassKg,
			RangeEstimate(P.Fuel, S.Fuel) * 1e-3, bLow ? TEXT("   LOW") : TEXT(""), S.FuelSupply.bStarving ? TEXT("   STARVING") : TEXT("")), X0 + Pad, YF);
		Canvas->SetDrawColor(Ink2.ToFColor(true));
		Canvas->DrawText(Font, FString::Printf(TEXT("Axle load: front %.0f N   rear %.0f N"),
			S.Wheels[FL].Fz + S.Wheels[FR].Fz, S.Wheels[RL].Fz + S.Wheels[RR].Fz), X0 + Pad, YF + 20.f);
		if (P.HasEngine())
		{
			const double Kmh = S.Chassis.LinearVelocity.Length() * 3.6;
			const double Flow = S.FuelFlow / P.Fuel.DensityKgPerLitre; // l/s
			const FDSPowertrainState& PT = S.Powertrain;
			const FDSGearboxState& G = PT.Gearbox;
			Canvas->DrawText(Font, !PT.Engine.bRunning ? FString(S.FuelSupply.bEmpty ? TEXT("Engine stopped: out of fuel") : TEXT("Engine stopped"))
				: FString::Printf(TEXT("Engine %.0f rpm  %.0f Nm   burning %.1f l/h%s"), PT.Engine.Omega * 60.0 / (2.0 * UE_DOUBLE_PI), PT.EngineTorque,
					Flow * 3600.0, Kmh > 5.0 ? *FString::Printf(TEXT(" = %.1f l/100 km"), Flow / (Kmh / 3.6) * 1e5) : TEXT("")), X0 + Pad, YF + 40.f);
			const TCHAR* Mode = G.Mode == EDSGearboxMode::Auto ? (G.ManualHold > 0.0 ? TEXT("auto, held") : TEXT("auto"))
				: G.Mode == EDSGearboxMode::Manual ? TEXT("paddles") : TEXT("H-pattern");
			const FString Clutch = G.Locked >= 0 ? FString(TEXT("locked"))
				: FString::Printf(TEXT("slip %.0f rpm %.0f Nm"), FMath::Max(FMath::Abs(PT.ClutchSlip[0]) * (PT.ClutchTorque[0] != 0.0),
					FMath::Abs(PT.ClutchSlip[1]) * (PT.ClutchTorque[1] != 0.0)) * 60.0 / (2.0 * UE_DOUBLE_PI), PT.ClutchTorque[0] + PT.ClutchTorque[1]);
			Canvas->DrawText(Font, FString::Printf(TEXT("Gear %d%s  %s   clutch %s  %.0f C%s"), G.Gear,
				G.NextGear != 0 ? *FString::Printf(TEXT(">%d"), G.NextGear) : TEXT(""), Mode, *Clutch,
				FMath::Max(G.Clutch[0].Temperature, G.Clutch[1].Temperature), G.bGrinding ? TEXT("   GRIND") : TEXT("")), X0 + Pad, YF + 60.f);
			if (HasTurbo(P.Turbo))
			{
				Canvas->DrawText(Font, FString::Printf(TEXT("Boost %.2f bar  (target %.2f)%s"), PT.Turbo.Boost, PT.BoostTarget,
					PT.Turbo.bVenting ? TEXT("   BLOW-OFF") : TEXT("")), X0 + Pad, YF + 80.f);
			}
		}
		// The driven axle's differential: what it is doing and the torque its lock moves across.
		{
			const int Axle = P.MainDifferential();
			const FDSDifferentialParams& D = P.Differential[Axle];
			const double Lock = S.DiffLockTorque[Axle];
			Canvas->SetDrawColor(Ink2.ToFColor(true));
			Canvas->DrawText(Font, IsOpenDifferential(D) ? FString(TEXT("Differential: open"))
				: FString::Printf(TEXT("Differential: %hs, %s   %.0f Nm to the %s"), DifferentialTypeName(D.Type),
					S.bDiffLocked[Axle] ? TEXT("locked") : TEXT("slipping"), FMath::Abs(Lock), Lock >= 0.0 ? TEXT("right") : TEXT("left")), X0 + Pad, YF + 100.f);
			// The driven axle's half-shafts: how far each is wound up, and the torque it carries.
			const int L = 2 * Axle, R = L + 1;
			Canvas->DrawText(Font, !HasCompliantShafts(P.Driveline) ? FString(TEXT("Half-shafts: rigid"))
				: FString::Printf(TEXT("Half-shafts: wound %+.1f / %+.1f deg   %+.0f / %+.0f Nm"), FMath::RadiansToDegrees(S.Driveline.ShaftTwist[L]),
					FMath::RadiansToDegrees(S.Driveline.ShaftTwist[R]), S.Wheels[L].DriveTorque, S.Wheels[R].DriveTorque), X0 + Pad, YF + 120.f);
		}
	}
}

#endif
