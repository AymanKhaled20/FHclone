#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Data/DSPhysicalMaterial.h"
#include "Engine/World.h"
#include "Sim/Tyre/DSSurface.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 3 report card: the steady-state limit on a 200 ft (61 m) skidpad, dry and wet. A path-following driver holds
// the circle while the speed creeps up; the limit is the highest lateral acceleration (v^2 / r) held for 2 s with the
// car on the line. Warm tyres (tread and carcass at the grip optimum, heating off), as an instrumented test runs them.

namespace
{
	using namespace DS;

	constexpr double FrameDt = 1.0 / 60.0;
	constexpr double G = 9.80665;
	constexpr double Radius = 30.48;        // m: 200 ft diameter
	constexpr double OnLine = 1.5;          // m: radius error that still counts as holding the circle
	constexpr int32 Window = 120;           // frames: 2 s steady

	FVec3d BodyForward(const FDSVehicleState& S) { return S.Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }); }
	FVec3d BodyRight(const FDSVehicleState& S) { return S.Chassis.Rotation.Rotate({ 0.0, 1.0, 0.0 }); }
	double Forward(const FDSVehicleState& S) { return Dot(S.Chassis.LinearVelocity, BodyForward(S)); }

	struct FSkidpadRun
	{
		double LimitG = 0.0;     // best 2 s mean of v^2 / r on the line
		double SpeedAtLimit = 0.0; // km/h
		bool bLeftTheLine = false; // the speed ramp went past the limit: the run found it
		FString Trace;           // every 5 s: km/h / radius error m / g
	};

	FSkidpadRun RunSkidpad(double Wetness, double StartKmh)
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		UDSPhysicalMaterial* M = NewObject<UDSPhysicalMaterial>(GetTransientPackage());
		M->SurfaceId = TEXT("asphalt");
		M->Wetness = static_cast<float>(Wetness);
		DS::Test::SpawnGround(World)->SetPhysMaterialOverride(M);

		FDSVehicleParams P = GetDefault<ADSVehiclePawn>()->GetSim()->GetParams();
		P.TyreThermal.bSimulateHeat = false;
		const FTransform Spawn(FVector(0.0, 0.0, DS::Units::MToCm(DS::Test::FullExtensionHeight(P))));
		ADSVehiclePawn* Car = World->SpawnActorDeferred<ADSVehiclePawn>(ADSVehiclePawn::StaticClass(), Spawn);
		Car->GetSim()->SetParams(P);
		Car->bKeyboardDriving = false;
		Car->GetSim()->bRecordHistory = false;
		Car->FinishSpawning(Spawn);
		UDSVehicleSimComponent* Sim = Car->GetSim();
		for (int32 i = 0; i < 60; ++i) { TW->Tick(FrameDt); }
		for (int w = 0; w < NumWheels; ++w)
		{
			FDSTyreEdit E;
			E.Wheel = w;
			E.bSetThermal = true;
			E.Thermal = Sim->GetState().Wheels[w].TyreThermal;
			E.Thermal.Surface = E.Thermal.Carcass = P.TyreThermal.OptimumTemperature;
			Sim->EditTyre(E);
		}

		// Clockwise seen from above (turning right), centred to the right of the start.
		const FVec3d Start = Sim->GetState().Chassis.CoGPosition;
		const FVec3d Centre = Start + FVec3d{ 0.0, Radius, 0.0 };
		const double Wheelbase = P.Wheels[FL].Hardpoint.X - P.Wheels[RL].Hardpoint.X;
		const double Lookahead = 9.0;

		FSkidpadRun R;
		double Target = 0.0;
		double Sum = 0.0;
		TArray<double> Gs;
		TArray<bool> On;
		int32 OffCount = 0;
		for (int32 Frame = 0; Frame < FMath::CeilToInt32(240.0 / FrameDt); ++Frame)
		{
			const FDSVehicleState& S = Sim->GetState();
			FVec3d D = S.Chassis.CoGPosition - Centre;
			D.Z = 0.0;
			const double Rr = D.Length();
			const double Phi = std::atan2(D.Y, D.X) + Lookahead / Radius;
			const FVec3d Aim = Centre + FVec3d{ Radius * std::cos(Phi), Radius * std::sin(Phi), 0.0 } - S.Chassis.CoGPosition;
			const double Eta = std::atan2(Dot(Aim, BodyRight(S)), Dot(Aim, BodyForward(S)));
			const double Delta = std::atan(2.0 * Wheelbase * std::sin(Eta) / Lookahead);

			FDSVehicleInputs In;
			const double V = Forward(S);
			const double Err = Target - V;
			In.Throttle = FMath::Clamp(0.15 + 0.3 * Err, 0.0, 1.0);
			In.Brake = FMath::Clamp(-0.2 * Err, 0.0, 1.0);
			In.Steer = FMath::Clamp(Delta / P.Steering.MaxWheelAngle, -1.0, 1.0);
			Sim->SetDriverInputs(In);
			TW->Tick(FrameDt);

			// Gently up to the start speed (no wheelspin on the wet), then 0.25 km/h per second.
			Target = Frame > FMath::CeilToInt32(10.0 / FrameDt) ? Target + 0.25 / 3.6 * FrameDt : std::min(Target + 1.5 * FrameDt, StartKmh / 3.6);
			const double Speed = S.Chassis.LinearVelocity.Length();
			const double Gnow = Speed * Speed / std::max(Rr, 1.0) / G;
			const bool bOn = std::abs(Rr - Radius) < OnLine;
			Gs.Add(Gnow);
			On.Add(bOn);
			Sum += Gnow;
			if (Gs.Num() > Window) { Sum -= Gs[Gs.Num() - 1 - Window]; }
			if (Frame > FMath::CeilToInt32(10.0 / FrameDt) && Gs.Num() > Window)
			{
				bool bAllOn = true;
				for (int32 k = On.Num() - Window; k < On.Num() && bAllOn; ++k) { bAllOn = On[k]; }
				if (bAllOn && Sum / Window > R.LimitG) { R.LimitG = Sum / Window; R.SpeedAtLimit = Speed * 3.6; }
			}
			if (Frame % 300 == 0) { R.Trace += FString::Printf(TEXT(" %.0f/%+.2f/%.3f"), Speed * 3.6, Rr - Radius, Gnow); }
			OffCount = bOn ? 0 : OffCount + 1;
			if (Rr - Radius > 3.0 || OffCount > 600) { R.bLeftTheLine = true; break; }
		}
		return R;
	}
}

BEGIN_DEFINE_SPEC(FDSSkidpadSpec, "DriveSim.Sim.Skidpad", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSSkidpadSpec)

void FDSSkidpadSpec::Define()
{
	It("holds 1.10 g on the dry 200 ft skidpad (cited, Carrera T proxy), within 5 %", [this]()
	{
		const FSkidpadRun Dry = RunSkidpad(0.0, 50.0);
		AddInfo(FString::Printf(TEXT("dry: %.3f g at %.1f km/h; trace%s"), Dry.LimitG, Dry.SpeedAtLimit, *Dry.Trace));
		TestTrue(TEXT("the run went past the limit"), Dry.bLeftTheLine);
		TestTrue(TEXT("1.045-1.155 g"), Dry.LimitG > 1.10 * 0.95 && Dry.LimitG < 1.10 * 1.05);
	});

	It("holds the surface table's wet share of the dry limit, within 5 %", [this]()
	{
		const FSkidpadRun Dry = RunSkidpad(0.0, 50.0);
		const FSkidpadRun Wet = RunSkidpad(1.0, 38.0);
		const FDSVehicleParams& P = GetDefault<ADSVehiclePawn>()->GetSim()->GetParams();
		FDSSurface Asphalt;
		Asphalt.Id = "asphalt";
		Asphalt.MuWetX = Asphalt.MuWetY = 0.65; // Data/Surfaces/surfaces.json
		FDSSurfaceTyre Tyre;
		Tyre.TreadDepth = P.TyreWear.NewTreadDepth;
		Tyre.TreadWetFactor = TreadWetGrip(P.TyreWear, Tyre.TreadDepth);
		const double Table = EvaluateSurfaceGrip(Asphalt, { 1.0, 0.0 }, Tyre).MuY;
		const double Ratio = Wet.LimitG / Dry.LimitG;
		AddInfo(FString::Printf(TEXT("wet: %.3f g at %.1f km/h; ratio %.3f vs table %.3f; trace%s"), Wet.LimitG, Wet.SpeedAtLimit, Ratio, Table, *Wet.Trace));
		TestTrue(TEXT("both runs went past the limit"), Dry.bLeftTheLine && Wet.bLeftTheLine);
		TestTrue(TEXT("ratio within 5 % of the table"), std::abs(Ratio / Table - 1.0) < 0.05);
	});
}
