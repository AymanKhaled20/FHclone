#include "Dom/JsonObject.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Sim/DSUnits.h"
#include "Sim/Powertrain/DSEngine.h"
#include "Sim/Powertrain/DSFuel.h"

#include <cmath>

using namespace DS;
using DS::Units::RadSToRpm;
using DS::Units::RpmToRadS;

namespace
{
	constexpr double Dt = 1.0 / 500.0; // the physics step: the tank updates once per step
	constexpr double G = 9.80665;

	// The 992.2 from Docs/Reference/911-carrera-992-2.md: EPA road-load coefficients (Carrera Cabriolet proxy), the
	// PDK's 8th gear and axle ratio, the rear tyre's radius and the estimated driveline efficiency.
	constexpr double RoadA = 170.411, RoadB = 4.36325, RoadC = 0.403322; // N, N s/m, N s^2/m^2
	constexpr double Gear8 = 0.61, Gear7 = 0.76, Axle = 3.39 * 0.92, RearRadius = 0.35725, Driveline = 0.888; // axle x constant ratio; crank to wheels in 7th and 8th (10-driveline.md)
	constexpr double EpaHighway = 9.40858; // l/100 km, the label value

	bool LoadEngine(FAutomationTestBase& Test, FDSEngineParams& Out)
	{
		FString Text;
		TSharedPtr<FJsonObject> Root;
		if (!FFileHelper::LoadFileToString(Text, *(FPaths::ProjectDir() / TEXT("Data/Vehicles/porsche_911_carrera_992_2.json")))
			|| !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root)
		{
			Test.AddError(TEXT("cannot read the vehicle data"));
			return false;
		}
		const TSharedPtr<FJsonObject> Engine = Root->GetObjectField(TEXT("engine"));
		const TSharedPtr<FJsonObject> Curve = Engine->GetObjectField(TEXT("torque_curve"));
		FDSEngineSpec Spec;
		for (const TSharedPtr<FJsonValue>& V : Curve->GetArrayField(TEXT("x"))) { Spec.CurveRpm.push_back(V->AsNumber()); }
		for (const TSharedPtr<FJsonValue>& V : Curve->GetArrayField(TEXT("y"))) { Spec.CurveNm.push_back(V->AsNumber()); }
		Spec.DisplacementM3 = Engine->GetObjectField(TEXT("displacement"))->GetNumberField(TEXT("value")) * 1e-6;
		Spec.MaxRpm = Engine->GetObjectField(TEXT("max_rpm"))->GetNumberField(TEXT("value"));
		Out = MakeEngineParams(Spec);
		return true;
	}

	FDSEngineState Running(double Omega)
	{
		FDSEngineState S;
		S.Omega = Omega;
		S.bRunning = true;
		S.bRunUp = true;
		return S;
	}

	// Steady state at crank speed W delivering brake torque T: the pedal found by bisection, and the engine's output.
	FDSEngineOutput Steady(const FDSEngineParams& P, double W, double T)
	{
		double Lo = 0.0, Hi = 1.0;
		FDSEngineOutput Out;
		for (int i = 0; i < 60; ++i)
		{
			FDSEngineInputs In;
			In.Pedal = 0.5 * (Lo + Hi);
			Out = EvaluateEngine(P, Running(W), In, Dt);
			(Out.Torque < T ? Lo : Hi) = In.Pedal;
		}
		return Out;
	}

	// Steady cruise at Kmh in a gear: l/100 km, and the engine speed, rpm.
	double CruiseLitres(const FDSEngineParams& P, double Kmh, double Gear, double* Rpm = nullptr)
	{
		const double V = Kmh / 3.6;
		const double Force = RoadA + RoadB * V + RoadC * V * V;
		const double W = V / RearRadius * Gear * Axle;
		const FDSEngineOutput Out = Steady(P, W, Force * V / Driveline / W);
		if (Rpm) { *Rpm = RadSToRpm(W); }
		return Out.FuelFlow / 0.745 / V * 1e5; // kg/s -> l/s -> l per 100 km
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSFuelBsfcTest, "DriveSim.Unit.Fuel.Consumption",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSFuelBsfcTest::RunTest(const FString&)
{
	FDSEngineParams P;
	if (!LoadEngine(*this, P)) { return false; }

	// Brake-specific consumption over the map: the best island, and where it sits.
	double Best = 1e9, BestRpm = 0.0, BestLoad = 0.0;
	for (double Rpm = 1500.0; Rpm <= 7000.0; Rpm += 250.0)
	{
		for (double Pedal = 0.1; Pedal <= 1.0001; Pedal += 0.05)
		{
			FDSEngineInputs In;
			In.Pedal = Pedal;
			const FDSEngineOutput Out = EvaluateEngine(P, Running(RpmToRadS(Rpm)), In, Dt);
			const double Power = Out.Torque * RpmToRadS(Rpm);
			if (Power < 5e3) { continue; }
			const double Bsfc = Out.FuelFlow / Power * 3.6e9; // g/kWh
			if (Bsfc < Best) { Best = Bsfc; BestRpm = Rpm; BestLoad = Out.Load; }
		}
	}
	// Idle once the idle valve's controller has settled.
	FDSEngineInputs IdleIn;
	FDSEngineState IdleState = Running(P.IdleSpeed);
	FDSEngineOutput Idle;
	for (int i = 0; i < 5 * 500; ++i) { Idle = StepEngine(P, IdleState, IdleIn, 0.0, Dt); }
	const double IdleLph = Idle.FuelFlow / 0.745 * 3600.0;
	double Rpm100 = 0.0, Rpm130 = 0.0;
	const double At100 = CruiseLitres(P, 100.0, Gear8, &Rpm100);
	const double At130 = CruiseLitres(P, 130.0, Gear8, &Rpm130);
	const double At80 = CruiseLitres(P, 77.7, Gear7);
	AddInfo(FString::Printf(TEXT("best %.0f g/kWh at %.0f rpm, load %.2f; idle %.2f l/h at %.0f rpm; cruise 77.7 km/h (7th) %.2f, 100 km/h (8th, %.0f rpm) %.2f, 130 km/h (%.0f rpm) %.2f l/100 km"),
		Best, BestRpm, BestLoad, IdleLph, RadSToRpm(IdleState.Omega), At80, Rpm100, At100, Rpm130, At130));

	TestTrue(TEXT("best island 225-255 g/kWh (a modern turbo petrol's ~240)"), Best > 225.0 && Best < 255.0);
	TestTrue(TEXT("idle 0.6-1.5 l/h"), IdleLph > 0.6 && IdleLph < 1.5);
	// The EPA highway cycle averages 77.7 km/h; a steady cruise at that speed must use less than the cycle with its
	// accelerations, so the label value (9.4 l/100 km) caps it. Full cycles come once the car drives through the
	// powertrain (4.6).
	TestTrue(TEXT("steady 77.7 km/h uses less than the EPA highway label"), At80 < EpaHighway && At80 > 0.5 * EpaHighway);
	TestTrue(TEXT("100 km/h in 8th uses less than the EPA highway label"), At100 < EpaHighway && At100 > 0.5 * EpaHighway);
	TestTrue(TEXT("130 km/h uses more than 100 km/h"), At130 > At100);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSFuelTankTest, "DriveSim.Unit.Fuel.Tank",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSFuelTankTest::RunTest(const FString&)
{
	FDSFuelParams P;
	TestEqual(TEXT("params check"), FString(CheckFuelParams(P)), FString());

	// Mass follows the litres exactly; the chassis carries 90 % of a tank already.
	FDSFuelState S = MakeFuelState(P, P.TankLitres);
	const double Full = FuelMassKg(P, S);
	const double Flow = 2e-3; // kg/s
	for (int i = 0; i < 5000; ++i) { StepFuel(P, S, Flow, 0.0, 0.0, Dt, i); }
	TestTrue(TEXT("10 s at 2 g/s drains 20 g"), std::abs(Full - FuelMassKg(P, S) - 0.02) < 1e-9);
	TestTrue(TEXT("mass = litres x density"), std::abs(FuelMassKg(P, S) - S.Litres * 0.745) < 1e-12);
	TestTrue(TEXT("point mass is zero at the reference fill"), std::abs(FuelPointMass(P, MakeFuelState(P, 0.9 * P.TankLitres))) < 1e-9);
	TestTrue(TEXT("an empty tank is 42.2 kg lighter than the reference"), std::abs(FuelPointMass(P, MakeFuelState(P, 0.0)) + 0.9 * 63.0 * 0.745) < 1e-9);

	// Refuel stops at the brim.
	FDSFuelState R = MakeFuelState(P, 50.0);
	TestTrue(TEXT("refuel adds only what fits"), std::abs(Refuel(P, R, 30.0) - 13.0) < 1e-9 && std::abs(R.Litres - 63.0) < 1e-9);

	// Range: after far more than the averaging window at a steady 8 l/100 km, the estimate follows it.
	FDSFuelState D = MakeFuelState(P, P.TankLitres);
	const double V = 100.0 / 3.6;
	const double Kgs = 8.0 * 1e-5 * V * 0.745;
	for (int i = 0; i < 7200; ++i) { StepFuel(P, D, Kgs, 0.0, V, 1.0, i); } // 200 km in 1 s steps
	TestTrue(TEXT("the average settles on the driven 8 l/100 km"), std::abs(AverageLitresPer100Km(P, D) - 8.0) < 0.01);
	const double Avg = AverageLitresPer100Km(P, D);
	AddInfo(FString::Printf(TEXT("average %.3f l/100 km, range %.0f km with %.1f l"), Avg, RangeEstimate(P, D) * 1e-3, D.Litres));
	TestTrue(TEXT("range = litres / average consumption"), std::abs(RangeEstimate(P, D) - D.Litres / (Avg * 1e-5)) < 1.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSFuelStarvationTest, "DriveSim.Unit.Fuel.Starvation",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSFuelStarvationTest::RunTest(const FString&)
{
	FDSFuelParams P;
	// 10 s on the skidpad at 1.0 g: the share of steps the injectors lose their fuel.
	auto CutShare = [&](double Litres, double Gs, int* FirstCut = nullptr)
	{
		FDSFuelState S = MakeFuelState(P, Litres);
		int Cut = 0;
		const int Steps = 10 * 500;
		for (int i = 0; i < Steps; ++i)
		{
			const FDSFuelSupply Out = StepFuel(P, S, 0.0, Gs * G, 0.0, Dt, i);
			if (Out.Supply < 0.5) { ++Cut; if (FirstCut && *FirstCut < 0) { *FirstCut = i; } }
		}
		return static_cast<double>(Cut) / Steps;
	};
	int First5 = -1;
	const double At5 = CutShare(5.0, 1.0, &First5);
	const double At30 = CutShare(30.0, 1.0);
	const double At5Gentle = CutShare(5.0, 0.6);
	AddInfo(FString::Printf(TEXT("cut share at 1.0 g: 5 l %.2f (first cut %.2f s), 30 l %.2f; 5 l at 0.6 g %.2f"), At5, First5 * Dt, At30, At5Gentle));
	TestTrue(TEXT("5 l stutters: 30-90 % of the time once starving"), At5 > 0.3 && At5 < 0.9);
	TestTrue(TEXT("not before 1.5 s of high g"), First5 * Dt >= 1.5 - 1e-9);
	TestTrue(TEXT("30 l never stutters"), At30 == 0.0);
	TestTrue(TEXT("below the g threshold it never stutters"), At5Gentle == 0.0);
	TestTrue(TEXT("the same run stutters identically (deterministic)"), CutShare(5.0, 1.0) == At5);

	// An empty tank stops the engine, and it will not restart until refuelled.
	FDSEngineParams E;
	if (!LoadEngine(*this, E)) { return false; }
	FDSFuelState Tank = MakeFuelState(P, 0.001);
	FDSEngineState Eng = Running(E.IdleSpeed);
	bool bStopped = false;
	for (int i = 0; i < 4 * 500 && !bStopped; ++i)
	{
		FDSEngineInputs In;
		In.FuelSupply = StepFuel(P, Tank, 0.0, 0.0, 0.0, Dt, i).Supply;
		StepEngine(E, Eng, In, 0.0, Dt);
		if (Tank.Litres > 0.0) { Tank.Litres = 0.0; } // the last drop is gone at once
		bStopped = !Eng.bRunning;
	}
	TestTrue(TEXT("running dry stops the engine"), bStopped);
	FDSEngineInputs Crank;
	Crank.bStarter = true;
	Crank.FuelSupply = 0.0;
	for (int i = 0; i < 3 * 500; ++i) { StepEngine(E, Eng, Crank, 0.0, Dt); }
	TestFalse(TEXT("cranking an empty engine does not start it"), Eng.bRunning);
	Refuel(P, Tank, 10.0);
	Crank.FuelSupply = StepFuel(P, Tank, 0.0, 0.0, 0.0, Dt, 0).Supply;
	for (int i = 0; i < 3 * 500 && !Eng.bRunning; ++i) { StepEngine(E, Eng, Crank, 0.0, Dt); }
	TestTrue(TEXT("refuelled, it starts"), Eng.bRunning);
	return true;
}
