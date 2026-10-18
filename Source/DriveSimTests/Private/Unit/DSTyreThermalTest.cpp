#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Sim/Tyre/DSTyreThermal.h"
#include "Sim/Tyre/DSTyreWear.h"

#include <cmath>

using namespace DS;

namespace
{
	constexpr double Dt = 1.0 / 500.0; // the vehicle step

	bool LoadFrontTyre(FAutomationTestBase& Test, FDSMagicFormulaParams& Out)
	{
		FString Text;
		const FString Path = FPaths::ProjectDir() / TEXT("Data/Tyres/perf_front_235_40R19.tir");
		if (!FFileHelper::LoadFileToString(Text, *Path)) { Test.AddError(TEXT("cannot read the front .tir")); return false; }
		return ParseTir(std::string(TCHAR_TO_UTF8(*Text)), Out).bOk;
	}

	// Hard laps on a road tyre, per tyre: the profile Docs/Physics/04-tyres.md tunes the conductances against.
	FDSTyreThermalInput HardLaps()
	{
		FDSTyreThermalInput In;
		In.SlipPower = 4000.0;
		In.RollingPower = 600.0;
		In.Speed = 25.0;
		In.Fz = 4500.0;
		return In;
	}

	FDSTyreThermalState Run(const FDSTyreThermalParams& TP, const FDSTyreGeometry& G, const FDSMagicFormulaParams& P,
		FDSTyreThermalState S, const FDSTyreThermalInput& In, double Seconds, double StepDt = Dt)
	{
		const int N = static_cast<int>(std::lround(Seconds / StepDt));
		for (int i = 0; i < N; ++i) { S = StepTyreThermal(TP, G, P, S, In, StepDt); }
		return S;
	}
}

// Constant hard driving: the temperatures settle to the steady state of the network, with no runaway.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTyreThermalSteadyTest, "DriveSim.Unit.Tyre.Thermal.SteadyState",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSTyreThermalSteadyTest::RunTest(const FString&)
{
	FDSMagicFormulaParams P;
	if (!LoadFrontTyre(*this, P)) { return false; }
	const FDSTyreThermalParams TP;
	const FDSTyreGeometry G = MakeTyreGeometry(P);
	const FDSTyreThermalInput In = HardLaps();
	const FDSTyreThermalState S0 = MakeColdTyre(TP, G, P.INFLPRES);
	const FDSTyreThermalState A = Run(TP, G, P, S0, In, 3600.0);
	const FDSTyreThermalState B = Run(TP, G, P, A, In, 60.0);

	// The steady state solved directly: heat in = heat out at each node.
	const double H = TP.ConvectionH0 + TP.ConvectionH1 * std::pow(In.Speed, 0.8);
	const double Gsa = H * G.TreadArea, Gca = H * G.SidewallArea, Gsr = TP.RoadConductance * In.Fz / P.FNOMIN;
	const double Qs = TP.SlipHeatShare * In.SlipPower + (1.0 - TP.RollingHeatToCarcass) * In.RollingPower;
	const double Qc = TP.RollingHeatToCarcass * In.RollingPower;
	const double Ggas = TP.CarcassGasConductance * TP.GasRimConductance / (TP.CarcassGasConductance + TP.GasRimConductance);
	// Carcass node: the gas path is two conductances in series to the air.
	const double Ta = TP.AirTemperature, Tr = TP.RoadTemperature, Gsc = TP.SurfaceCarcassConductance;
	// Ts = (Qs + Gsc Tc + Gsa Ta + Gsr Tr) / (Gsc + Gsa + Gsr); substitute into the carcass balance.
	const double Ks = Gsc + Gsa + Gsr;
	const double Tc = (Qc + Gsc * (Qs + Gsa * Ta + Gsr * Tr) / Ks + (Gca + Ggas) * Ta) / (Gsc - Gsc * Gsc / Ks + Gca + Ggas);
	const double Ts = (Qs + Gsc * Tc + Gsa * Ta + Gsr * Tr) / Ks;
	const double Tg = (TP.CarcassGasConductance * Tc + TP.GasRimConductance * Ta) / (TP.CarcassGasConductance + TP.GasRimConductance);

	AddInfo(FString::Printf(TEXT("after 1 h: surface %.2f C, carcass %.2f C, gas %.2f C (steady %.2f / %.2f / %.2f), %.1f kPa"),
		B.Surface - CelsiusZero, B.Carcass - CelsiusZero, B.Gas - CelsiusZero, Ts - CelsiusZero, Tc - CelsiusZero, Tg - CelsiusZero,
		TyreGaugePressure(G, B) * 1e-3));
	TestTrue(TEXT("settled: under 0.01 K change in the last minute"), std::abs(B.Surface - A.Surface) < 0.01 && std::abs(B.Carcass - A.Carcass) < 0.01
		&& std::abs(B.Gas - A.Gas) < 0.01);
	TestNearlyEqual(TEXT("surface at the steady state"), B.Surface, Ts, 0.01);
	TestNearlyEqual(TEXT("carcass at the steady state"), B.Carcass, Tc, 0.01);
	TestNearlyEqual(TEXT("gas at the steady state"), B.Gas, Tg, 0.01);
	TestTrue(TEXT("a hot road tyre: surface 50-90 C"), B.Surface > CelsiusZero + 50.0 && B.Surface < CelsiusZero + 90.0);

	// Implicit: a 50x larger step lands in the same place.
	const FDSTyreThermalState Coarse = Run(TP, G, P, S0, In, 600.0, 0.1);
	const FDSTyreThermalState Fine = Run(TP, G, P, S0, In, 600.0);
	AddInfo(FString::Printf(TEXT("after 10 min, 2 ms vs 100 ms steps: surface %.3f vs %.3f C"), Fine.Surface - CelsiusZero, Coarse.Surface - CelsiusZero));
	TestNearlyEqual(TEXT("step size barely matters"), Coarse.Surface, Fine.Surface, 0.5);

	// Parked in the sun: a still tyre goes to the road / air mix and never overshoots it.
	FDSTyreThermalInput Parked;
	Parked.Fz = 4500.0;
	const FDSTyreThermalState Rest = Run(TP, G, P, B, Parked, 7200.0);
	TestTrue(TEXT("cools back between the air and road temperatures"), Rest.Surface >= Ta - 1e-6 && Rest.Surface <= Tr + 1e-6
		&& Rest.Gas >= Ta - 1e-6 && Rest.Gas <= Tr + 1e-6);
	return true;
}

// Constant volume: the absolute pressure follows the gas temperature exactly; a hot road tyre is 10-15 % up.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTyreThermalPressureTest, "DriveSim.Unit.Tyre.Thermal.Pressure",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSTyreThermalPressureTest::RunTest(const FString&)
{
	FDSMagicFormulaParams P;
	if (!LoadFrontTyre(*this, P)) { return false; }
	const FDSTyreThermalParams TP;
	const FDSTyreGeometry G = MakeTyreGeometry(P);
	const FDSTyreThermalState Cold = MakeColdTyre(TP, G, P.INFLPRES);
	TestNearlyEqual(TEXT("inflated to the set pressure"), TyreGaugePressure(G, Cold), P.INFLPRES, 1e-6);
	AddInfo(FString::Printf(TEXT("gas volume %.1f l, %.0f g of air"), G.GasVolume * 1e3, Cold.GasMass * 1e3));
	TestTrue(TEXT("gas volume of a 235/40 R19: 25-45 l"), G.GasVolume > 0.025 && G.GasVolume < 0.045);

	FDSTyreThermalState Hot = Cold;
	Hot.Gas = Cold.Gas + 30.0; // 20 -> 50 C
	const double AbsRatio = (TyreGaugePressure(G, Hot) + AtmosphericPressure) / (TyreGaugePressure(G, Cold) + AtmosphericPressure);
	TestNearlyEqual(TEXT("p_abs / p0_abs = Tg / Tg0"), AbsRatio, Hot.Gas / Cold.Gas, 1e-12);
	const double Rise = TyreGaugePressure(G, Hot) / TyreGaugePressure(G, Cold) - 1.0;
	AddInfo(FString::Printf(TEXT("20 -> 50 C gas: %.0f -> %.0f kPa (%+.1f %%)"), TyreGaugePressure(G, Cold) * 1e-3, TyreGaugePressure(G, Hot) * 1e-3, Rise * 100.0));
	TestTrue(TEXT("a hot road tyre is 10-15 % up"), Rise > 0.10 && Rise < 0.15);

	// The thermal model gets there by itself: ten minutes of hard laps.
	const FDSTyreThermalState Driven = Run(TP, G, P, Cold, HardLaps(), 600.0);
	const double DrivenRise = TyreGaugePressure(G, Driven) / P.INFLPRES - 1.0;
	AddInfo(FString::Printf(TEXT("10 min hard laps: gas %.1f C, %+.1f %%"), Driven.Gas - CelsiusZero, DrivenRise * 100.0));
	TestTrue(TEXT("hard laps put 10-15 % on the pressure"), DrivenRise > 0.10 && DrivenRise < 0.15);
	TestNearlyEqual(TEXT("no air lost without a hole"), Driven.GasMass, Cold.GasMass, 1e-15);
	return true;
}

// A hole drains the gas at the orifice rate and stops at atmospheric pressure.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTyreThermalLeakTest, "DriveSim.Unit.Tyre.Thermal.Leak",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSTyreThermalLeakTest::RunTest(const FString&)
{
	FDSMagicFormulaParams P;
	if (!LoadFrontTyre(*this, P)) { return false; }
	const FDSTyreThermalParams TP;
	const FDSTyreGeometry G = MakeTyreGeometry(P);
	const FDSTyreThermalState S0 = MakeColdTyre(TP, G, P.INFLPRES);
	FDSTyreThermalInput In;
	In.LeakArea = 0.25 * 3.14159265358979 * 0.0005 * 0.0005; // 0.5 mm: a nail still in the tread

	const FDSTyreThermalState S1 = StepTyreThermal(TP, G, P, S0, In, Dt);
	const double Abs = TyreGaugePressure(G, S0) + AtmosphericPressure;
	const double Expected = TP.LeakDischargeCoefficient * In.LeakArea * std::sqrt(2.0 * S0.GasMass / G.GasVolume * (Abs - AtmosphericPressure)) * Dt;
	TestNearlyEqual(TEXT("first step loses Cd A sqrt(2 rho dp) dt"), S0.GasMass - S1.GasMass, Expected, Expected * 1e-9);

	double HalfTime = -1.0, T = 0.0;
	FDSTyreThermalState S = S0;
	for (; T < 3600.0; T += Dt)
	{
		S = StepTyreThermal(TP, G, P, S, In, Dt);
		if (HalfTime < 0.0 && TyreGaugePressure(G, S) < 0.5 * P.INFLPRES) { HalfTime = T; }
	}
	AddInfo(FString::Printf(TEXT("0.5 mm hole: half pressure after %.0f s, %.2f kPa after an hour"), HalfTime, TyreGaugePressure(G, S) * 1e-3));
	TestTrue(TEXT("a slow puncture takes minutes, not seconds"), HalfTime > 60.0 && HalfTime < 1200.0);
	TestTrue(TEXT("drains to atmospheric, never below"), TyreGaugePressure(G, S) >= 0.0 && TyreGaugePressure(G, S) < 1000.0);
	return true;
}

// Grip against temperature, and the tread's wear and grip.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTyreGripWearTest, "DriveSim.Unit.Tyre.Thermal.GripAndWear",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSTyreGripWearTest::RunTest(const FString&)
{
	const FDSTyreThermalParams TP;
	auto GripAt = [&](double Celsius)
	{
		FDSTyreThermalState S;
		S.Surface = S.Carcass = CelsiusZero + Celsius;
		return TyreTemperatureGrip(TP, S);
	};
	TestNearlyEqual(TEXT("1 at the optimum"), GripAt(TP.OptimumTemperature - CelsiusZero), 1.0, 1e-12);
	TestNearlyEqual(TEXT("cold floor far below"), GripAt(-200.0), TP.ColdGrip, 1e-6);
	TestNearlyEqual(TEXT("hot floor far above"), GripAt(400.0), TP.HotGrip, 1e-6);
	bool bMonotonic = true;
	for (double C = -20.0; C < 80.0; C += 1.0) { bMonotonic &= GripAt(C + 1.0) >= GripAt(C); }
	for (double C = 80.0; C < 200.0; C += 1.0) { bMonotonic &= GripAt(C + 1.0) <= GripAt(C); }
	TestTrue(TEXT("rises to the optimum, falls past it"), bMonotonic);
	AddInfo(FString::Printf(TEXT("grip at 0 / 20 / 50 / 80 / 110 C: %.3f / %.3f / %.3f / %.3f / %.3f"), GripAt(0), GripAt(20), GripAt(50), GripAt(80), GripAt(110)));

	const FDSTyreWearParams WP;
	TestNearlyEqual(TEXT("slip work wears the tread"), StepTreadWear(WP, 0.008, 1.0e4, 1.0), 0.008 - WP.WearRate * 1.0e4, 1e-15);
	TestEqual(TEXT("never below bald"), StepTreadWear(WP, 1e-6, 1.0e9, 1.0), 0.0);
	TestNearlyEqual(TEXT("dry: new"), TreadDryGrip(WP, WP.NewTreadDepth), 1.0, 1e-12);
	TestNearlyEqual(TEXT("dry: best at mid-life"), TreadDryGrip(WP, 0.5 * WP.NewTreadDepth), 1.0 + WP.DryMidLifeGain, 1e-12);
	TestNearlyEqual(TEXT("wet: new"), TreadWetGrip(WP, WP.NewTreadDepth), 1.0, 1e-12);
	TestNearlyEqual(TEXT("wet: at the legal limit"), TreadWetGrip(WP, WP.LegalTreadDepth), WP.WetWornGrip, 1e-12);
	TestTrue(TEXT("wet: worse still when bald"), TreadWetGrip(WP, 0.0) < WP.WetWornGrip);
	// A hard track day, ~150 km at 4 kW of slip work per tyre and 40 m/s.
	const double DayWear = WP.WearRate * 4000.0 * 150e3 / 40.0;
	AddInfo(FString::Printf(TEXT("a hard track day wears %.1f mm"), DayWear * 1e3));
	TestTrue(TEXT("a track day wears 1-4 mm"), DayWear > 0.001 && DayWear < 0.004);
	return true;
}
