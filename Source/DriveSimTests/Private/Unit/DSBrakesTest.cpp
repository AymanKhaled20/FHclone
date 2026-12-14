#include "Misc/AutomationTest.h"

#include "Sim/Chassis/DSBrakes.h"
#include "Sim/Tyre/DSTyreThermal.h"

#include <cmath>

// Phase 5.4: line pressure, caliper torque, pad friction against temperature and the disc's heat
// (Sim/Chassis/DSBrakes.h). Docs/Physics/12-chassis.md.

namespace
{
	using namespace DS;


	// The 911's brakes (Data/Vehicles/porsche_911_carrera_992_2.json, estimates).
	FDSBrakeParams Brakes911()
	{
		FDSBrakeParams B;
		B.PistonArea[0] = 0.00263;
		B.PistonArea[1] = 0.00193;
		B.EffectiveRadius[0] = B.EffectiveRadius[1] = 0.150;
		B.DiscMass[0] = 10.8;
		B.DiscMass[1] = 8.9;
		B.CoolingArea[0] = B.CoolingArea[1] = 0.29;
		B.PadMu = 0.40;
		B.MaxLinePressure = 120e5;
		return B;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSBrakesTorqueTest, "DriveSim.Unit.Brakes.Torque", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSBrakesTorqueTest::RunTest(const FString&)
{
	const FDSBrakeParams B = Brakes911();
	TestTrue(TEXT("hydraulic"), HasHydraulicBrakes(B) && !HasHydraulicBrakes(FDSBrakeParams()));
	// p A mu r 2 at 120 bar with the pads in their window.
	const double Front = CaliperTorque(B, 0, 120e5, DS::CelsiusZero + 300.0);
	TestTrue(*FString::Printf(TEXT("front wheel at 120 bar: %.0f N*m"), Front), std::abs(Front - 120e5 * 0.00263 * 0.40 * 0.150 * 2.0) < 1e-6);
	TestEqual(TEXT("no torque without pressure"), CaliperTorque(B, 0, -1e5, DS::CelsiusZero + 300.0), 0.0);
	// The split at equal pressure: 58 % front, as the piston areas give.
	const double F = FullPedalAxleTorque(B, 0), R = FullPedalAxleTorque(B, 1);
	TestTrue(*FString::Printf(TEXT("front share %.3f"), F / (F + R)), std::abs(F / (F + R) - 0.577) < 0.005);
	// Enough to lock the tyres: well over 1.2 g on the 1595 kg car at a 0.34 m radius.
	TestTrue(*FString::Printf(TEXT("full pedal: %.2f g of brake force"), (F + R) / 0.34 / (1595.0 * 9.81)), (F + R) / 0.34 / (1595.0 * 9.81) > 1.5);
	// The placeholder's figures for cars without calipers.
	TestEqual(TEXT("placeholder front"), FullPedalAxleTorque(FDSBrakeParams(), 0), FDSBrakeParams().MaxTorqueFront);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSBrakesPadTest, "DriveSim.Unit.Brakes.Pad", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSBrakesPadTest::RunTest(const FString&)
{
	const FDSBrakeParams B = Brakes911();
	const auto Mu = [&](double C) { return PadFriction(B, DS::CelsiusZero + C); };
	TestTrue(*FString::Printf(TEXT("cold pad 0.9 of its figure (%.3f)"), Mu(20.0)), std::abs(Mu(20.0) - 0.36) < 1e-9);
	TestTrue(TEXT("colder still: held at the curve's first point"), std::abs(Mu(-10.0) - 0.36) < 1e-9);
	TestTrue(TEXT("in the window, 150-500 C, the full figure"), std::abs(Mu(150.0) - 0.40) < 1e-9 && std::abs(Mu(400.0) - 0.40) < 1e-9 && std::abs(Mu(500.0) - 0.40) < 1e-9);
	TestTrue(*FString::Printf(TEXT("fading at 650 C (%.3f)"), Mu(650.0)), std::abs(Mu(650.0) - 0.40 * 0.765) < 1e-9);
	TestTrue(TEXT("past the curve: held at its last point"), std::abs(Mu(1000.0) - 0.20) < 1e-9);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSBrakesPressureTest, "DriveSim.Unit.Brakes.Pressure", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSBrakesPressureTest::RunTest(const FString&)
{
	const FDSBrakeParams B = Brakes911();
	const double Demand = DemandedLinePressure(B, 1.0);
	TestTrue(TEXT("full pedal asks 120 bar"), std::abs(Demand - 120e5) < 1e-6);
	TestTrue(TEXT("the pedal is clamped"), DemandedLinePressure(B, 1.5) == Demand && DemandedLinePressure(B, -0.2) == 0.0);
	double P = 0.0, T = 0.0, At63 = -1.0;
	while (T < 0.2)
	{
		P = StepLinePressure(B, P, Demand, 0.002);
		T += 0.002;
		if (At63 < 0.0 && P >= (1.0 - std::exp(-1.0)) * Demand) { At63 = T; }
	}
	TestTrue(*FString::Printf(TEXT("63 %% of a step in the lag (%.3f s)"), At63), std::abs(At63 - B.PressureLag) < 0.0021);
	TestTrue(TEXT("all of it within 0.2 s"), P > 0.99 * Demand);
	// Release: back down the same way, never below zero.
	for (int i = 0; i < 100; ++i) { P = StepLinePressure(B, P, 0.0, 0.002); }
	TestTrue(TEXT("released"), P >= 0.0 && P < 0.01 * Demand);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSBrakesDiscTest, "DriveSim.Unit.Brakes.Disc", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSBrakesDiscTest::RunTest(const FString&)
{
	const double Air = DS::CelsiusZero + 20.0;
	// Insulated: a megajoule of friction at 100 kW for 10 s heats the front disc by its share over m c.
	{
		FDSBrakeParams B = Brakes911();
		B.ConvectionStill = B.ConvectionSpeed = B.Emissivity = 0.0;
		double T = Air;
		for (int i = 0; i < 5000; ++i) { T = StepDiscTemperature(B, 0, T, 100e3, 30.0, Air, 0.002); }
		const double Expected = 0.9 * 1e6 / (10.8 * 460.0);
		TestTrue(*FString::Printf(TEXT("energy balance: +%.1f K, the heat says +%.1f K"), T - Air, Expected), std::abs(T - Air - Expected) < 1e-6);
	}
	// Cooling: from 500 C a disc cools faster at speed than standing, and never below the air.
	const FDSBrakeParams B = Brakes911();
	double Still = DS::CelsiusZero + 500.0, Moving = Still;
	for (int i = 0; i < 15000; ++i)
	{
		Still = StepDiscTemperature(B, 0, Still, 0.0, 0.0, Air, 0.002);
		Moving = StepDiscTemperature(B, 0, Moving, 0.0, 100.0 / 3.6, Air, 0.002);
	}
	AddInfo(FString::Printf(TEXT("30 s after 500 C: %.0f C standing, %.0f C at 100 km/h"), Still - DS::CelsiusZero, Moving - DS::CelsiusZero));
	TestTrue(TEXT("cools faster in the airflow"), Moving < Still && Still < DS::CelsiusZero + 500.0);
	TestTrue(TEXT("not below the air"), Moving > Air);
	return true;
}
