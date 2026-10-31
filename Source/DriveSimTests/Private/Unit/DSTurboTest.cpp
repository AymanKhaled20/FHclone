#include "Dom/JsonObject.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Sim/DSUnits.h"
#include "Sim/Powertrain/DSEngine.h"
#include "Sim/Powertrain/DSTurbo.h"

#include <algorithm>
#include <cmath>

using namespace DS;
using DS::Units::RpmToRadS;

// Phase 4.3: the 992.2's twin turbo against Plans/PhasePlans/Phase-04-Powertrain.md (spool lag, steady boost,
// wastegate, overboost, blow-off) and its effect on the engine's torque.

namespace
{
	constexpr double Dt = 1.0 / 500.0;

	bool LoadCar(FAutomationTestBase& Test, FDSEngineParams& Engine, FDSTurboParams& Turbo)
	{
		FString Text;
		TSharedPtr<FJsonObject> Root;
		if (!FFileHelper::LoadFileToString(Text, *(FPaths::ProjectDir() / TEXT("Data/Vehicles/porsche_911_carrera_992_2.json")))
			|| !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root)
		{
			Test.AddError(TEXT("cannot read the vehicle data"));
			return false;
		}
		const TSharedPtr<FJsonObject> E = Root->GetObjectField(TEXT("engine"));
		FDSEngineSpec Spec;
		for (const TSharedPtr<FJsonValue>& V : E->GetObjectField(TEXT("torque_curve"))->GetArrayField(TEXT("x"))) { Spec.CurveRpm.push_back(V->AsNumber()); }
		for (const TSharedPtr<FJsonValue>& V : E->GetObjectField(TEXT("torque_curve"))->GetArrayField(TEXT("y"))) { Spec.CurveNm.push_back(V->AsNumber()); }
		Spec.DisplacementM3 = E->GetObjectField(TEXT("displacement"))->GetNumberField(TEXT("value")) * 1e-6;
		Spec.MaxRpm = E->GetObjectField(TEXT("max_rpm"))->GetNumberField(TEXT("value"));
		Engine = MakeEngineParams(Spec);
		std::vector<double> Rpm, Bar;
		for (const TSharedPtr<FJsonValue>& V : E->GetObjectField(TEXT("boost_curve"))->GetArrayField(TEXT("x"))) { Rpm.push_back(V->AsNumber()); }
		for (const TSharedPtr<FJsonValue>& V : E->GetObjectField(TEXT("boost_curve"))->GetArrayField(TEXT("y"))) { Bar.push_back(V->AsNumber()); }
		Turbo = MakeTurboParams(Rpm, Bar);
		return true;
	}

	FDSEngineState Running(double Rpm)
	{
		FDSEngineState S;
		S.Omega = RpmToRadS(Rpm);
		S.bRunning = true;
		S.bRunUp = true;
		return S;
	}

	// One step of the engine on the turbo's current boost, then the turbo on what the engine burned.
	FDSEngineOutput StepBoth(const FDSEngineParams& E, const FDSTurboParams& T, FDSTurboState& S, double Rpm, double Pedal,
		bool bOverboost = false, FDSTurboOutput* TurboOut = nullptr)
	{
		const double W = RpmToRadS(Rpm);
		FDSEngineInputs In;
		In.Pedal = Pedal;
		In.LoadGain = OverboostGain(T, S, W, bOverboost);
		In.LoadLimit = BoostLoadLimit(T, S, W);
		const FDSEngineOutput Out = EvaluateEngine(E, Running(Rpm), In, Dt);
		const FDSTurboOutput TO = StepTurbo(T, S, W, Out.DemandLoad, Out.Load, bOverboost, Dt);
		if (TurboOut) { *TurboOut = TO; }
		return Out;
	}

	// Seconds from a cruise (no boost) to 90 % of the steady boost, flat out with the engine held at Rpm.
	double SpoolTime(const FDSEngineParams& E, const FDSTurboParams& T, double Rpm)
	{
		FDSTurboState S;
		const double Goal = 0.9 * FullLoadBoost(T, RpmToRadS(Rpm));
		for (int i = 0; i < 5000; ++i)
		{
			StepBoth(E, T, S, Rpm, 1.0);
			if (S.Boost >= Goal) { return (i + 1) * Dt; }
		}
		return 1e9;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTurboLagTest, "DriveSim.Unit.Turbo.Lag", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSTurboLagTest::RunTest(const FString&)
{
	FDSEngineParams E;
	FDSTurboParams T;
	if (!LoadCar(*this, E, T)) { return false; }
	TestEqual(TEXT("turbo data is valid"), FString(CheckTurboParams(T)), FString());

	const double T2000 = SpoolTime(E, T, 2000.0), T4500 = SpoolTime(E, T, 4500.0);
	AddInfo(FString::Printf(TEXT("90 %% boost: %.2f s from 2000 rpm, %.2f s from 4500 rpm"), T2000, T4500));
	TestTrue(*FString::Printf(TEXT("2000 rpm spools in 0.5-1.0 s (%.2f)"), T2000), T2000 >= 0.5 && T2000 <= 1.0);
	TestTrue(*FString::Printf(TEXT("4500 rpm spools much quicker (%.2f vs %.2f)"), T4500, T2000), T4500 < 0.6 * T2000);

	// The lag is in the torque: the first instant of a full-throttle step at 3000 rpm makes roughly what the
	// atmosphere alone fills, and the full curve once spooled.
	FDSTurboState S;
	const double First = StepBoth(E, T, S, 3000.0, 1.0).Torque;
	for (int i = 0; i < 2500; ++i) { StepBoth(E, T, S, 3000.0, 1.0); }
	const double Spooled = StepBoth(E, T, S, 3000.0, 1.0).Torque;
	const double Full = FullLoadTorque(E, RpmToRadS(3000.0));
	AddInfo(FString::Printf(TEXT("3000 rpm flat out: %.0f Nm at once, %.0f Nm spooled (curve %.0f Nm)"), First, Spooled, Full));
	TestTrue(*FString::Printf(TEXT("no boost at first: under 60 %% of the curve (%.0f Nm)"), First), First < 0.6 * Full);
	TestTrue(*FString::Printf(TEXT("spooled: the curve within 1 %% (%.0f Nm)"), Spooled), std::abs(Spooled - Full) < 0.01 * Full);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTurboSteadyTest, "DriveSim.Unit.Turbo.Wastegate", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSTurboSteadyTest::RunTest(const FString&)
{
	FDSEngineParams E;
	FDSTurboParams T;
	if (!LoadCar(*this, E, T)) { return false; }

	// Steady flat out: the wastegate holds the map.
	for (const double Rpm : { 2500.0, 4000.0, 6500.0 })
	{
		FDSTurboState S;
		for (int i = 0; i < 2500; ++i) { StepBoth(E, T, S, Rpm, 1.0); }
		const double Map = FullLoadBoost(T, RpmToRadS(Rpm));
		TestTrue(*FString::Printf(TEXT("%.0f rpm steady boost %.3f bar = map %.3f +- 0.02"), Rpm, S.Boost, Map), std::abs(S.Boost - Map) <= 0.02);
	}

	// A light cruise stays below the atmosphere: no boost, and nothing held back by the turbo.
	{
		FDSTurboState S;
		FDSEngineOutput Out;
		for (int i = 0; i < 2500; ++i) { Out = StepBoth(E, T, S, 2500.0, 0.15); }
		TestTrue(*FString::Printf(TEXT("light cruise: no boost (%.3f bar)"), S.Boost), S.Boost < 0.01);
		TestTrue(TEXT("light cruise: the turbo does not limit the charge"), Out.Load == Out.DemandLoad);
	}

	// Overboost: +0.1 bar for 10 s at full load, then back to the map; ready again after backing off.
	{
		FDSTurboState S;
		const double Map = FullLoadBoost(T, RpmToRadS(4000.0));
		FDSEngineOutput Out;
		for (int i = 0; i < 2500; ++i) { Out = StepBoth(E, T, S, 4000.0, 1.0, true); }
		TestTrue(*FString::Printf(TEXT("overboost holds map + 0.1 bar (%.3f)"), S.Boost), std::abs(S.Boost - (Map + 0.1)) <= 0.02);
		TestTrue(*FString::Printf(TEXT("overboost adds torque (%.0f Nm)"), Out.Torque), Out.Torque > 1.03 * FullLoadTorque(E, RpmToRadS(4000.0)));
		for (int i = 0; i < 3500; ++i) { StepBoth(E, T, S, 4000.0, 1.0, true); }
		TestTrue(*FString::Printf(TEXT("after 12 s back on the map (%.3f)"), S.Boost), std::abs(S.Boost - Map) <= 0.02);
		for (int i = 0; i < 100; ++i) { StepBoth(E, T, S, 4000.0, 0.1, true); }
		TestTrue(TEXT("backing off rearms the overboost"), S.OverboostUsed == 0.0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTurboBlowOffTest, "DriveSim.Unit.Turbo.BlowOff", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSTurboBlowOffTest::RunTest(const FString&)
{
	FDSEngineParams E;
	FDSTurboParams T;
	if (!LoadCar(*this, E, T)) { return false; }

	// Lift from full boost: one blow-off event, and the charge vents within a few tenths.
	FDSTurboState S;
	for (int i = 0; i < 2500; ++i) { StepBoth(E, T, S, 4000.0, 1.0); }
	int Events = 0;
	double Intensity = 0.0, VentedAt = -1.0;
	for (int i = 0; i < 500; ++i)
	{
		FDSTurboOutput TO;
		StepBoth(E, T, S, 4000.0, 0.0, false, &TO);
		if (TO.BlowOff > 0.0) { ++Events; Intensity = TO.BlowOff; }
		if (VentedAt < 0.0 && S.Boost < 0.1) { VentedAt = (i + 1) * Dt; }
	}
	AddInfo(FString::Printf(TEXT("lift at 0.9 bar: %d blow-off, intensity %.2f, vented below 0.1 bar in %.2f s"), Events, Intensity, VentedAt));
	TestEqual(TEXT("one blow-off on the lift"), Events, 1);
	TestTrue(TEXT("full-boost lift blows off hard"), Intensity > 0.9);
	TestTrue(*FString::Printf(TEXT("vented within 0.3 s (%.2f)"), VentedAt), VentedAt > 0.0 && VentedAt < 0.3);

	// A lift from little boost (under 0.3 bar) does not blow off.
	FDSTurboState Low;
	int LowEvents = 0;
	for (int i = 0; i < 2500; ++i) { StepBoth(E, T, Low, 4000.0, 0.38); }
	const double PreLift = Low.Boost;
	for (int i = 0; i < 500; ++i)
	{
		FDSTurboOutput TO;
		StepBoth(E, T, Low, 4000.0, 0.0, false, &TO);
		LowEvents += TO.BlowOff > 0.0 ? 1 : 0;
	}
	TestTrue(*FString::Printf(TEXT("part-throttle boost is some but under 0.3 bar (%.2f)"), PreLift), PreLift > 0.05 && PreLift < 0.3);
	TestEqual(TEXT("no blow-off below 0.3 bar"), LowEvents, 0);
	return true;
}
