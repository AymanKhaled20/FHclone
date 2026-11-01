#include "Dom/JsonObject.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Sim/DSUnits.h"
#include "Sim/Powertrain/DSEngine.h"

#include <cmath>

using namespace DS;
using DS::Units::RadSToRpm;
using DS::Units::RpmToRadS;

namespace
{
	constexpr double Dt = 1.0 / 2000.0; // the powertrain substep

	// The 992.2's engine from Data/Vehicles: the cited torque curve, displacement and maximum speed.
	bool LoadEngineSpec(FAutomationTestBase& Test, FDSEngineSpec& Out)
	{
		FString Text;
		const FString Path = FPaths::ProjectDir() / TEXT("Data/Vehicles/porsche_911_carrera_992_2.json");
		TSharedPtr<FJsonObject> Root;
		if (!FFileHelper::LoadFileToString(Text, *Path) || !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root)
		{
			Test.AddError(TEXT("cannot read the vehicle data"));
			return false;
		}
		const TSharedPtr<FJsonObject> Engine = Root->GetObjectField(TEXT("engine"));
		const TSharedPtr<FJsonObject> Curve = Engine->GetObjectField(TEXT("torque_curve"));
		for (const TSharedPtr<FJsonValue>& V : Curve->GetArrayField(TEXT("x"))) { Out.CurveRpm.push_back(V->AsNumber()); }
		for (const TSharedPtr<FJsonValue>& V : Curve->GetArrayField(TEXT("y"))) { Out.CurveNm.push_back(V->AsNumber()); }
		Out.DisplacementM3 = Engine->GetObjectField(TEXT("displacement"))->GetNumberField(TEXT("value")) * 1e-6;
		Out.MaxRpm = Engine->GetObjectField(TEXT("max_rpm"))->GetNumberField(TEXT("value"));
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

	FDSEngineInputs Pedal(double X)
	{
		FDSEngineInputs In;
		In.Pedal = X;
		return In;
	}

	// Rises into the limiter per second of a run at full pedal against a reflected inertia and drag (Nm per rad/s).
	double LimiterFrequency(const FDSEngineParams& Base, double ExtraInertia, double Drag)
	{
		FDSEngineParams P = Base;
		P.Inertia += ExtraInertia;
		FDSEngineState S = Running(RadSToRpm(P.RedlineSpeed) - 400.0);
		int Cuts = 0;
		bool bWasCut = false;
		const int Steps = static_cast<int>(2.0 / Dt);
		for (int i = 0; i < Steps; ++i)
		{
			const FDSEngineOutput Out = StepEngine(P, S, Pedal(1.0), Drag * S.Omega, Dt);
			if (i * Dt > 0.5 && Out.bFuelCut && !bWasCut) { ++Cuts; }
			bWasCut = Out.bFuelCut;
		}
		return Cuts / 1.5;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSEngineDynoTest, "DriveSim.Unit.Engine.Dyno",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSEngineDynoTest::RunTest(const FString& Parameters)
{
	FDSEngineSpec Spec;
	if (!LoadEngineSpec(*this, Spec)) { return false; }
	const FDSEngineParams P = MakeEngineParams(Spec);
	TestEqual(TEXT("parameters are usable"), FString(CheckEngineParams(P)), FString());

	// Held at each published speed (outside the limiter's soft cut), full pedal: the brake torque is the curve.
	for (size_t i = 0; i < Spec.CurveRpm.size(); ++i)
	{
		if (Spec.CurveRpm[i] > Spec.MaxRpm - 100.0) { continue; }
		const double T = EvaluateEngine(P, Running(Spec.CurveRpm[i]), Pedal(1.0), Dt).Torque;
		AddInfo(FString::Printf(TEXT("%.0f rpm: %.1f Nm (curve %.0f)"), Spec.CurveRpm[i], T, Spec.CurveNm[i]));
		TestTrue(FString::Printf(TEXT("brake torque at %.0f rpm within 3 %%"), Spec.CurveRpm[i]), std::abs(T - Spec.CurveNm[i]) <= 0.03 * Spec.CurveNm[i]);
	}

	// Closed pedal with fuel cut: engine braking of a 3 l engine, tens of Nm, growing with speed.
	const double Brake3000 = EvaluateEngine(P, Running(3000.0), Pedal(0.0), Dt).Torque;
	FDSEngineState S6000 = Running(6000.0);
	S6000.bOverrunCut = true;
	const double Brake6000 = EvaluateEngine(P, S6000, Pedal(0.0), Dt).Torque;
	AddInfo(FString::Printf(TEXT("engine braking: %.1f Nm at 3000 rpm, %.1f Nm at 6000 rpm"), Brake3000, Brake6000));
	TestTrue(TEXT("engine braking at 3000 rpm is 40-90 Nm"), Brake3000 < -40.0 && Brake3000 > -90.0);
	TestTrue(TEXT("engine braking grows with speed"), Brake6000 < Brake3000);

	// Part pedal: torque rises with pedal at every speed, and a small pedal gives more at low speed (plate law).
	for (double Rpm : { 1500.0, 3000.0, 6000.0 })
	{
		double Last = -1e9;
		for (double X : { 0.1, 0.25, 0.5, 0.75, 1.0 })
		{
			const double T = EvaluateEngine(P, Running(Rpm), Pedal(X), Dt).Torque;
			TestTrue(FString::Printf(TEXT("torque rises with pedal at %.0f rpm, pedal %.2f"), Rpm, X), T > Last);
			Last = T;
		}
	}
	const double Share1500 = EvaluateEngine(P, Running(1500.0), Pedal(0.25), Dt).Torque / FullLoadTorque(P, RpmToRadS(1500.0));
	const double Share6000 = EvaluateEngine(P, Running(6000.0), Pedal(0.25), Dt).Torque / FullLoadTorque(P, RpmToRadS(6000.0));
	AddInfo(FString::Printf(TEXT("quarter pedal: %.0f %% of full load at 1500 rpm, %.0f %% at 6000 rpm"), 100.0 * Share1500, 100.0 * Share6000));
	TestTrue(TEXT("quarter pedal fills more of the curve at low speed"), Share1500 > Share6000 + 0.2);

	// ECU overrides: a full spark cut leaves only losses; a throttle limit caps the torque.
	FDSEngineInputs Cut = Pedal(1.0);
	Cut.SparkCut = 1.0;
	TestTrue(TEXT("full spark cut gives no drive"), EvaluateEngine(P, Running(4000.0), Cut, Dt).Torque < 0.0);
	FDSEngineInputs Limited = Pedal(1.0);
	Limited.ThrottleLimit = 0.3;
	TestTrue(TEXT("throttle limit caps the torque"), EvaluateEngine(P, Running(4000.0), Limited, Dt).Torque < 0.6 * FullLoadTorque(P, RpmToRadS(4000.0)));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSEngineFreeRevTest, "DriveSim.Unit.Engine.FreeRev",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSEngineFreeRevTest::RunTest(const FString& Parameters)
{
	FDSEngineSpec Spec;
	if (!LoadEngineSpec(*this, Spec)) { return false; }
	const FDSEngineParams P = MakeEngineParams(Spec);

	// Simulated free rev 1000 -> 7000 rpm at full pedal.
	FDSEngineState S = Running(1000.0);
	double Time = 0.0;
	while (S.Omega < RpmToRadS(7000.0) && Time < 5.0)
	{
		StepEngine(P, S, Pedal(1.0), 0.0, Dt);
		Time += Dt;
	}

	// Analytical: t = integral of I / T(w) dw over the same speeds.
	double Expected = 0.0;
	const int N = 20000;
	const double W0 = RpmToRadS(1000.0), W1 = RpmToRadS(7000.0), Dw = (W1 - W0) / N;
	for (int i = 0; i < N; ++i)
	{
		const double T = EvaluateEngine(P, Running(RadSToRpm(W0 + (i + 0.5) * Dw)), Pedal(1.0), Dt).Torque;
		Expected += P.Inertia / T * Dw;
	}
	AddInfo(FString::Printf(TEXT("free rev 1000-7000 rpm: %.3f s simulated, %.3f s analytical (I = %.2f kg m2)"), Time, Expected, P.Inertia));
	TestTrue(TEXT("free rev time matches the inertia within 2 %"), std::abs(Time - Expected) <= 0.02 * Expected);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSEngineIdleTest, "DriveSim.Unit.Engine.Idle",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSEngineIdleTest::RunTest(const FString& Parameters)
{
	FDSEngineSpec Spec;
	if (!LoadEngineSpec(*this, Spec)) { return false; }
	const FDSEngineParams P = MakeEngineParams(Spec);

	// Start: ignition and starter from rest. It cranks for the crank time, fires, and settles at idle.
	{
		FDSEngineState S;
		FDSEngineInputs In;
		In.bStarter = true;
		double FiredAt = -1.0;
		for (int i = 0; i < static_cast<int>(3.0 / Dt); ++i)
		{
			StepEngine(P, S, In, 0.0, Dt);
			if (S.bRunning && FiredAt < 0.0) { FiredAt = i * Dt; }
		}
		AddInfo(FString::Printf(TEXT("start: fired at %.2f s, %.0f rpm after 3 s"), FiredAt, RadSToRpm(S.Omega)));
		TestTrue(TEXT("fires after cranking 0.6-1.0 s"), FiredAt >= 0.6 && FiredAt <= 1.0);
		TestTrue(TEXT("settles at idle +-30 rpm"), std::abs(RadSToRpm(S.Omega) - Spec.IdleRpm) <= 30.0);
	}

	// Idle with the A/C (10 Nm) switched on at 2 s and off at 4 s: holds 800 +-30 rpm throughout.
	{
		FDSEngineState S = Running(Spec.IdleRpm);
		double Min = 1e9, Max = 0.0;
		for (int i = 0; i < static_cast<int>(6.0 / Dt); ++i)
		{
			const double T = i * Dt;
			FDSEngineInputs In;
			In.AccessoryLoad = (T >= 2.0 && T < 4.0) ? 10.0 : 0.0;
			StepEngine(P, S, In, 0.0, Dt);
			if (T > 1.0) { Min = std::min(Min, RadSToRpm(S.Omega)); Max = std::max(Max, RadSToRpm(S.Omega)); }
		}
		AddInfo(FString::Printf(TEXT("idle with A/C toggled: %.0f-%.0f rpm"), Min, Max));
		TestTrue(TEXT("idle holds 800 +-30 rpm"), Min >= Spec.IdleRpm - 30.0 && Max <= Spec.IdleRpm + 30.0);
	}

	// Lift-off from 4000 rpm: overrun fuel cut, then fuel returns and the engine catches idle without stalling.
	{
		FDSEngineState S = Running(4000.0);
		bool bCut = false;
		for (int i = 0; i < static_cast<int>(4.0 / Dt); ++i)
		{
			StepEngine(P, S, Pedal(0.0), 0.0, Dt);
			bCut = bCut || S.bOverrunCut;
		}
		TestTrue(TEXT("lift-off cuts fuel"), bCut);
		TestTrue(TEXT("still running after the lift-off"), S.bRunning);
		TestTrue(TEXT("back at idle after the lift-off"), std::abs(RadSToRpm(S.Omega) - Spec.IdleRpm) <= 30.0);
	}

	// Lugged at idle (a locked clutch pulling 150 Nm): it stalls, and the stalled engine runs down to rest.
	{
		FDSEngineState S = Running(Spec.IdleRpm);
		bool bStalled = false;
		for (int i = 0; i < static_cast<int>(1.0 / Dt); ++i) { bStalled = StepEngine(P, S, Pedal(0.0), 150.0, Dt).bStalled || bStalled; }
		TestTrue(TEXT("lugged engine stalls"), bStalled && !S.bRunning);
		for (int i = 0; i < static_cast<int>(3.0 / Dt); ++i) { StepEngine(P, S, Pedal(1.0), 0.0, Dt); }
		TestTrue(TEXT("a stalled engine gives no drive and runs down"), S.Omega < 1.0);
	}

	// Just fired, not yet up to idle, and a clutch drags it down: it stalls rather than sit "running" at 0 rpm,
	// so the starter can crank it again.
	{
		FDSEngineState S = Running(250.0);
		S.bRunUp = false;
		bool bStalled = false;
		for (int i = 0; i < static_cast<int>(0.5 / Dt); ++i) { bStalled = StepEngine(P, S, Pedal(0.0), 300.0, Dt).bStalled || bStalled; }
		TestTrue(*FString::Printf(TEXT("a freshly fired engine dragged down stalls (%.0f rpm)"), RadSToRpm(S.Omega)), bStalled && !S.bRunning);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSEngineLimiterTest, "DriveSim.Unit.Engine.Limiter",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSEngineLimiterTest::RunTest(const FString& Parameters)
{
	FDSEngineSpec Spec;
	if (!LoadEngineSpec(*this, Spec)) { return false; }
	const FDSEngineParams P = MakeEngineParams(Spec);

	// Free rev into the limiter: the speed bounces under the redline, never far over it.
	FDSEngineState S = Running(6500.0);
	double Max = 0.0;
	for (int i = 0; i < static_cast<int>(2.0 / Dt); ++i)
	{
		StepEngine(P, S, Pedal(1.0), 0.0, Dt);
		if (i * Dt > 0.5) { Max = std::max(Max, RadSToRpm(S.Omega)); }
	}
	AddInfo(FString::Printf(TEXT("limiter peak %.0f rpm"), Max));
	TestTrue(TEXT("limiter holds within 50 rpm over the redline"), Max <= Spec.MaxRpm + 50.0);

	// Bounce frequency: free, and in 3rd with the car behind it (reflected ~3 kg m2; ~45 Nm of road load at the crank).
	const double Free = LimiterFrequency(P, 0.0, 0.0);
	const double InGear = LimiterFrequency(P, 3.0, 0.06);
	AddInfo(FString::Printf(TEXT("limiter bounce: %.1f Hz free, %.1f Hz in gear"), Free, InGear));
	TestTrue(TEXT("free-rev bounce 10-30 Hz"), Free >= 10.0 && Free <= 30.0);
	TestTrue(TEXT("in-gear bounce 10-20 Hz"), InGear >= 10.0 && InGear <= 20.0);

	// A money shift drives the crank past the redline: recorded as over-rev for the damage model.
	FDSEngineState Driven = Running(7000.0);
	for (int i = 0; i < static_cast<int>(0.2 / Dt); ++i) { StepEngine(P, Driven, Pedal(0.0), -400.0, Dt); }
	AddInfo(FString::Printf(TEXT("driven to %.0f rpm: over-rev severity %.3f"), RadSToRpm(Driven.Omega), OverRevSeverity(P, Driven)));
	TestTrue(TEXT("over-rev is recorded"), OverRevSeverity(P, Driven) > 0.0);
	TestEqual(TEXT("no over-rev on the limiter"), OverRevSeverity(P, S), 0.0);
	return true;
}
