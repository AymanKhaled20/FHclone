#include "Misc/AutomationTest.h"

#include "Sim/Chassis/DSBrakeModulator.h"

#include <cmath>

// Phase 5.5: the modulator's valves and the aids' arbitration (Sim/Chassis/DSBrakeModulator.h).
// Docs/Physics/12-chassis.md.

namespace
{
	using namespace DS;

	constexpr double Dt = 0.002;

	FDSBrakeRequest Valve(EDSBrakeValve V, double Target = -1.0) { return { true, V, Target }; }

	// Seconds until Pressure passes Level (rising if Level is above the start), or -1 within MaxTime.
	double TimeTo(const FDSBrakeParams& P, double& Pressure, double Master, const FDSBrakeRequest& R, double Level, double MaxTime = 2.0)
	{
		const bool bUp = Level > Pressure;
		for (double T = Dt; T < MaxTime; T += Dt)
		{
			Pressure = StepModulatorChannel(P, Pressure, Master, R, Dt);
			if (bUp ? Pressure >= Level : Pressure <= Level) { return T; }
		}
		return -1.0;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSBrakeModulatorValvesTest, "DriveSim.Unit.BrakeModulator.Valves", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSBrakeModulatorValvesTest::RunTest(const FString&)
{
	const FDSBrakeParams P;
	const double Full = 120e5;

	// Apply without an aid is the line as 5.4 built it: 63 % of a step in the lag.
	double Pr = 0.0;
	const double Rise = TimeTo(P, Pr, Full, FDSBrakeRequest(), (1.0 - std::exp(-1.0)) * Full);
	TestTrue(*FString::Printf(TEXT("apply: 63 %% in %.3f s (lag %.3f s)"), Rise, P.PressureLag), std::abs(Rise - P.PressureLag) < 1.5 * Dt);

	// Hold keeps the pressure with the pedal still down...
	Pr = 80e5;
	for (int i = 0; i < 500; ++i) { Pr = StepModulatorChannel(P, Pr, Full, Valve(EDSBrakeValve::Hold), Dt); }
	TestEqual(TEXT("hold: unchanged for a second"), Pr, 80e5);
	// ...but the inlet's check valve lets it back when the driver lifts.
	const double Lifted = StepModulatorChannel(P, 80e5, 0.0, Valve(EDSBrakeValve::Hold), 0.05);
	TestTrue(*FString::Printf(TEXT("hold: the driver lifting releases it (%.0f bar)"), Lifted * 1e-5), Lifted < 40e5);

	// Dump: from 120 bar to under 1 bar within six lags (ln 120 = 4.8), never below its target, never up.
	Pr = Full;
	const double Drop = TimeTo(P, Pr, Full, Valve(EDSBrakeValve::Dump), 1e5);
	TestTrue(*FString::Printf(TEXT("dump: 120 to 1 bar in %.3f s (lag %.3f s)"), Drop, P.DumpLag), Drop > 0.0 && Drop < 6.0 * P.DumpLag);
	TestTrue(TEXT("dump is faster than apply"), P.DumpLag < P.PressureLag);
	Pr = Full;
	for (int i = 0; i < 500; ++i) { Pr = StepModulatorChannel(P, Pr, Full, Valve(EDSBrakeValve::Dump, 50e5), Dt); }
	TestTrue(*FString::Printf(TEXT("dump to 50 bar stops there (%.2f bar)"), Pr * 1e-5), std::abs(Pr - 50e5) < 1.0);
	TestEqual(TEXT("dump never raises"), StepModulatorChannel(P, 10e5, Full, Valve(EDSBrakeValve::Dump, 50e5), Dt), 10e5);

	// Boost: the pump builds at its rate with the pedal up, to its target or its relief valve.
	Pr = 0.0;
	const double Build = TimeTo(P, Pr, 0.0, Valve(EDSBrakeValve::Boost, 30e5), 30e5);
	TestTrue(*FString::Printf(TEXT("boost: 0 to 30 bar in %.3f s at %.0f bar/s"), Build, P.BoostRate * 1e-5), std::abs(Build - 30e5 / P.BoostRate) < 1.5 * Dt);
	for (int i = 0; i < 100; ++i) { Pr = StepModulatorChannel(P, Pr, 0.0, Valve(EDSBrakeValve::Boost, 30e5), Dt); }
	TestEqual(TEXT("boost holds its target"), Pr, 30e5);
	Pr = 0.0;
	for (int i = 0; i < 2000; ++i) { Pr = StepModulatorChannel(P, Pr, 0.0, Valve(EDSBrakeValve::Boost), Dt); }
	TestEqual(TEXT("boost without a target: the relief valve"), Pr, P.MaxBoostPressure);

	// Apply to a target: an aid's reapply rises with the line and stops at its target or the pedal's, whichever is lower.
	Pr = 20e5;
	for (int i = 0; i < 500; ++i) { Pr = StepModulatorChannel(P, Pr, Full, Valve(EDSBrakeValve::Apply, 60e5), Dt); }
	TestTrue(*FString::Printf(TEXT("apply to 60 bar (%.2f)"), Pr * 1e-5), std::abs(Pr - 60e5) < 1.0);
	Pr = 20e5;
	for (int i = 0; i < 500; ++i) { Pr = StepModulatorChannel(P, Pr, 40e5, Valve(EDSBrakeValve::Apply, 60e5), Dt); }
	TestTrue(*FString::Printf(TEXT("apply to 60 bar with 40 at the pedal (%.2f)"), Pr * 1e-5), std::abs(Pr - 40e5) < 1.0);
	TestEqual(TEXT("an apply target under the caliper holds"), StepModulatorChannel(P, 80e5, Full, Valve(EDSBrakeValve::Apply, 60e5), Dt), 80e5);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSBrakeModulatorArbitrationTest, "DriveSim.Unit.BrakeModulator.Arbitration", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSBrakeModulatorArbitrationTest::RunTest(const FString&)
{
	FDSBrakeRequests R;
	TestTrue(TEXT("no request: the driver"), R.Winner(FL) == EDSBrakeClient::Driver);
	R.RequestChannel(FL, EDSBrakeClient::TCS, EDSBrakeValve::Boost, 20e5);
	R.RequestChannel(FL, EDSBrakeClient::ABS, EDSBrakeValve::Dump);
	R.RequestChannel(FL, EDSBrakeClient::EBD, EDSBrakeValve::Hold);
	TestTrue(TEXT("ABS over EBD and TCS"), R.Winner(FL) == EDSBrakeClient::ABS && R.Get(FL, R.Winner(FL)).Valve == EDSBrakeValve::Dump);
	R.RequestChannel(FL, EDSBrakeClient::ESC, EDSBrakeValve::Boost, 50e5);
	TestTrue(TEXT("ESC over all"), R.Winner(FL) == EDSBrakeClient::ESC && R.Get(FL, EDSBrakeClient::ESC).TargetPressure == 50e5);
	TestTrue(TEXT("the other channels are the driver's"), R.Winner(FR) == EDSBrakeClient::Driver && R.Winner(RR) == EDSBrakeClient::Driver);
	R.RequestChannel(RL, EDSBrakeClient::Driver, EDSBrakeValve::Dump);
	R.RequestChannel(7, EDSBrakeClient::ABS, EDSBrakeValve::Dump);
	TestTrue(TEXT("the driver and bad wheels are not requests"), R.Winner(RL) == EDSBrakeClient::Driver);
	R.Clear(FL);
	TestTrue(TEXT("cleared"), R.Winner(FL) == EDSBrakeClient::Driver);
	return true;
}
