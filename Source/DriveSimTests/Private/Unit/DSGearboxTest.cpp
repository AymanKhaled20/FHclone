#include "Misc/AutomationTest.h"
#include "Sim/DSUnits.h"
#include "Sim/Powertrain/DSClutch.h"
#include "Sim/Powertrain/DSEngine.h"
#include "Sim/Powertrain/DSGearbox.h"

#include <cmath>

using namespace DS;
using DS::Units::RpmToRadS;

// Phase 4.4: the clutch coupling, the gear ratios and the PDK's shift logic against
// Plans/PhasePlans/Phase-04-Powertrain.md, without a car.

namespace
{
	// The 992.2's gearbox and engine (Docs/Reference/911-carrera-992-2.md).
	FDSGearboxParams Pdk() { return MakeGearboxParams({ 4.89, 3.17, 2.15, 1.56, 1.18, 0.94, 0.76, 0.61 }, 3.99, 3.39 * 0.92, 0.88, 450.0); }

	FDSEngineParams Flat6()
	{
		FDSEngineSpec Spec;
		Spec.CurveRpm = { 1000, 1500, 2000, 5000, 6500, 7500 };
		Spec.CurveNm = { 200, 300, 450, 450, 426, 340 };
		Spec.DisplacementM3 = 0.002981;
		Spec.MaxRpm = 7500.0;
		return MakeEngineParams(Spec);
	}

	// Gearbox inputs in a gear at an engine speed (the axle speed that gives it).
	FDSGearboxInputs At(const FDSGearboxParams& P, int Gear, double Rpm, double Pedal)
	{
		FDSGearboxInputs In;
		In.Pedal = Pedal;
		In.EngineSpeed = RpmToRadS(Rpm);
		In.EngineTorque = 300.0 * Pedal;
		In.AxleSpeed = RpmToRadS(Rpm) / OverallRatio(P, Gear);
		In.Speed = In.AxleSpeed * 0.357;
		return In;
	}

	// A gearbox settled in a gear: locked, not shifting, long past its last shift.
	FDSGearboxState InGear(int Gear, const FDSGearboxInputs& In)
	{
		FDSGearboxState S;
		S.Gear = Gear;
		S.Locked = ClutchFor(Gear);
		S.PrevAxleSpeed = In.AxleSpeed;
		S.Mode = In.Mode;
		return S;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSGearboxRatiosTest, "DriveSim.Unit.Gearbox.Ratios", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSGearboxRatiosTest::RunTest(const FString&)
{
	const FDSGearboxParams P = Pdk();
	TestEqual(TEXT("gearbox data is valid"), FString(CheckGearboxParams(P)), FString());
	const double Re = 0.357;
	FString Line;
	for (int G = 1; G <= NumGears(P); ++G)
	{
		// rpm 2 pi Re / (60 ratio final drive)
		const double Formula = 7500.0 * 2.0 * Units::Pi * Re / (60.0 * P.GearRatios[G - 1] * P.FinalDrive);
		const double Model = GearSpeed(P, G, RpmToRadS(7500.0), Re);
		TestTrue(*FString::Printf(TEXT("gear %d: %.2f m/s = formula %.2f"), G, Model, Formula), std::abs(Model - Formula) < 1e-9);
		Line += FString::Printf(TEXT(" %d: %.0f"), G, Units::MsToKmh(Model));
	}
	AddInfo(TEXT("km/h at the 7500 rpm redline:") + Line);
	TestTrue(TEXT("reverse turns the axle backwards"), OverallRatio(P, -1) < 0.0);
	TestTrue(TEXT("neutral is no ratio"), OverallRatio(P, 0) == 0.0);
	TestTrue(TEXT("odd gears on clutch 0, even and reverse on clutch 1"),
		ClutchFor(1) == 0 && ClutchFor(7) == 0 && ClutchFor(2) == 1 && ClutchFor(8) == 1 && ClutchFor(-1) == 1);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSClutchCouplingTest, "DriveSim.Unit.Gearbox.Clutch", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSClutchCouplingTest::RunTest(const FString&)
{
	constexpr double H = 1.0 / 2000.0, Ie = 0.2, Ratio = 10.0;
	// The axle as a big inertia (the car on its tyres): its speed rises by H / I per Nm.
	const double Wa = 30.0;
	FDSAxleResponse Axle;
	Axle.Omega0 = Wa;
	Axle.Gain = H / 400.0;

	// Locked with room to spare: both sides end the substep at the same speed.
	{
		const FDSClutchLink L[2] = { { Ratio, 700.0, 0.9 }, {} };
		const FDSCouplingResult R = SolveClutchCoupling(L, 0, Ratio * Wa, Wa, 300.0, Ie, Axle, H);
		const double WaNew = Axle.Omega0 + Axle.Gain * R.AxleTorque;
		FRadPerSec WeNew = 0.0;
		const int Locked = FinishClutchCoupling(L, R, Ratio * Wa, Wa, WaNew, 300.0, Ie, H, WeNew);
		const double Free = Ratio * Wa + H * (300.0 - R.ClutchTorque[0]) / Ie;
		TestTrue(*FString::Printf(TEXT("stays locked carrying %.1f Nm"), R.ClutchTorque[0]), Locked == 0 && R.Locked == 0);
		TestTrue(*FString::Printf(TEXT("the engine's own speed matches the axle's (%.6f vs %.6f)"), Free, Ratio * WaNew), std::abs(Free - Ratio * WaNew) < 1e-6);
		TestTrue(TEXT("the axle gets the torque less the gearbox's loss"), std::abs(R.AxleTorque - Ratio * 0.9 * R.ClutchTorque[0]) < 1e-9);
	}
	// Too little capacity: it slips, carrying its capacity in the slip's direction.
	{
		const FDSClutchLink L[2] = { { Ratio, 50.0, 0.9 }, {} };
		const FDSCouplingResult R = SolveClutchCoupling(L, 0, Ratio * Wa, Wa, 300.0, Ie, Axle, H);
		TestTrue(*FString::Printf(TEXT("slips at capacity (%.1f Nm)"), R.ClutchTorque[0]), R.Locked == -1 && std::abs(R.ClutchTorque[0] - 50.0) < 1e-9);
	}
	// Slipping towards lock: it locks on the substep the slip crosses zero, and stays locked (no chatter).
	{
		const FDSClutchLink L[2] = { {}, { Ratio, 400.0, 0.9 } };
		double We = Ratio * Wa + 5.0, AxleNow = Wa;
		int Locked = -1, Changes = 0, LockedAt = -1;
		for (int i = 0; i < 4000; ++i)
		{
			FDSAxleResponse A;
			A.Omega0 = AxleNow;
			A.Gain = Axle.Gain;
			const FDSCouplingResult R = SolveClutchCoupling(L, Locked, We, AxleNow, 150.0, Ie, A, H);
			const double AxleNew = A.Omega0 + A.Gain * R.AxleTorque;
			FRadPerSec WeNew = 0.0;
			const int Now = FinishClutchCoupling(L, R, We, AxleNow, AxleNew, 150.0, Ie, H, WeNew);
			if (Now != Locked)
			{
				++Changes;
				if (LockedAt < 0) { LockedAt = i; }
			}
			Locked = Now;
			We = WeNew;
			AxleNow = AxleNew;
		}
		AddInfo(FString::Printf(TEXT("5 rad/s of slip locked after %d substeps"), LockedAt + 1));
		TestTrue(TEXT("locks"), Locked == 1);
		TestEqual(TEXT("one change of state in 2 s: no chatter"), Changes, 1);
	}

	// Heat and fade: 100 kW of slip for 2 s.
	{
		const FDSClutchParams P = Pdk().Clutch;
		FDSClutchState S;
		for (int i = 0; i < 1000; ++i) { StepClutchHeat(P, S, 100e3, 0.002); }
		AddInfo(FString::Printf(TEXT("100 kW for 2 s: %.0f C"), S.Temperature));
		TestTrue(*FString::Printf(TEXT("about 200 kJ / 3 kJ/K warmer (%.0f C)"), S.Temperature), S.Temperature > 80.0 + 55.0 && S.Temperature < 80.0 + 70.0);
		S.Temperature = 400.0;
		TestTrue(TEXT("fades to the floor when cooked"), std::abs(ClutchFade(P, S) - P.FadeFloor) < 1e-9);
		S.Temperature = 100.0;
		TestTrue(TEXT("full friction when warm"), ClutchFade(P, S) == 1.0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSGearboxLogicTest, "DriveSim.Unit.Gearbox.ShiftLogic", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSGearboxLogicTest::RunTest(const FString&)
{
	const FDSGearboxParams P = Pdk();
	const FDSEngineParams E = Flat6();
	constexpr double Dt = 0.002;

	// Upshift at the map's speed for the pedal, held off in a corner.
	{
		FDSGearboxInputs In = At(P, 3, 4000.0, 0.3);
		FDSGearboxState S = InGear(3, In);
		StepGearbox(P, E, S, In, Dt);
		TestEqual(TEXT("upshifts at 4000 rpm on 30 % pedal (map 3560 rpm)"), S.NextGear, 4);
		In.LateralAccel = 5.0;
		S = InGear(3, In);
		StepGearbox(P, E, S, In, Dt);
		TestEqual(TEXT("holds the gear at 0.5 g lateral"), S.NextGear, 0);
		In = At(P, 3, 3000.0, 0.3);
		S = InGear(3, In);
		StepGearbox(P, E, S, In, Dt);
		TestEqual(TEXT("no upshift below the map"), S.NextGear, 0);
	}
	// Kick-down: flat out at 80 km/h in 6th it drops to a gear on the other shaft, below 75 % of the upshift speed.
	{
		const double Axle = Units::KmhToMs(80.0) / 0.357;
		FDSGearboxInputs In = At(P, 6, Units::RadSToRpm(Axle * OverallRatio(P, 6)), 1.0);
		FDSGearboxState S = InGear(6, In);
		StepGearbox(P, E, S, In, Dt);
		const double Rpm = Units::RadSToRpm(Axle * OverallRatio(P, S.NextGear));
		AddInfo(FString::Printf(TEXT("kick-down at 80 km/h from 6th: to %d at %.0f rpm"), S.NextGear, Rpm));
		TestTrue(*FString::Printf(TEXT("drops more than one gear, to the other shaft (to %d)"), S.NextGear), S.NextGear >= 2 && S.NextGear <= 4 && S.NextGear % 2 == 1);
		TestTrue(*FString::Printf(TEXT("lands under 75 %% of the 7200 rpm upshift (%.0f rpm)"), Rpm), Rpm < 0.75 * 7200.0);
	}
	// Protection: on the paddles at 120 km/h, 3rd -> 2nd would pass the redline + 200 rpm; 4th -> 3rd would not.
	{
		const double Axle = Units::KmhToMs(120.0) / 0.357;
		FDSGearboxInputs In = At(P, 3, Units::RadSToRpm(Axle * OverallRatio(P, 3)), 0.0);
		In.Mode = EDSGearboxMode::Manual;
		FDSGearboxState S = InGear(3, In);
		In.ShiftDowns = 1;
		StepGearbox(P, E, S, In, Dt);
		AddInfo(FString::Printf(TEXT("2nd at 120 km/h: %.0f rpm"), Units::RadSToRpm(Axle * OverallRatio(P, 2))));
		TestEqual(TEXT("refuses 3 -> 2 at 120 km/h"), S.NextGear, 0);
		In = At(P, 4, Units::RadSToRpm(Axle * OverallRatio(P, 4)), 0.0);
		In.Mode = EDSGearboxMode::Manual;
		S = InGear(4, In);
		In.ShiftDowns = 1;
		StepGearbox(P, E, S, In, Dt);
		TestEqual(TEXT("allows 4 -> 3"), S.NextGear, 3);
	}
	// A double tap on the paddles: the second press waits for the first shift, then takes the next gear.
	{
		FDSGearboxInputs In = At(P, 5, 3000.0, 0.0);
		In.Mode = EDSGearboxMode::Manual;
		FDSGearboxState S = InGear(5, In);
		In.ShiftDowns = 1;
		StepGearbox(P, E, S, In, Dt);
		In.ShiftDowns = 2;
		StepGearbox(P, E, S, In, Dt);
		TestTrue(TEXT("the second press waits while 5 -> 4 runs"), S.NextGear == 4 && S.ShiftDowns == 1);
		S.Locked = ClutchFor(4);
		StepGearbox(P, E, S, In, Dt);
		TestTrue(*FString::Printf(TEXT("then 4 -> 3 starts (gear %d, next %d)"), S.Gear, S.NextGear), S.Gear == 4 && S.NextGear == 3 && S.ShiftDowns == 2);
	}
	// Paddle upshift protection: 1st -> 2nd at 1500 rpm would land at 970 rpm, under the anti-lug speed; at 2500 it is fine.
	{
		FDSGearboxInputs In = At(P, 1, 1500.0, 0.2);
		In.Mode = EDSGearboxMode::Manual;
		FDSGearboxState S = InGear(1, In);
		In.ShiftUps = 1;
		StepGearbox(P, E, S, In, Dt);
		TestTrue(TEXT("refuses an upshift that lugs the engine, and drops the press"), S.NextGear == 0 && S.ShiftUps == 1);
		In = At(P, 1, 2500.0, 0.2);
		In.Mode = EDSGearboxMode::Manual;
		S = InGear(1, In);
		In.ShiftUps = 1;
		StepGearbox(P, E, S, In, Dt);
		TestEqual(TEXT("allows 1 -> 2 at 2500 rpm"), S.NextGear, 2);
	}
	// Anti-stall through a shift: an engine that stops mid-shift gets both clutches opened and the shift abandoned.
	{
		FDSGearboxInputs In = At(P, 3, 4000.0, 0.5);
		FDSGearboxState S = InGear(3, In);
		S.NextGear = 4;
		S.ShiftClock = 0.05;
		In.bEngineRunning = false;
		const FDSGearboxCommand C = StepGearbox(P, E, S, In, Dt);
		TestTrue(TEXT("a stopped engine abandons the shift with its clutches open"),
			S.NextGear == 0 && C.Links[0].Capacity == 0.0 && C.Links[1].Capacity == 0.0);
	}
	// A gearbox's first step in a moving car reads no acceleration.
	{
		const FDSGearboxInputs In = At(P, 3, 4000.0, 0.3);
		FDSGearboxState S;
		S.Gear = 3;
		S.Locked = ClutchFor(3);
		StepGearbox(P, E, S, In, Dt);
		TestTrue(*FString::Printf(TEXT("no acceleration on the first step (%.1f rad/s^2)"), S.AxleAccel), std::abs(S.AxleAccel) < 1e-9);
	}
	// The data checks catch a zero divisor.
	{
		FDSGearboxParams Bad = P;
		Bad.CreepBrake = 0.0;
		TestTrue(TEXT("refuses a zero creep brake"), *CheckGearboxParams(Bad) != 0);
	}
	// H-pattern: into a gear without the clutch grinds and stays out; with it pressed it goes in.
	{
		FDSGearboxInputs In = At(P, 3, 3000.0, 0.0);
		In.Mode = EDSGearboxMode::HPattern;
		In.Selector = 4;
		FDSGearboxState S = InGear(3, In);
		const FDSGearboxCommand C = StepGearbox(P, E, S, In, Dt);
		StepGearbox(P, E, S, In, Dt);
		TestTrue(TEXT("grinds once, out of gear"), C.bGrind && S.Grinds == 1 && S.Gear == 0);
		In.ClutchPedal = 1.0;
		const FDSGearboxCommand C2 = StepGearbox(P, E, S, In, Dt);
		TestTrue(TEXT("goes in with the clutch pressed, which carries nothing"), S.Gear == 4 && C2.Links[0].Capacity == 0.0);
		In.ClutchPedal = 0.0;
		const FDSGearboxCommand C3 = StepGearbox(P, E, S, In, Dt);
		TestTrue(*FString::Printf(TEXT("released, it carries its full capacity (%.0f Nm)"), C3.Links[0].Capacity),
			std::abs(C3.Links[0].Capacity - P.Clutch.Capacity) < 1e-6);
	}
	return true;
}

// The clutch slips under control only to move the car off; a locked clutch stays locked however low the engine pulls from.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSGearboxPullAwayTest, "DriveSim.Unit.Gearbox.PullAway", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSGearboxPullAwayTest::RunTest(const FString&)
{
	const FDSGearboxParams P = Pdk();
	const FDSEngineParams E = Flat6();
	constexpr double Dt = 0.002;
	const double Cmax = P.Clutch.Capacity;
	const auto Capacity = [&](FDSGearboxState& S, const FDSGearboxInputs& In) { return StepGearbox(P, E, S, In, Dt).Links[ClutchFor(S.Gear)].Capacity; };

	// Flat out at 1500 rpm in 3rd on the paddles, locked: it stays clamped. (It used to let go and hold 2500 rpm.)
	{
		FDSGearboxInputs In = At(P, 3, 1500.0, 1.0);
		In.Mode = EDSGearboxMode::Manual;
		FDSGearboxState S = InGear(3, In);
		const double C = Capacity(S, In);
		TestTrue(*FString::Printf(TEXT("3rd at 1500 rpm, flat out: fully clamped (%.0f Nm)"), C), std::abs(C - Cmax) < 1e-6 && !S.bPullingAway);
		TestEqual(TEXT("and holds the gear"), S.NextGear, 0);
		// Knocked loose there (a torque spike, a faded clutch): still clamped, so it locks again. Only a car
		// that was pulling away keeps slipping above the entry speed.
		S.Locked = -1;
		const double C1 = Capacity(S, In);
		TestTrue(*FString::Printf(TEXT("unlocked at 1500 rpm without pulling away: clamped (%.0f Nm)"), C1), std::abs(C1 - Cmax) < 1e-6 && !S.bPullingAway);
	}
	// From rest, flat out: the clutch slips, and keeps slipping past the entry speed until it locks.
	{
		FDSGearboxInputs In = At(P, 1, 0.0, 1.0);
		In.EngineSpeed = RpmToRadS(2500.0);
		FDSGearboxState S;
		S.Gear = 1;
		const double C0 = Capacity(S, In);
		TestTrue(*FString::Printf(TEXT("from rest: slipping at the engine's torque (%.0f Nm)"), C0), S.bPullingAway && std::abs(C0 - In.EngineTorque) < 1e-6);
		In.AxleSpeed = RpmToRadS(1800.0) / OverallRatio(P, 1);
		const double C1 = Capacity(S, In);
		TestTrue(*FString::Printf(TEXT("still slipping with the gear at 1800 rpm (%.0f Nm)"), C1), S.bPullingAway && C1 < Cmax);
		S.Locked = ClutchFor(1);
		const double C2 = Capacity(S, In);
		TestTrue(*FString::Printf(TEXT("clamped once it locks (%.0f Nm)"), C2), !S.bPullingAway && std::abs(C2 - Cmax) < 1e-6);
		// Still clamped a step later, though the gear is under the pull-away speed.
		TestTrue(TEXT("and stays clamped"), std::abs(Capacity(S, In) - Cmax) < 1e-6);
	}
	// Creeping, locked at idle, then the pedal: it pulls away again.
	{
		FDSGearboxInputs In = At(P, 1, Units::RadSToRpm(E.IdleSpeed), 0.0);
		FDSGearboxState S = InGear(1, In);
		Capacity(S, In);
		In.Pedal = 1.0;
		In.EngineTorque = 300.0;
		const double C = Capacity(S, In);
		TestTrue(*FString::Printf(TEXT("from a creep at idle, flat out: slips to pull away (%.0f Nm)"), C), S.bPullingAway && C < Cmax);
	}
	// A lift ends it: the clutch closes, and flooring it again does not let go.
	{
		FDSGearboxInputs In = At(P, 1, 0.0, 1.0);
		In.EngineSpeed = RpmToRadS(2500.0);
		FDSGearboxState S;
		S.Gear = 1;
		Capacity(S, In);
		In.AxleSpeed = RpmToRadS(1800.0) / OverallRatio(P, 1);
		Capacity(S, In);
		TestTrue(TEXT("pulling away with the gear at 1800 rpm"), S.bPullingAway);
		In.Pedal = 0.3;
		const double C0 = Capacity(S, In);
		TestTrue(*FString::Printf(TEXT("a lift to 30 %%: clamped (%.0f Nm)"), C0), !S.bPullingAway && std::abs(C0 - Cmax) < 1e-6);
		In.Pedal = 1.0;
		const double C1 = Capacity(S, In);
		TestTrue(*FString::Printf(TEXT("floored again: still clamped (%.0f Nm)"), C1), !S.bPullingAway && std::abs(C1 - Cmax) < 1e-6);
	}
	// A shift, neutral, the H-pattern or a stopped engine ends it.
	const auto PullingAway = [&](FDSGearboxInputs& In)
	{
		In = At(P, 1, 0.0, 1.0);
		In.Mode = EDSGearboxMode::Manual;
		In.EngineSpeed = RpmToRadS(2500.0);
		FDSGearboxState S;
		S.Gear = 1;
		S.Mode = In.Mode;
		Capacity(S, In);
		In.AxleSpeed = RpmToRadS(1800.0) / OverallRatio(P, 1);
		Capacity(S, In);
		return S;
	};
	{
		FDSGearboxInputs In;
		FDSGearboxState S = PullingAway(In);
		TestTrue(TEXT("pulling away in 1st on the paddles"), S.bPullingAway && S.NextGear == 0);
		In.ShiftUps = 1;
		StepGearbox(P, E, S, In, Dt);
		TestTrue(TEXT("a shift ends pulling away"), S.NextGear == 2 && !S.bPullingAway);
	}
	{
		FDSGearboxInputs In;
		FDSGearboxState S = PullingAway(In);
		In.Selector = 0;
		StepGearbox(P, E, S, In, Dt);
		TestTrue(TEXT("neutral ends pulling away"), !S.bPullingAway);
	}
	{
		FDSGearboxInputs In;
		FDSGearboxState S = PullingAway(In);
		In.Mode = EDSGearboxMode::HPattern;
		StepGearbox(P, E, S, In, Dt);
		TestTrue(TEXT("the H-pattern ends pulling away"), !S.bPullingAway);
	}
	{
		FDSGearboxInputs In;
		FDSGearboxState S = PullingAway(In);
		In.bEngineRunning = false;
		const double C = Capacity(S, In);
		TestTrue(*FString::Printf(TEXT("a stopped engine ends pulling away, clutch open (%.0f Nm)"), C), !S.bPullingAway && std::abs(C) < 1e-9);
	}
	// The data check: slipping must start below the anti-lug speed.
	{
		FDSGearboxParams Bad = P;
		Bad.PullAwayBelowRpm = P.DownRpmLight + 100.0;
		TestTrue(TEXT("refuses a slip speed above the anti-lug speed"), *CheckGearboxParams(Bad) != 0);
	}
	return true;
}
