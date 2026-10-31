#pragma once

// Twin turbo (Phase 4.3): boost pressure with spool lag, wastegate, overboost and blow-off. Docs/Physics/07-turbo.md.
// Pure C++.
//
// The engine's torque curve is the steady full-load curve, so it already includes the steady full-load boost
// p_full(w). The plate asks for a load L (0..1 of that charge); above atmospheric that needs boost
//   p_need = L (1 + p_full(w)) - 1,
// which the wastegate holds as the target. The turbo can only deliver what it has spooled, so the charge is
//   L_actual = min(L, (1 + p) / (1 + p_full(w))),
// and below atmospheric (p_need <= 0) the plate alone sets the load: no lag at part throttle.
// Spool: dp/dt = (p_target - p) / tau, tau = TauRef * (RefSpeed / w) / max(L_actual, MinExhaustLoad): the exhaust
// energy (about speed x load) drives the turbines, so the lag is long low in the rev range and short high up.

#include "Sim/DSMath.h"

#include <vector>

namespace DS
{
	struct FDSTurboParams
	{
		// Steady full-load boost, bar gauge, against crank speed, rad/s (increasing). Empty: naturally aspirated.
		std::vector<double> BoostSpeed;
		std::vector<double> BoostBar;

		double TauRef = 0.2;            // s of spool time constant at RefSpeed and full load (estimate: 90 % boost in ~0.9 s from 2000 rpm)
		FRadPerSec RefSpeed = 0.0;      // 3000 rpm
		double MinExhaustLoad = 0.2;    // the exhaust still drives the turbines a little with the plate shut
		double TauMin = 0.05, TauMax = 3.0;
		double TauDown = 0.3;           // s, boost falling with the wastegate open (no blow-off)

		double OverboostBar = 0.1;      // extra boost the ECU allows...
		FSeconds OverboostTime = 10.0;  // ...for this long at full load (Sport+, Phase 12)

		double BlowOffBar = 0.3;        // the valve opens on a lift above this boost...
		double BlowOffTau = 0.05;       // ...and vents this quickly
	};

	// A turbo spec as the vehicle data gives it: steady full-load boost, gauge bar, against rpm.
	DRIVESIMPHYSICS_API FDSTurboParams MakeTurboParams(const std::vector<double>& BoostRpm, const std::vector<double>& BoostBar);

	// Empty when usable; otherwise the problem.
	DRIVESIMPHYSICS_API const char* CheckTurboParams(const FDSTurboParams& P);

	struct FDSTurboState
	{
		double Boost = 0.0;          // bar gauge before the plate
		FSeconds OverboostUsed = 0.0;
		bool bVenting = false;       // blow-off valve open
	};

	struct FDSTurboOutput
	{
		double Target = 0.0;          // bar the wastegate holds to
		double BlowOff = 0.0;         // > 0 on the step the valve opens: intensity 0..1 (audio)
		double ShaftSpeed = 0.0;      // normalised turbine speed, sqrt(p / peak) (spool whistle audio)
	};

	inline bool HasTurbo(const FDSTurboParams& P) { return P.BoostSpeed.size() >= 2; }

	// Steady full-load boost at w, bar gauge.
	DRIVESIMPHYSICS_API double FullLoadBoost(const FDSTurboParams& P, FRadPerSec W);

	// The most charge (0..1 of full load, more with overboost) the turbo's current boost allows at w.
	DRIVESIMPHYSICS_API double BoostLoadLimit(const FDSTurboParams& P, const FDSTurboState& S, FRadPerSec W);

	// Load multiplier while overboost is active (1 otherwise): the plate's full load then asks for p_full + OverboostBar.
	DRIVESIMPHYSICS_API double OverboostGain(const FDSTurboParams& P, const FDSTurboState& S, FRadPerSec W, bool bOverboost);

	// Advance the boost over Dt. DemandLoad: what the plate asks for (with the overboost gain); ActualLoad: what the
	// engine burned this step (exhaust energy).
	DRIVESIMPHYSICS_API FDSTurboOutput StepTurbo(const FDSTurboParams& P, FDSTurboState& S, FRadPerSec W, double DemandLoad,
		double ActualLoad, bool bOverboost, FSeconds Dt);
}
