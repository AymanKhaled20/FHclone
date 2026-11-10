#pragma once

// Clutch (Phase 4.4): torque capacity, heat and fade, and the locked-or-slipping coupling of the engine to the
// driven axle through up to two clutches (the PDK's odd and even shafts). Docs/Physics/08-clutch-gearbox.md.
// Pure C++.
//
// Capacity: T_cap = Capacity x engagement x fade(temperature); the clamp (pedal or actuator) sets the engagement.
// Coupling, solved implicitly each substep: the torque that keeps a locked clutch's two sides at the same speed is
// found from the engine's and the axle's responses; within +-T_cap the clutch stays locked (a rigid coupling),
// otherwise it slips and carries T_cap in the direction of the slip. A slipping clutch whose slip changes sign
// within a substep locks. This is what keeps it from chattering at 2 kHz.

#include "Sim/DSMath.h"

#include <algorithm>

namespace DS
{
	struct FDSClutchParams
	{
		FNewtonMetres Capacity = 0.0;   // at full clamp
		double HeatCapacity = 3000.0;   // J/K: plates and the oil around them (wet clutch)
		double Cooling = 40.0;          // W/K to the gearbox oil
		double OilTemperature = 80.0;   // deg C, where the clutch settles
		double FadeStart = 250.0;       // deg C: friction starts to fall...
		double FadeEnd = 400.0;         // ...to FadeFloor here
		double FadeFloor = 0.7;
	};

	struct FDSClutchState
	{
		double Temperature = 80.0;      // deg C
	};

	// Friction multiplier from the temperature, 1 when cool.
	inline double ClutchFade(const FDSClutchParams& P, const FDSClutchState& S)
	{
		const double X = Clamp((S.Temperature - P.FadeStart) / std::max(P.FadeEnd - P.FadeStart, 1e-9), 0.0, 1.0);
		return 1.0 - (1.0 - P.FadeFloor) * X;
	}

	inline FNewtonMetres ClutchCapacity(const FDSClutchParams& P, const FDSClutchState& S, double Engagement)
	{
		return P.Capacity * Clamp(Engagement, 0.0, 1.0) * ClutchFade(P, S);
	}

	// Heat from the slip power (W) over Dt, cooling to the oil: the exact first-order step.
	DRIVESIMPHYSICS_API void StepClutchHeat(const FDSClutchParams& P, FDSClutchState& S, double SlipPower, FSeconds Dt);

	// One clutch between the engine and the driven axle.
	struct FDSClutchLink
	{
		double Ratio = 0.0;            // crank speed / axle speed through this clutch's gear (reverse < 0)
		FNewtonMetres Capacity = 0.0;  // 0: open
		double Efficiency = 1.0;       // crank to wheels through this clutch's gear and the final drive
	};

	// The axle's speed at the end of the substep for an axle torque Ta: Omega0 + Gain x Ta (linearised).
	struct FDSAxleResponse
	{
		FRadPerSec Omega0 = 0.0;
		double Gain = 0.0;             // rad/s per Nm
	};

	struct FDSCouplingResult
	{
		FNewtonMetres ClutchTorque[2] = { 0.0, 0.0 }; // on the engine side, + takes torque from the engine
		FNewtonMetres AxleTorque = 0.0;               // at the axle, after the gearbox's losses
		int Locked = -1;                              // the clutch held locked this substep, -1 if none
	};

	// Clutch torques for one substep of length H. Engine at We with net torque Te and inertia Ie; the axle at Wa.
	// Locked: the clutch locked at the start of the substep (-1 if none). Each link's efficiency applies to power
	// flowing to the wheels; flowing back (engine braking) its gear loses the same share the other way.
	DRIVESIMPHYSICS_API FDSCouplingResult SolveClutchCoupling(const FDSClutchLink Links[2], int Locked, FRadPerSec We, FRadPerSec Wa,
		FNewtonMetres Te, double Ie, const FDSAxleResponse& Axle, FSeconds H);

	// After the substep: the engine's new speed from the clutch torques, held to the axle by a locked clutch, and a
	// slipping clutch locked when its slip crossed zero. Returns the clutch locked from now on.
	DRIVESIMPHYSICS_API int FinishClutchCoupling(const FDSClutchLink Links[2], const FDSCouplingResult& R, FRadPerSec We, FRadPerSec Wa,
		FRadPerSec WaNew, FNewtonMetres Te, double Ie, FSeconds H, FRadPerSec& WeNew);
}
