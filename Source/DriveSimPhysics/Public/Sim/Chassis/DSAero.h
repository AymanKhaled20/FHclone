#pragma once

// Aerodynamics (Phase 6.1): drag at its centre of pressure, lift per axle, and the active rear spoiler's stages.
// Still air for now (wind and air density from the environment are 6.2). Equations: Docs/Physics/14-aero.md.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleParams.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	// Spoiler stages: 0 retracted, 1 eco, 2 performance.
	constexpr int NumSpoilerStages = 3;

	inline bool HasActiveSpoiler(const FDSAeroParams& P) { return P.SpoilerSpeed[0] > 0.0 && P.SpoilerSpeed[1] > P.SpoilerSpeed[0]; }

	// The stage after this step at forward speed Speed: up at each deploy speed, down only Hysteresis below it.
	inline int StepSpoilerStage(const FDSAeroParams& P, int Stage, double Speed)
	{
		if (!HasActiveSpoiler(P)) { return 0; }
		Stage = std::clamp(Stage, 0, NumSpoilerStages - 1);
		while (Stage < NumSpoilerStages - 1 && Speed >= P.SpoilerSpeed[Stage]) { ++Stage; }
		while (Stage > 0 && Speed < P.SpoilerSpeed[Stage - 1] - P.SpoilerHysteresis) { --Stage; }
		return Stage;
	}

	struct FDSAeroForces
	{
		double DragArea = 0.0;   // Cd*A this stage, m^2
		FNewtons Drag = 0.0;     // magnitude, against the air's velocity
		FNewtons Lift[2] = {};   // per axle, + up (negative is downforce)
	};

	// Forces at air speed Speed (m/s, |V_rel|) with ForwardSpeed of it along the body: drag on the whole speed, lift on
	// the flow along the car.
	inline FDSAeroForces EvalAero(const FDSAeroParams& P, int Stage, double Speed, double ForwardSpeed)
	{
		FDSAeroForces F;
		const int S = std::clamp(Stage, 0, NumSpoilerStages - 1);
		const double Q = 0.5 * P.AirDensity * Speed * Speed;
		const double Qx = 0.5 * P.AirDensity * ForwardSpeed * ForwardSpeed;
		F.DragArea = std::max(P.DragArea + P.SpoilerDragArea[S], 0.0);
		F.Drag = Q * F.DragArea;
		F.Lift[0] = Qx * P.LiftArea[0];
		F.Lift[1] = Qx * (P.LiftArea[1] + P.SpoilerLiftAreaRear[S]);
		return F;
	}
}
