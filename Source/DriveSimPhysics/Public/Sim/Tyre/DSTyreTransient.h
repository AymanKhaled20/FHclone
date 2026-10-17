#pragma once

// Transient tyre response (Phase 3.3): the contact patch deflects relative to the rim, and the forces follow
// that deflection instead of the instantaneous slip. Docs/Physics/04-tyres.md, "Transient response". Pure C++.
//
// One state per direction, z (m, sim wheel frame: x forward, y right), integrated implicitly every substep:
//   dz/dt = -Vs - (|Vx| / sigma) z           Vs: patch slip velocity (Vx - Omega R, Vy)
// At speed, z relaxes to sigma times the slip, so the lateral slip the Magic Formula sees, tan(alpha') = zy / sigmay,
// lags the geometric one by the relaxation length (Pacejka 2012, sec. 7.2). At standstill the relaxation term
// vanishes and z is the deflection of a damped bristle, F = C z + c dz/dt, limited by the friction ellipse:
// true static friction, so a parked car stays put. A SmoothStep over [BlendSpeedLow, BlendSpeedHigh] hands over
// from the bristle to the Magic Formula. The longitudinal force uses the steady-state slip ratio at speed: the
// wheel's spin is already a state with its own lag, and a carcass lag on top of it is a lightly damped mode.

#include "Sim/DSMath.h"
#include "Sim/Tyre/DSMagicFormula.h"
#include "Sim/Tyre/DSTyreForces.h"
#include "Sim/Tyre/DSTyreParams.h"

namespace DS
{
	struct FDSTyreTransientParams
	{
		double BlendSpeedLow = 1.0;        // m/s: bristle model only below this
		double BlendSpeedHigh = 3.0;       // m/s: Magic Formula with relaxation only above this
		double BristleDampingRatio = 1.0;  // of the patch's share of the car (Fz / g) on the carcass stiffness
		FMetres MinRelaxationLength = 0.05;
	};

	struct FDSTyreTransientState
	{
		FMetres Zx = 0.0; // patch deflection relative to the rim, forward
		FMetres Zy = 0.0; // and to the right
	};

	// What depends only on the load: computed once per wheel and step.
	struct FDSTyreTransientLoad
	{
		FNewtons Fz = 0.0;
		FDSMagicFormulaStiffness K;
		double DampingX = 0.0; // bristle damping, N*s/m
		double DampingY = 0.0;
	};

	struct FDSTyreTransientResult
	{
		FDSTyreForces Forces;
		FDSTyreTransientState Next; // state after Dt for this Omega; commit it once Omega is final
	};

	// True when the .tir has the carcass stiffness the relaxation lengths need.
	inline bool HasTransientData(const FDSMagicFormulaParams& P) { return P.LONGITUDINAL_STIFFNESS > 0.0 && P.LATERAL_STIFFNESS > 0.0; }

	DRIVESIMPHYSICS_API FDSTyreTransientLoad MakeTransientLoad(const FDSMagicFormulaParams& P, const FDSTyreTransientParams& TP, FNewtons Fz);

	// Same frame and contract as EvalMagicFormulaTyre, plus the state: Vx, Vy are the patch velocity along the wheel
	// heading and to its right; Fy is to the right. LowSpeedBlend floors the slip-ratio denominator.
	DRIVESIMPHYSICS_API FDSTyreTransientResult EvalTransientTyre(const FDSMagicFormulaParams& P, const FDSTyreTransientParams& TP,
		const FDSTyreTransientLoad& L, const FDSTyreTransientState& S, double Vx, double Vy, FRadPerSec Omega, FMetres Radius,
		FSeconds Dt, double LowSpeedBlend);
}
