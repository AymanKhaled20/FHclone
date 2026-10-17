#pragma once

// Magic Formula 6.1 steady-state tyre forces (Pacejka, Tyre and Vehicle Dynamics, 3rd ed., sec. 4.3.2 and
// appendix 3; same structure as MFeval 6.1). Docs/Physics/04-tyres.md. Pure C++.
//
// EvalMagicFormula works in ISO-W axes (x forward, y left, z up), as the .tir coefficients do.
// EvalMagicFormulaTyre maps the sim's wheel frame (y right) onto it. Not modelled: turn slip (all zeta = 1),
// the overturning moment Mx, and the transient (relaxation) response, which is Phase 3.3.

#include "Sim/DSMath.h"
#include "Sim/Tyre/DSTyreForces.h"
#include "Sim/Tyre/DSTyreParams.h"

namespace DS
{
	struct FDSMagicFormulaInput
	{
		FNewtons Fz = 0.0;
		double Kappa = 0.0;     // longitudinal slip ratio
		FRadians Alpha = 0.0;   // ISO-W slip angle, measured from |Vx| (the MF alpha*: tan(Alpha) * sgn(Vx) is pre-applied)
		FRadians Gamma = 0.0;   // ISO-W inclination (camber) angle
		double Vx = 16.7;       // m/s along the wheel heading: sign of the trail, My speed terms, low-speed fade
		double Pressure = 0.0;  // Pa; 0 means INFLPRES
	};

	struct FDSMagicFormulaOutput
	{
		FNewtons Fx = 0.0;          // combined slip
		FNewtons Fy = 0.0;          // combined slip, ISO-W (+left)
		FNewtonMetres Mz = 0.0;     // aligning moment, ISO-W (+ turns the wheel to the left)
		FNewtonMetres My = 0.0;     // rolling resistance moment, as a magnitude opposing the wheel's rotation
		FNewtons Fx0 = 0.0;         // pure slip
		FNewtons Fy0 = 0.0;
		double Kxk = 0.0;           // longitudinal slip stiffness, N per unit slip
		double Kya = 0.0;           // cornering stiffness, N/rad (negative in ISO-W)
		double MuX = 0.0;           // peak friction coefficients
		double MuY = 0.0;
		FMetres Trail = 0.0;        // pneumatic trail
		double DFxDKappa = 0.0;     // slope of the combined Fx at this slip, N per unit slip
	};

	DRIVESIMPHYSICS_API FDSMagicFormulaOutput EvalMagicFormula(const FDSMagicFormulaParams& P, const FDSMagicFormulaInput& In);

	// Sim wheel frame, same contract as EvalPlaceholderTyre: Vx, Vy are the contact-patch velocity along the wheel
	// heading and to its right. Slip denominators are held at LowSpeedBlend or above (Phase 3.3 replaces this).
	// Fy is to the right; Mz is about the contact normal, + turning the wheel to the right (clockwise from above).
	DRIVESIMPHYSICS_API FDSTyreForces EvalMagicFormulaTyre(const FDSMagicFormulaParams& P, double Vx, double Vy,
		FRadPerSec Omega, FMetres Radius, FNewtons Fz, double LowSpeedBlend);
}
