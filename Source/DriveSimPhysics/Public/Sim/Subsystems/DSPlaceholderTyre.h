#pragma once

// Linear placeholder tyre: Fx = C_kappa * kappa, Fy = -C_alpha * alpha, limited by a friction circle.
// Replaced by the Pacejka model in Phase 3; kept afterwards as a debug model.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleParams.h"
#include "Sim/Tyre/DSTyreForces.h"

namespace DS
{
	// Vx, Vy: contact-patch velocity along the wheel heading and to its right (m/s).
	inline FDSTyreForces EvalPlaceholderTyre(const FDSTyreParams& P, double Vx, double Vy, FRadPerSec Omega,
		FMetres Radius, FNewtons Fz)
	{
		FDSTyreForces Out;
		Out.RollingTorque = -1.0; // caller applies Crr
		if (Fz <= 0.0) { return Out; }

		// Below LowSpeedBlend the denominators are held constant, so the tyre behaves as a stiff damper
		// on the contact-patch velocity instead of dividing by ~0.
		const double Denom = std::max(std::abs(Vx), P.LowSpeedBlend);
		Out.SlipRatio = (Omega * Radius - Vx) / Denom;
		Out.SlipAngle = std::atan2(Vy, Denom);

		double Fx = P.LongStiffness * Out.SlipRatio;
		double Fy = -P.LatStiffness * Out.SlipAngle;
		const double Limit = P.Mu * Fz;
		const double Mag = std::sqrt(Fx * Fx + Fy * Fy);
		if (Mag > Limit)
		{
			const double Scale = Limit / Mag;
			Fx *= Scale;
			Fy *= Scale;
		}
		else
		{
			Out.DFxDOmega = P.LongStiffness * Radius / Denom;
		}
		Out.Fx = Fx;
		Out.Fy = Fy;
		return Out;
	}
}
