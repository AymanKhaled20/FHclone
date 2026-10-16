#pragma once

// Implicit wheel-spin integration with friction clamping. Derivation: Docs/Physics/01-wheel-integration.md.

#include "Sim/DSMath.h"

namespace DS
{
	struct FDSWheelSpinResult
	{
		FRadPerSec Omega = 0.0;
		bool bLocked = false;
	};

	// One implicit step of  I * dOmega/dt = DriveTorque - TyreTorque(Omega) -/+ FrictionTorque.
	//   TyreTorque0     r * Fx at the current Omega
	//   TyreTorqueSlope d(r * Fx)/dOmega at the current Omega (>= 0; 0 when the tyre is saturated)
	//   FrictionTorque  magnitude of brake + rolling-resistance torque (>= 0); always opposes spin and
	//                   can stop the wheel but never reverse it, so a braked wheel locks at exactly 0.
	inline FDSWheelSpinResult IntegrateWheelSpin(FRadPerSec Omega, double Inertia, FSeconds Dt, FNewtonMetres DriveTorque,
		FNewtonMetres TyreTorque0, double TyreTorqueSlope, FNewtonMetres FrictionTorque)
	{
		const double EffectiveInertia = Inertia + Dt * TyreTorqueSlope;
		const double OmegaFree = Omega + Dt * (DriveTorque - TyreTorque0) / EffectiveInertia;
		const double FrictionDelta = Dt * FrictionTorque / EffectiveInertia;

		FDSWheelSpinResult Result;
		if (std::abs(OmegaFree) <= FrictionDelta)
		{
			Result.Omega = 0.0;
			Result.bLocked = FrictionTorque > 0.0;
		}
		else
		{
			Result.Omega = OmegaFree - Sign(OmegaFree) * FrictionDelta;
		}
		return Result;
	}
}
