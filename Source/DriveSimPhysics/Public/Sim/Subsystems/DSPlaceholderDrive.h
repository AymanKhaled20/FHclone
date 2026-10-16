#pragma once

// Placeholder drive and brakes: power-limited constant torque split evenly over the driven wheels
// (an open diff), and pedal-proportional brake torque. Replaced in Phases 4 and 5.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleInputs.h"
#include "Sim/DSVehicleParams.h"

namespace DS
{
	// Total torque at the driven axle. AxleOmega: mean spin of the driven wheels.
	inline FNewtonMetres EvalPlaceholderDriveTorque(const FDSDriveParams& P, const FDSVehicleInputs& In, FRadPerSec AxleOmega)
	{
		if (In.Gear == 0) { return 0.0; }
		const double Throttle = Clamp(In.Throttle, 0.0, 1.0);
		const double PowerLimited = P.MaxPower / std::max(std::abs(AxleOmega), 1.0);
		const double Torque = Throttle * std::min(P.MaxWheelTorque, PowerLimited);
		return In.Gear > 0 ? Torque : -Torque * P.ReverseTorqueScale;
	}

	inline FNewtonMetres EvalPlaceholderBrakeTorque(const FDSBrakeParams& P, const FDSWheelParams& Wheel, bool bFront,
		const FDSVehicleInputs& In)
	{
		const double Axle = bFront ? P.MaxTorqueFront : P.MaxTorqueRear;
		double T = Clamp(In.Brake, 0.0, 1.0) * Axle * Wheel.BrakeShare;
		if (Wheel.bHandbrake)
		{
			T += Clamp(In.Handbrake, 0.0, 1.0) * P.HandbrakeTorque * 0.5;
		}
		return T;
	}
}
