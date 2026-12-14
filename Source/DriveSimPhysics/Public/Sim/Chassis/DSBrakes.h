#pragma once

// Hydraulic brakes (Phase 5.4): pedal to line pressure, pressure to torque through the caliper, pad friction against
// disc temperature, and each disc's heat. Equations: Docs/Physics/12-chassis.md. Cars without caliper data keep the
// placeholder's pedal-proportional torque (Subsystems/DSPlaceholderDrive.h).

#include "Sim/DSMath.h"
#include "Sim/DSVehicleParams.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	inline bool HasHydraulicBrakes(const FDSBrakeParams& P) { return P.PistonArea[0] > 0.0 && P.PistonArea[1] > 0.0; }

	// Pad friction at a disc temperature: the pad's figure in its window, less when cold, fading above it.
	inline double PadFriction(const FDSBrakeParams& P, double DiscKelvin)
	{
		const double C = DiscKelvin - 273.15;
		const size_t N = std::min(P.PadCurveC.size(), P.PadCurveShare.size());
		if (N == 0) { return P.PadMu; }
		if (C <= P.PadCurveC[0]) { return P.PadMu * P.PadCurveShare[0]; }
		for (size_t i = 1; i < N; ++i)
		{
			if (C <= P.PadCurveC[i])
			{
				const double U = (C - P.PadCurveC[i - 1]) / (P.PadCurveC[i] - P.PadCurveC[i - 1]);
				return P.PadMu * (P.PadCurveShare[i - 1] + U * (P.PadCurveShare[i] - P.PadCurveShare[i - 1]));
			}
		}
		return P.PadMu * P.PadCurveShare[N - 1];
	}

	// One wheel's brake torque: line pressure on the pistons of one side of the caliper, pressing both pads (two
	// friction faces) at the effective radius.
	inline FNewtonMetres CaliperTorque(const FDSBrakeParams& P, int Axle, double LinePressure, double DiscKelvin)
	{
		return std::max(LinePressure, 0.0) * P.PistonArea[Axle] * PadFriction(P, DiscKelvin) * P.EffectiveRadius[Axle] * 2.0;
	}

	// The line pressure the pedal asks for (the booster's gain included), Pa.
	inline double DemandedLinePressure(const FDSBrakeParams& P, double Pedal) { return Clamp(Pedal, 0.0, 1.0) * P.MaxLinePressure; }

	// The line pressure after Dt: a first-order rise towards the demand, as the fluid and the seals take up.
	inline double StepLinePressure(const FDSBrakeParams& P, double Pressure, double Demand, FSeconds Dt)
	{
		return P.PressureLag > 0.0 ? Demand + (Pressure - Demand) * std::exp(-Dt / P.PressureLag) : Demand;
	}

	// An axle's torque at full pedal with the pads in their window (both wheels): for drivers and tests that need a
	// pedal's worth of torque.
	inline FNewtonMetres FullPedalAxleTorque(const FDSBrakeParams& P, int Axle)
	{
		if (!HasHydraulicBrakes(P)) { return Axle == 0 ? P.MaxTorqueFront : P.MaxTorqueRear; }
		return 2.0 * P.MaxLinePressure * P.PistonArea[Axle] * P.PadMu * P.EffectiveRadius[Axle] * 2.0;
	}

	// The disc's temperature after Dt: a share of the friction power in; convection, growing with the road speed, and
	// radiation out. The disc's time constant is minutes, so one explicit step per physics step is plenty.
	inline double StepDiscTemperature(const FDSBrakeParams& P, int Axle, double DiscKelvin, double FrictionPower, double Speed,
		double AirKelvin, FSeconds Dt)
	{
		constexpr double Sigma = 5.670374419e-8;
		const double H = P.ConvectionStill + P.ConvectionSpeed * std::pow(std::abs(Speed), 0.8);
		const double A = P.CoolingArea[Axle];
		const double T4 = DiscKelvin * DiscKelvin * DiscKelvin * DiscKelvin, A4 = AirKelvin * AirKelvin * AirKelvin * AirKelvin;
		const double Net = P.DiscHeatShare * std::abs(FrictionPower) - H * A * (DiscKelvin - AirKelvin) - P.Emissivity * Sigma * A * (T4 - A4);
		return DiscKelvin + Net * Dt / (P.DiscMass[Axle] * P.DiscHeatCapacity);
	}
}
