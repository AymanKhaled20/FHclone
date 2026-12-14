#pragma once

// The aids' sensors and state estimator (Phase 7.1): what the chassis ECU can know, from the signals a real car has.
// The aids (ABS, TCS) read only this, never the simulation's own speeds and slips, so they share a real system's
// limits: a reference speed that drifts when every wheel slips, a friction guess that needs a slip to learn.
// Equations: Docs/Physics/13-aids.md.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleLayout.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	struct FDSEstimatorParams
	{
		FSeconds Period = 0.004;          // the ECU's loop, 250 Hz
		FSeconds WheelUpLag = 0.02;       // how fast the reference follows a wheel faster than it predicts
		FSeconds WheelDownLagBraking = 0.5; // ...and a slower one while braking, when the wheels slip below the car
		FSeconds WheelDownLag = 0.05;     // ...and otherwise
		double DeclineMargin = 0.15;      // g the reference may fall faster than the accelerometer says
		double SlipEvent = 0.06;          // a wheel slipping this much is near the tyre's peak: the grip is in use
		FSeconds MuLag = 0.15;            // the friction estimate's filter during slip events
		FSeconds MuRecover = 4.0;         // and its drift back to dry asphalt without one
		double MuMax = 1.2;
		FSeconds WheelAccelLag = 0.008;   // the wheel accelerations' filter
	};

	// One ECU sample: wheel-speed sensors (the tyre's calibrated rolling radius times the tone ring's rate), the
	// body's accelerometers (specific force, gravity included, as a real one reads), the yaw-rate sensor and the pedals.
	struct FDSSensorReadings
	{
		double WheelSpeed[NumWheels] = {}; // m/s
		double LongAccel = 0.0;   // m/s^2, + forward
		double LatAccel = 0.0;    // m/s^2, + right
		double YawRate = 0.0;     // rad/s, + turning right
		double Steer = 0.0;       // the wheel's input, -1..1
		double Brake = 0.0;       // pedal 0..1
		double Throttle = 0.0;
		bool bDriven[NumWheels] = {};
	};

	struct FDSEstimate
	{
		bool bValid = false;
		FSeconds Clock = 0.0;     // time to the next ECU sample
		double RefSpeed = 0.0;    // m/s: the car's speed over the ground, as the ECU believes it
		double Slip[NumWheels] = {};       // (wheel - reference) / reference
		double WheelAccel[NumWheels] = {}; // m/s^2, filtered
		double PrevWheelSpeed[NumWheels] = {};
		double Mu = 1.0;          // the surface's friction, as the slip events show it
		double LongAccel = 0.0, LatAccel = 0.0, YawRate = 0.0;
	};

	// One ECU sample of Period seconds.
	inline void UpdateEstimate(const FDSEstimatorParams& P, const FDSSensorReadings& S, FDSEstimate& E)
	{
		constexpr double G = 9.80665;
		const double Dt = P.Period;
		const auto Blend = [Dt](FSeconds Lag) { return Lag > 0.0 ? 1.0 - std::exp(-Dt / Lag) : 1.0; };
		double Fastest = 0.0, Undriven = 0.0;
		int NumUndriven = 0;
		for (int i = 0; i < NumWheels; ++i)
		{
			Fastest = std::max(Fastest, S.WheelSpeed[i]);
			if (!S.bDriven[i]) { Undriven += S.WheelSpeed[i]; ++NumUndriven; }
		}
		if (!E.bValid)
		{
			E = FDSEstimate();
			E.bValid = true;
			E.RefSpeed = Fastest;
			for (int i = 0; i < NumWheels; ++i) { E.PrevWheelSpeed[i] = S.WheelSpeed[i]; }
		}
		// Under braking the fastest wheel is the nearest the car; under power the undriven ones are.
		const bool bBraking = S.Brake > 0.02 || S.LongAccel < -2.0;
		const double WheelRef = !bBraking && S.Throttle > 0.05 && NumUndriven > 0 ? Undriven / NumUndriven : Fastest;
		// The accelerometer carries the reference through a slip, the wheels pull it back.
		const double Predicted = std::max(E.RefSpeed + S.LongAccel * Dt, 0.0);
		const FSeconds Lag = WheelRef > Predicted ? P.WheelUpLag : (bBraking ? P.WheelDownLagBraking : P.WheelDownLag);
		// Never down faster than the accelerometer allows, less a margin for its error: with every wheel locked the
		// car is still moving.
		const double Floor = Predicted - P.DeclineMargin * G * Dt;
		E.RefSpeed = std::max(std::max(Predicted + Blend(Lag) * (WheelRef - Predicted), Floor), 0.0);

		bool bSlipEvent = false;
		for (int i = 0; i < NumWheels; ++i)
		{
			E.Slip[i] = (S.WheelSpeed[i] - E.RefSpeed) / std::max(E.RefSpeed, 1.0);
			const double Accel = (S.WheelSpeed[i] - E.PrevWheelSpeed[i]) / Dt;
			E.WheelAccel[i] += Blend(P.WheelAccelLag) * (Accel - E.WheelAccel[i]);
			E.PrevWheelSpeed[i] = S.WheelSpeed[i];
			bSlipEvent = bSlipEvent || (std::abs(E.Slip[i]) > P.SlipEvent && E.RefSpeed > 2.0);
		}
		E.LongAccel = S.LongAccel;
		E.LatAccel = S.LatAccel;
		E.YawRate = S.YawRate;
		// With a tyre at its peak the car's acceleration is what the surface gives; without one, the estimate eases
		// back towards dry asphalt, so a patch of ice is not remembered for ever.
		const double Used = std::sqrt(S.LongAccel * S.LongAccel + S.LatAccel * S.LatAccel) / G;
		E.Mu = bSlipEvent ? E.Mu + Blend(P.MuLag) * (std::min(Used, P.MuMax) - E.Mu) : E.Mu + Blend(P.MuRecover) * (1.0 - E.Mu);
	}

	// Advances the ECU's clock by Dt and samples when its period is up; true if it sampled.
	inline bool StepEstimator(const FDSEstimatorParams& P, const FDSSensorReadings& S, FSeconds Dt, FDSEstimate& E)
	{
		E.Clock -= Dt;
		if (E.bValid && E.Clock > 1e-9) { return false; }
		UpdateEstimate(P, S, E);
		E.Clock += P.Period;
		if (E.Clock < 0.0) { E.Clock = P.Period; }
		return true;
	}
}
