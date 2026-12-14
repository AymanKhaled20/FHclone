#pragma once

// Traction control (Phase 7.4): the engine's torque cut on the driven wheels' slip, and brake intervention (EDL) on
// one spinning driven wheel, through the modulator's Boost. Reads only the estimator (Aids/DSEstimator.h).
// Equations: Docs/Physics/13-aids.md.

#include "Sim/Aids/DSEstimator.h"
#include "Sim/Aids/DSTCSParams.h"
#include "Sim/Chassis/DSBrakeModulator.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace DS
{
	enum class EDSTCSMode : std::uint8_t { Off, On, Sport };

	struct FDSTCSState
	{
		double TorqueLimit = 1.0;              // the share of the engine's torque it allows (an ignition retard)
		double Integral = 1.0;                 // its integral part
		double EDLPressure[NumWheels] = {};    // Pa asked of each driven wheel's brake
		bool bActive = false;
	};

	// A driven wheel's slip as traction control sees it: its lead over the reference, against at least the floor.
	inline double TractionSlip(const FDSTCSParams& P, const FDSEstimate& E, int Wheel)
	{
		const double Lead = E.Slip[Wheel] * std::max(E.RefSpeed, 1.0); // back to m/s
		return Lead / std::max(E.RefSpeed, P.SlipSpeedFloor);
	}

	// How far an axle's outer wheel leads its inner one in a turn, as traction slip: the yaw rate times the track.
	inline double CorneringLead(const FDSTCSParams& P, const FDSEstimate& E, double Track)
	{
		return std::abs(E.YawRate) * Track / std::max(E.RefSpeed, P.SlipSpeedFloor);
	}

	// One ECU sample.
	inline void UpdateTCS(const FDSTCSParams& P, const FDSEstimatorParams& EP, const FDSEstimate& E, EDSTCSMode Mode,
		const bool (&bDriven)[NumWheels], const double (&Track)[2], double Brake, FDSTCSState& S)
	{
		if (Mode == EDSTCSMode::Off || !E.bValid)
		{
			S = FDSTCSState();
			return;
		}
		const double Target = Mode == EDSTCSMode::Sport ? P.SportSlip : P.TargetSlip;
		// At pulling-away speeds the engine answers to the driven wheel slipping least: both spinning is too much
		// torque, one spinning alone is the brake intervention's (cutting for it would starve the wheel that grips).
		// Above them there is no brake intervention, so the engine answers to the wheel slipping most.
		const bool bEDLSpeed = E.RefSpeed <= P.EDLMaxSpeed;
		double Least = 1e9;
		for (int i = 0; i < NumWheels; ++i)
		{
			if (!bDriven[i]) { continue; }
			// In a turn the outer wheel runs ahead of the car's centre by the yaw rate times half the track.
			const double Slip = TractionSlip(P, E, i) - 0.5 * CorneringLead(P, E, Track[i / 2]);
			Least = Least > 1e8 ? Slip : (bEDLSpeed ? std::min(Least, Slip) : std::max(Least, Slip));
		}
		// Braking is the ABS's: no cut while the driver brakes. A PI law: the integral falls with the slip over the
		// target and comes back with the margin under it (at most RecoverRate); the proportional part cuts at once
		// for a burst of spin.
		const double Over = Brake > 0.02 || Least > 1e8 ? -1.0 : Least - Target;
		S.Integral = Clamp(S.Integral + (Over > 0.0 ? -P.CutGain * Over : P.RecoverRate) * EP.Period, P.MinLimit, 1.0);
		S.TorqueLimit = Clamp(S.Integral - P.CutProportional * std::max(Over, 0.0), P.MinLimit, 1.0);

		// EDL: per driven axle, brake the wheel that leads its partner.
		for (int a = 0; a < 2; ++a)
		{
			const int L = 2 * a, R = 2 * a + 1;
			const double Was[2] = { S.EDLPressure[L], S.EDLPressure[R] };
			S.EDLPressure[L] = S.EDLPressure[R] = 0.0;
			if (!bDriven[L] || !bDriven[R] || E.RefSpeed > P.EDLMaxSpeed || Brake > 0.02) { continue; }
			const double SlipL = TractionSlip(P, E, L), SlipR = TractionSlip(P, E, R);
			const double Lead = SlipL - SlipR;
			const int Spinning = Lead > 0.0 ? L : R;
			// Less what the turn itself asks of an open differential (the outer wheel runs the longer way).
			const double Spin = std::max(std::abs(Lead) - CorneringLead(P, E, Track[a]), 0.0);
			// Once braking, it stays on down to half the threshold (no flicker); and only while the partner grips:
			// with both spinning, braking one just slows the car (the engine cut's job).
			const double Threshold = (Was[Spinning - L] > 0.0 ? 0.5 : 1.0) * P.EDLSlip;
			const double Excess = Spin - Threshold;
			if (Excess > 0.0 && std::min(SlipL, SlipR) < 2.0 * Target)
			{
				S.EDLPressure[Spinning] = std::min(P.EDLGain * (Spin - 0.5 * P.EDLSlip), P.EDLMaxPressure);
			}
		}
		S.bActive = S.TorqueLimit < 0.999;
		for (double Pr : S.EDLPressure) { S.bActive = S.bActive || Pr > 0.0; }
	}

	inline void RequestTCS(const FDSTCSState& S, FDSBrakeRequests& Requests)
	{
		for (int i = 0; i < NumWheels; ++i)
		{
			if (S.EDLPressure[i] > 0.0) { Requests.RequestChannel(i, EDSBrakeClient::TCS, EDSBrakeValve::Boost, S.EDLPressure[i]); }
		}
	}
}
