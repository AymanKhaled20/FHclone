#pragma once

// The hydraulic modulator (Phase 5.5): one channel per wheel between the master cylinder and the caliper, with an
// inlet valve, an outlet valve to the low-pressure accumulator and a return pump. Every electronic aid (Phase 7) acts
// on the brakes only through it. Equations: Docs/Physics/12-chassis.md.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleLayout.h"
#include "Sim/DSVehicleParams.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace DS
{
	// What a channel's valves do this step.
	enum class EDSBrakeValve : std::uint8_t
	{
		Apply, // inlet open, outlet shut: the caliper follows the master cylinder (up to a target, when an aid sets one)
		Hold,  // both shut: the caliper keeps its pressure
		Dump,  // inlet shut, outlet open: the caliper bleeds into the accumulator (down to a target)
		Boost, // the pump builds pressure with the driver off the pedal (ESC, TCS, brake assist)
	};

	// Who asks for a channel, lowest priority first: the highest active request wins.
	enum class EDSBrakeClient : std::uint8_t { Driver, TCS, EBD, ABS, ESC, Num };

	struct FDSBrakeRequest
	{
		bool bActive = false;
		EDSBrakeValve Valve = EDSBrakeValve::Apply;
		double TargetPressure = -1.0; // Pa; < 0: Apply to the master cylinder, Dump to nothing, Boost to the relief valve
	};

	// One step's requests to the four channels, cleared after each step: an aid that wants a channel asks every step.
	struct FDSBrakeRequests
	{
		FDSBrakeRequest Requests[NumWheels][static_cast<int>(EDSBrakeClient::Num)];

		void RequestChannel(int Wheel, EDSBrakeClient Client, EDSBrakeValve Valve, double TargetPressure = -1.0)
		{
			if (Wheel < 0 || Wheel >= NumWheels || Client == EDSBrakeClient::Driver || Client == EDSBrakeClient::Num) { return; }
			Requests[Wheel][static_cast<int>(Client)] = { true, Valve, TargetPressure };
		}
		void Clear() { *this = FDSBrakeRequests(); }
		void Clear(int Wheel) { for (FDSBrakeRequest& R : Requests[Wheel]) { R = FDSBrakeRequest(); } }

		// The request that wins the channel: the highest-priority active one, else the driver's Apply.
		EDSBrakeClient Winner(int Wheel) const
		{
			for (int c = static_cast<int>(EDSBrakeClient::Num) - 1; c > 0; --c)
			{
				if (Requests[Wheel][c].bActive) { return static_cast<EDSBrakeClient>(c); }
			}
			return EDSBrakeClient::Driver;
		}
		FDSBrakeRequest Get(int Wheel, EDSBrakeClient Client) const
		{
			return Client == EDSBrakeClient::Driver ? FDSBrakeRequest() : Requests[Wheel][static_cast<int>(Client)];
		}
	};

	// A channel's caliper pressure after Dt with its valves set by R, from the master cylinder's pressure. The inlet
	// valve's check valve lets the caliper back into the master cylinder whenever the driver eases off (Apply, Hold
	// and Dump); in Boost the switching valve shuts the master cylinder out.
	inline double StepModulatorChannel(const FDSBrakeParams& P, double Pressure, double MasterPressure,
		const FDSBrakeRequest& R, FSeconds Dt)
	{
		const auto Lag = [&](double Target, FSeconds Tau) { return Tau > 0.0 ? Target + (Pressure - Target) * std::exp(-Dt / Tau) : Target; };
		const double Master = std::max(MasterPressure, 0.0);
		const double Released = Pressure > Master ? Lag(Master, P.PressureLag) : Pressure;
		switch (R.Valve)
		{
		case EDSBrakeValve::Hold:
			return Released;
		case EDSBrakeValve::Dump:
			// The outlet only lets fluid out, down to the target.
			return std::min(Released, std::max(Lag(std::max(R.TargetPressure, 0.0), P.DumpLag), std::max(R.TargetPressure, 0.0)));
		case EDSBrakeValve::Boost:
		{
			// The pump builds at its rate to the target or its relief valve; above it the caliper bleeds down to it.
			const double Cap = R.TargetPressure >= 0.0 ? std::min(R.TargetPressure, P.MaxBoostPressure) : P.MaxBoostPressure;
			return Pressure > Cap ? Lag(Cap, P.DumpLag) : std::min(Pressure + P.BoostRate * Dt, Cap);
		}
		case EDSBrakeValve::Apply:
		default:
		{
			// The inlet passes the master cylinder's pressure, up to an aid's target; at the target it shuts.
			if (R.TargetPressure < 0.0) { return Lag(Master, P.PressureLag); }
			const double Source = std::min(Master, R.TargetPressure);
			return Pressure > Source ? std::min(Released, Pressure) : Lag(Source, P.PressureLag);
		}
		}
	}
}
