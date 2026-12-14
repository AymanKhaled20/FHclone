#pragma once

// Anti-lock brakes (Phase 7.2): a per-wheel cycle of the classic kind, Apply -> Dump -> Hold -> stepped Reapply,
// switched on the estimator's slip and wheel deceleration (Aids/DSEstimator.h) and acted through the modulator
// (Chassis/DSBrakeModulator.h). The cycle's rate comes from the valves' rates, not a timer. Select-low on the rear
// axle: both rear channels follow the wheel nearer locking. Equations: Docs/Physics/13-aids.md.

#include "Sim/Aids/DSABSParams.h"
#include "Sim/Aids/DSEstimator.h"
#include "Sim/Chassis/DSBrakeModulator.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace DS
{
	enum class EDSABSPhase : std::uint8_t { Off, Dump, Hold, Reapply };

	struct FDSABSChannel
	{
		EDSABSPhase Phase = EDSABSPhase::Off;
		double LockPressure = 0.0;  // Pa: the pressure the wheel last began to lock at
		double Target = 0.0;        // Pa: the reapply's target
	};

	struct FDSABSState
	{
		FDSABSChannel Channels[NumWheels];
		bool bActive = false;       // any channel cycling
	};

	// The ECU's decision for one sample: each channel's phase from the estimate, given each caliper's pressure and
	// the master cylinder's (the modulator's own pressure model; the sensor reads the master cylinder).
	inline void UpdateABS(const FDSABSParams& P, const FDSEstimatorParams& EP, const FDSEstimate& E, bool bEnabled, double Pedal,
		const double (&Pressure)[NumWheels], double MasterPressure, FDSABSState& S)
	{
		const bool bArmed = bEnabled && E.bValid && Pedal > P.MinPedal && E.RefSpeed > P.MinSpeed;
		S.bActive = false;
		for (int i = 0; i < NumWheels; ++i)
		{
			FDSABSChannel& C = S.Channels[i];
			if (!bArmed) { C = FDSABSChannel(); continue; }
			// Select-low at the rear: the wheel nearer locking speaks for both.
			int Src = i;
			if (i >= 2) { Src = E.Slip[RL] < E.Slip[RR] ? RL : RR; }
			const double Slip = -E.Slip[Src];            // + while braking
			const double Decel = -E.WheelAccel[Src];     // + slowing
			const bool bLocking = Slip > P.DumpSlip || (Decel > P.DecelThreshold && Slip > P.DecelSlip);
			const double Reapply = std::max(P.MinReapplyRate, P.ReapplyRate * std::min(E.Mu, 1.0));
			switch (C.Phase)
			{
			case EDSABSPhase::Off:
				if (bLocking) { C.Phase = EDSABSPhase::Dump; C.LockPressure = Pressure[i]; }
				break;
			case EDSABSPhase::Dump:
				// Dump until the wheel stops falling behind.
				if (Decel < 0.0 || Slip < P.TargetSlip) { C.Phase = EDSABSPhase::Hold; }
				break;
			case EDSABSPhase::Hold:
				if (Slip > P.DumpSlip && Decel > 0.0) { C.Phase = EDSABSPhase::Dump; break; } // still going: dump more
				if (Slip < P.ReapplySlip)
				{
					C.Phase = EDSABSPhase::Reapply;
					C.Target = std::min(P.ReapplyShare * C.LockPressure, MasterPressure);
				}
				break;
			case EDSABSPhase::Reapply:
				if (bLocking) { C.Phase = EDSABSPhase::Dump; C.LockPressure = Pressure[i]; break; }
				C.Target += Reapply * EP.Period;
				// Back up to what the driver asks without the wheel locking: the cycle is over.
				if (C.Target >= MasterPressure && Pressure[i] >= 0.98 * MasterPressure) { C = FDSABSChannel(); }
				break;
			}
			S.bActive = S.bActive || C.Phase != EDSABSPhase::Off;
		}
	}

	// The channels' requests for this physics step (every step: the modulator clears them).
	inline void RequestABS(const FDSABSState& S, FDSBrakeRequests& Requests)
	{
		for (int i = 0; i < NumWheels; ++i)
		{
			const FDSABSChannel& C = S.Channels[i];
			switch (C.Phase)
			{
			case EDSABSPhase::Dump: Requests.RequestChannel(i, EDSBrakeClient::ABS, EDSBrakeValve::Dump); break;
			case EDSABSPhase::Hold: Requests.RequestChannel(i, EDSBrakeClient::ABS, EDSBrakeValve::Hold); break;
			case EDSABSPhase::Reapply: Requests.RequestChannel(i, EDSBrakeClient::ABS, EDSBrakeValve::Apply, C.Target); break;
			default: break;
			}
		}
	}
}
