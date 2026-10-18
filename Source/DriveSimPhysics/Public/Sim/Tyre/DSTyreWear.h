#pragma once

// Tread wear (Phase 3.4) and the puncture state (used by the damage model, Phase 8). Docs/Physics/04-tyres.md,
// "Temperature, pressure and wear". Pure C++.
//
//   d(depth)/dt = -k Pslip        the tread is abraded in proportion to the frictional work in the patch
// Grip on a dry road rises a little towards mid-life (shallower blocks squirm less) and falls back as the tread
// goes; on a wet road it falls steeply as the grooves that drain the water disappear (used in Phase 3.5).

#include "Sim/DSMath.h"

#include <algorithm>

namespace DS
{
	struct FDSTyreWearParams
	{
		FMetres NewTreadDepth = 0.008;   // a new summer road tyre: 7-8 mm (est.)
		FMetres LegalTreadDepth = 0.0016; // EU legal minimum
		double WearRate = 1.5e-10;       // m per J of slip work (est.: a hard track day takes ~2 mm)
		double DryMidLifeGain = 0.03;    // grip gain at half wear on a dry road
		double WetWornGrip = 0.55;       // wet-road grip at the legal minimum, relative to new
	};

	// Fraction of the tread worn away, 0 (new) .. 1 (bald).
	inline double TreadWear(const FDSTyreWearParams& P, FMetres Depth)
	{
		return Clamp(1.0 - Depth / std::max(P.NewTreadDepth, 1e-6), 0.0, 1.0);
	}

	inline FMetres StepTreadWear(const FDSTyreWearParams& P, FMetres Depth, double SlipPower, FSeconds Dt)
	{
		return std::max(Depth - P.WearRate * std::max(SlipPower, 0.0) * Dt, 0.0);
	}

	inline double TreadDryGrip(const FDSTyreWearParams& P, FMetres Depth)
	{
		const double W = TreadWear(P, Depth);
		return 1.0 + P.DryMidLifeGain * 4.0 * W * (1.0 - W);
	}

	// Phase 3.5 blends dry -> wet grip by wetness and multiplies the wet side by this.
	inline double TreadWetGrip(const FDSTyreWearParams& P, FMetres Depth)
	{
		const double Legal = TreadWear(P, P.LegalTreadDepth);
		const double W = TreadWear(P, Depth);
		// 1 when new, WetWornGrip at the legal limit, and on down linearly to half of that when bald.
		if (W <= Legal) { return Lerp(1.0, P.WetWornGrip, W / std::max(Legal, 1e-6)); }
		return Lerp(P.WetWornGrip, 0.5 * P.WetWornGrip, (W - Legal) / std::max(1.0 - Legal, 1e-6));
	}

	// Damage a tyre can take (Phase 8 sets these). A hole lets the gas out through DSTyreThermal's orifice; once the
	// tyre is flat enough to bottom out, the rim meets the road.
	struct FDSTyreDamage
	{
		double LeakArea = 0.0;           // m^2: a nail still in the tread ~2e-7 (0.5 mm), an open 4 mm hole 1.3e-5
	};

	struct FDSRunFlatParams
	{
		FMetres RimCushion = 0.025;      // rubber left between the rim flange and the road when the tyre bottoms out
		double RimStiffness = 2.0e6;     // N/m once the rim is on the road
		double RimGrip = 0.3;            // friction multiplier with the rim on the road
		FMetres RimBlend = 0.005;        // deflection band the grip fades over
	};
}
