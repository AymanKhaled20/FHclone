#pragma once

// Tyre vertical model: a radial spring-damper between the road and the wheel centre, plus the
// loaded and effective rolling radii. Docs/Physics/04-tyres.md. Pure C++.

#include "Sim/DSMath.h"

#include <algorithm>

namespace DS
{
	struct FDSTyreVerticalParams
	{
		double Stiffness = 280000.0;      // kz, N/m (performance road tyre at road pressure: 250-300 kN/m)
		double Damping = 300.0;           // cz, N*s/m
		double RollingRadiusFactor = 1.0 / 3.0; // Re = R0 - factor * deflection
		FMetres RimDeflection = 0.0;      // deflection at which the rim meets the road (a flat tyre); 0: never
		double RimStiffness = 0.0;        // N/m added beyond RimDeflection
	};

	// Spring force of the tyre, plus the rim's once the tyre has bottomed out.
	inline FNewtons TyreSpringForce(const FDSTyreVerticalParams& P, FMetres Deflection)
	{
		const bool bOnRim = P.RimDeflection > 0.0 && Deflection > P.RimDeflection;
		return P.Stiffness * Deflection + (bOnRim ? P.RimStiffness * (Deflection - P.RimDeflection) : 0.0);
	}

	// Fz = max(0, kz * d + cz * d'), and 0 once the tyre lifts off (d <= 0).
	inline FNewtons EvalTyreVerticalForce(const FDSTyreVerticalParams& P, FMetres Deflection, double DeflectionRate)
	{
		if (Deflection <= 0.0) { return 0.0; }
		return std::max(TyreSpringForce(P, Deflection) + P.Damping * DeflectionRate, 0.0);
	}

	// Wheel centre to road: the moment arm of the tyre's longitudinal force.
	inline FMetres LoadedRadius(FMetres FreeRadius, FMetres Deflection)
	{
		return FreeRadius - std::max(Deflection, 0.0);
	}

	// Forward speed / spin rate when rolling freely: between the free and the loaded radius.
	inline FMetres EffectiveRollingRadius(const FDSTyreVerticalParams& P, FMetres FreeRadius, FMetres Deflection)
	{
		return FreeRadius - P.RollingRadiusFactor * std::max(Deflection, 0.0);
	}
}
