#pragma once

// Linear placeholder spring-damper per corner, with a stiff bump stop. Replaced in Phase 5.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleParams.h"
#include "Sim/Tyre/DSTyreVertical.h"

#include <algorithm>

namespace DS
{
	// Compression in metres (0 = full extension), velocity in m/s (+ compressing). Returns Fz >= 0.
	inline FNewtons EvalPlaceholderSuspension(const FDSSuspensionParams& P, FMetres Compression, double CompressionVelocity)
	{
		double F = P.SpringRate * Compression + P.Damping * CompressionVelocity;
		if (Compression > P.MaxCompression)
		{
			F += P.BumpStopRate * (Compression - P.MaxCompression);
		}
		return std::max(F, 0.0);
	}

	struct FDSCornerVertical
	{
		FMetres Compression = 0.0;
		FMetres TyreDeflection = 0.0;
		FNewtons TyreLoad = 0.0;
	};

	// Suspension and tyre in series with a massless wheel (Phase 5 adds the unsprung mass): the
	// suspension force equals the tyre load's component along the suspension axis,
	//   Ks*c + Ds*c' = Nz * (Kz*d + Cz*d'),  d = RoadInput - Nz*c,
	// solved for the new compression c with one implicit Euler step, which is stable at any Dt.
	// D0 is the tyre deflection of the previous step: it picks the linear region of a tyre that may be on its rim.
	inline FDSCornerVertical SolveCornerVertical(const FDSSuspensionParams& S, const FDSTyreVerticalParams& T, FMetres C0,
		bool bHasGround, double RoadInput, double RoadRate, double Nz, FSeconds Dt, FMetres D0 = 0.0)
	{
		// Linear spring about the current region, so the bump stop engages without a kink in time.
		const bool bOnBumpStop = C0 > S.MaxCompression;
		const double Ks = S.SpringRate + (bOnBumpStop ? S.BumpStopRate : 0.0);
		const double F0 = bOnBumpStop ? -S.BumpStopRate * S.MaxCompression : 0.0;
		const double Ds = S.Damping / Dt;

		FDSCornerVertical Out;
		if (bHasGround)
		{
			const double Cz = T.Damping * Nz * Nz / Dt;
			const bool bOnRim = T.RimDeflection > 0.0 && D0 > T.RimDeflection;
			const double Kt = T.Stiffness + (bOnRim ? T.RimStiffness : 0.0);
			const double Ft0 = bOnRim ? -T.RimStiffness * T.RimDeflection : 0.0;
			const double C = (Nz * (Kt * RoadInput + Ft0 + T.Damping * RoadRate) + (Ds + Cz) * C0 - F0)
				/ (Ks + Ds + Kt * Nz * Nz + Cz);
			const double Cn = std::max(C, 0.0);
			const double D = RoadInput - Nz * Cn;
			const double Load = EvalTyreVerticalForce(T, D, RoadRate - Nz * (Cn - C0) / Dt);
			if (Load > 0.0)
			{
				Out.Compression = Cn;
				Out.TyreDeflection = D;
				Out.TyreLoad = Load;
				return Out;
			}
		}
		// Off the ground: the spring extends the wheel against its damper.
		Out.Compression = std::max((Ds * C0 - F0) / (Ks + Ds), 0.0);
		Out.TyreDeflection = RoadInput - Nz * Out.Compression;
		return Out;
	}
}
