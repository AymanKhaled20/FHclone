#pragma once

// Linear placeholder spring-damper per corner, with a stiff bump stop. Replaced in Phase 5.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleParams.h"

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
}
