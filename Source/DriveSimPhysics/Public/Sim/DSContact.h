#pragma once

// Wheel-to-road contact query. The physics-thread glue implements it with world scene queries;
// tests implement it analytically. Phase 3 replaces the single ray with a multi-ray/cylinder sweep.

#include "Sim/DSMath.h"

namespace DS
{
	struct FDSContactPatch
	{
		bool bHit = false;
		FVec3d Point;          // world, m
		FVec3d Normal = { 0.0, 0.0, 1.0 };
		FMetres Distance = 0.0; // along the query direction from its origin
		int SurfaceId = 0;
	};

	class IDSContactProvider
	{
	public:
		virtual ~IDSContactProvider() = default;

		// Cast from Origin along unit Dir up to Length metres (world space).
		virtual FDSContactPatch QueryWheel(int Wheel, const FVec3d& Origin, const FVec3d& Dir, FMetres Length,
			FMetres Radius, FMetres Width) const = 0;
	};

	// Infinite flat ground at height GroundZ; used by unit tests and as a fallback.
	class FDSFlatGround final : public IDSContactProvider
	{
	public:
		explicit FDSFlatGround(FMetres InGroundZ = 0.0) : GroundZ(InGroundZ) {}

		FDSContactPatch QueryWheel(int, const FVec3d& Origin, const FVec3d& Dir, FMetres Length, FMetres, FMetres) const override
		{
			FDSContactPatch Patch;
			if (Dir.Z >= -1e-9) { return Patch; }
			const double T = (GroundZ - Origin.Z) / Dir.Z;
			if (T < 0.0 || T > Length) { return Patch; }
			Patch.bHit = true;
			Patch.Distance = T;
			Patch.Point = Origin + Dir * T;
			return Patch;
		}

		FMetres GroundZ;
	};
}
