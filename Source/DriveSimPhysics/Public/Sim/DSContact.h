#pragma once

// Scene queries the tyre contact model needs. The physics-thread glue implements them with world
// scene queries; tests implement them analytically. The multi-point contact patch is built from
// these by FDSContactModel (Sim/Tyre/DSContactModel.h). Pure C++.

#include "Sim/DSMath.h"

namespace DS
{
	struct FDSRayHit
	{
		bool bHit = false;
		FVec3d Point;           // world, m
		FVec3d Normal = { 0.0, 0.0, 1.0 };
		FMetres Distance = 0.0; // along the query direction from its origin
		int SurfaceId = 0;      // index into the FDSSurfaceTable (Sim/Tyre/DSSurface.h); 0 is the default
		double Wetness = 0.0;   // 0 dry to 1 soaked, at the hit
		FMetres WaterDepth = 0.0; // standing water on the surface at the hit
	};

	class IDSContactProvider
	{
	public:
		virtual ~IDSContactProvider() = default;

		// First surface hit from Origin along unit Dir within Length metres (world space).
		virtual FDSRayHit Raycast(const FVec3d& Origin, const FVec3d& Dir, FMetres Length) const = 0;

		// First touch of a sphere of Radius swept from Origin along unit Dir. Point is the touch point and
		// Distance how far the centre travelled. Used when too few rays of the contact grid hit.
		virtual FDSRayHit SphereSweep(const FVec3d& Origin, const FVec3d& Dir, FMetres Length, FMetres Radius) const = 0;
	};

	// Infinite flat ground at height GroundZ; used by unit tests and as a fallback.
	class FDSFlatGround final : public IDSContactProvider
	{
	public:
		explicit FDSFlatGround(FMetres InGroundZ = 0.0) : GroundZ(InGroundZ) {}

		FDSRayHit Raycast(const FVec3d& Origin, const FVec3d& Dir, FMetres Length) const override
		{
			return Hit(Origin, Dir, Length, 0.0);
		}

		FDSRayHit SphereSweep(const FVec3d& Origin, const FVec3d& Dir, FMetres Length, FMetres Radius) const override
		{
			return Hit(Origin, Dir, Length, Radius);
		}

		FMetres GroundZ;

	private:
		FDSRayHit Hit(const FVec3d& Origin, const FVec3d& Dir, FMetres Length, FMetres Radius) const
		{
			FDSRayHit H;
			if (Dir.Z >= -1e-9 || Origin.Z - Radius < GroundZ) { return H; }
			const double T = (GroundZ + Radius - Origin.Z) / Dir.Z;
			if (T > Length) { return H; }
			H.bHit = true;
			H.Distance = T;
			H.Point = Origin + Dir * T - FVec3d{ 0.0, 0.0, Radius };
			return H;
		}
	};
}
