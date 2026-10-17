#pragma once

// Multi-point tyre contact: a grid of rays under each wheel, a short memory of the road samples
// they found, and an effective road plane fitted to them. Docs/Physics/04-tyres.md. Pure C++.

#include "Sim/DSContact.h"
#include "Sim/DSMath.h"

namespace DS
{
	struct FDSContactParams
	{
		int NumLong = 5;                  // rows along the wheel heading
		int NumLat = 3;                   // columns across the tread
		double LongSpan = 0.75;           // outer rows at +-LongSpan * radius
		double LatSpan = 0.8;             // outer columns at +-LatSpan * half width
		bool bHistory = true;             // remember samples while they stay under the tyre
		FSeconds HistoryMaxAge = 0.25;
		FMetres HistoryMergeDistance = 0.01; // a new sample replaces old ones this close
		FMetres ShoulderRadius = 0.03;    // tread shoulder rounding
		FMetres WeightFloor = 1e-4;       // plane-fit weight of a sample just touching the tyre
		FMetres WeightFalloff = 0.01;     // below the tyre the weight falls by e every this far
		FMetres SlopePriorLength = 0.01;  // the hit normals count like samples spread this far apart
		int MinRayHits = 3;               // fewer hits -> sphere-sweep fallback
		FMetres MaxStepPerQuery = 1.0;    // the wheel moving further than this clears the history (teleport)
	};

	struct FDSContactPatch
	{
		bool bHasGround = false;  // some sample is under the tyre: Deflection and Normal are valid
		bool bContact = false;    // Deflection > 0
		FVec3d Point;             // patch centre on the effective road plane, world
		FVec3d Normal = { 0.0, 0.0, 1.0 }; // effective road plane normal, world
		FMetres Deflection = 0.0; // radial tyre deflection at the queried wheel centre; < 0 is a gap
		int SurfaceId = 0;        // these three from the deepest sample
		double Wetness = 0.0;
		FMetres WaterDepth = 0.0;
		int NumRayHits = 0;
		int NumSamples = 0;       // rays plus remembered samples used in the fit
		bool bSphereFallback = false;
	};

	class DRIVESIMPHYSICS_API FDSContactModel
	{
	public:
		static constexpr int MaxSamples = 256;

		void Reset() { NumStored = 0; bHasLastHub = false; }

		// Wheel centre Hub, chassis Up (the suspension axis), wheel Forward (steered heading), free
		// radius and tread width. Time orders the remembered samples.
		FDSContactPatch Evaluate(const FDSContactParams& Params, const IDSContactProvider& Provider, const FVec3d& Hub,
			const FVec3d& Up, const FVec3d& Forward, FMetres Radius, FMetres Width, FSeconds Time);

		int NumRemembered() const { return NumStored; }

	private:
		struct FSample
		{
			FVec3d Point;
			FVec3d Normal;
			FSeconds Time = 0.0;
			int SurfaceId = 0;
			double Wetness = 0.0;
			FMetres WaterDepth = 0.0;
		};

		FSample Stored[MaxSamples];
		int NumStored = 0;
		FVec3d LastHub;
		bool bHasLastHub = false;
	};
}
