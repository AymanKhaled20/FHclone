#pragma once

// Road surfaces (Phase 3.5): what the tyre is standing on, and what that does to its grip.
// Data/Surfaces/surfaces.json holds one entry per surface; Docs/Physics/04-tyres.md, "Surfaces". Pure C++.
//
// Per wheel and step the contact patch reports a surface id plus the local wetness and water depth. From those,
// the tyre's pressure and tread depth and its speed, EvaluateSurfaceGrip() gives the multipliers the tyre uses:
// LMUX/LMUY (peak friction), LKX/LKY (slip stiffness: loose surfaces widen the slip curve), an addition to the
// rolling resistance coefficient, and the share of the load the road still carries once the tyre aquaplanes.

#include "Sim/DSMath.h"

#include <string>
#include <vector>

namespace DS
{
	struct FDSSurface
	{
		std::string Id;                    // stable key, used by UDSPhysicalMaterial::SurfaceId
		std::string Name;
		double MuX = 1.0, MuY = 1.0;       // peak friction scale on the dry surface (LMUX, LMUY)
		double MuWetX = 0.65, MuWetY = 0.65; // fully wet, with a new tread; the water film comes on top
		double RollingResistance = 0.0;    // added to the tyre's rolling resistance coefficient
		double Sinkage = 0.0;              // 0 (hard) to 1 (deep sand): the loose-surface shape, see SlipStiffness
		FMetres RoughnessAmplitude = 0.0;  // peak height of the surface texture the patch rides on
		FMetres RoughnessWavelength = 1.0;
		FMetres WaterDepthCapacity = 0.0;  // water held in the texture (or soaked up) before a film lifts the tyre
		std::string Audio;                 // tags for Phase 13 audio and the particle systems
		std::string Particles;
	};

	// Index 0 is the default surface: anything without a mapped physical material is that.
	struct FDSSurfaceTable
	{
		std::vector<FDSSurface> Surfaces;

		// Index of the surface with this id, or -1.
		int Find(const std::string& Id) const
		{
			for (size_t i = 0; i < Surfaces.size(); ++i) { if (Surfaces[i].Id == Id) { return static_cast<int>(i); } }
			return -1;
		}

		// The surface at Index; the default for an index out of range, or a dry reference surface for an empty table.
		const FDSSurface& Get(int Index) const
		{
			static const FDSSurface Reference = { "asphalt", "Dry asphalt" };
			if (Surfaces.empty()) { return Reference; }
			return Index >= 0 && Index < static_cast<int>(Surfaces.size()) ? Surfaces[Index] : Surfaces[0];
		}
	};

	struct FDSSurfaceParseResult
	{
		bool bOk = false;
		std::string Error;
	};

	// Parses surfaces.json text (UTF-8). Every surface needs an id, its friction and its rolling resistance; the
	// rest has defaults. Ids must be unique and values in range. On failure Out is left empty.
	DRIVESIMPHYSICS_API FDSSurfaceParseResult ParseSurfaces(const std::string& Json, FDSSurfaceTable& Out);

	// Where the patch is: wetness 0 (dry) to 1 (soaked), standing water depth on top of the surface.
	struct FDSSurfaceConditions
	{
		double Wetness = 0.0;
		FMetres WaterDepth = 0.0;
	};

	// What the tyre brings: inflation, tread and speed.
	struct FDSSurfaceTyre
	{
		double GaugePressure = 260000.0; // Pa
		FMetres TreadDepth = 0.008;
		double TreadWetFactor = 1.0;     // TreadWetGrip(): a worn tread clears less water
		double Speed = 0.0;              // m/s, forward speed of the patch over the ground
	};

	struct FDSAquaplaneParams
	{
		// Horne's dynamic hydroplaning speed, V = 10.35 sqrt(p) mph with p in psi (NASA TN D-2056, 1963):
		// 6.34 km/h per sqrt(kPa), for a film deeper than the tread can clear.
		double HorneCoefficient = 6.34;      // km/h / sqrt(kPa)
		double GrooveVoidFraction = 0.3;     // tread grooves: depth x this is the water they channel away (est.)
		FMetres ReferenceFilm = 0.0025;      // a film this deep (beyond the grooves) or more gives Horne's speed
		double DepthExponent = 0.2;          // thinner films raise the onset speed as (ReferenceFilm / film)^this (est.)
		double TransitionBand = 0.15;        // the road's share of the load falls over onset x (1 -+ this)
		double MinRoadShare = 0.03;          // water shear and the odd asperity: never quite zero
	};

	// Speed (m/s) above which the tyre lifts off a water film of FilmDepth; infinite when there is no film left
	// once the grooves have taken their share.
	DRIVESIMPHYSICS_API double AquaplaneOnsetSpeed(const FDSAquaplaneParams& A, double GaugePressure,
		FMetres TreadDepth, FMetres FilmDepth);

	// Share of the patch the road still carries at Speed: 1 below the band, MinRoadShare above it.
	DRIVESIMPHYSICS_API double AquaplaneRoadShare(const FDSAquaplaneParams& A, double Speed, double Onset);

	struct FDSSurfaceGrip
	{
		double MuX = 1.0, MuY = 1.0;       // LMUX, LMUY multipliers, aquaplaning included
		double SlipStiffness = 1.0;        // LKX, LKY multiplier
		double RollingResistance = 0.0;    // added to the rolling resistance coefficient
		double RoadShare = 1.0;            // 1 on the road, towards 0 aquaplaning
		double AquaplaneSpeed = 0.0;    // m/s, onset speed for these conditions (infinite: none)
	};

	// Slip stiffness. On a hard surface the tread's stiffness does not depend on the friction, so a slippery hard
	// surface (wet, ice) peaks at a smaller slip. Loose ground shears itself: there the stiffness falls with the
	// friction too, and the sinkage widens it further, so gravel, grass and sand peak at a larger slip than asphalt.
	// Multiplier: lerp(1, mu, looseness) / (1 + SinkageSlipWidening x sinkage), looseness = min(sinkage / LooseSinkage, 1).
	constexpr double SinkageSlipWidening = 2.0;
	constexpr double LooseSinkage = 0.1;

	// Dry friction blends to the tread-scaled wet friction by wetness; a water film deeper than the surface
	// holds then lifts the tyre at speed.
	DRIVESIMPHYSICS_API FDSSurfaceGrip EvaluateSurfaceGrip(const FDSSurface& S, const FDSSurfaceConditions& C,
		const FDSSurfaceTyre& T, const FDSAquaplaneParams& A = FDSAquaplaneParams());

	// Height (m) of the surface texture at world (X, Y): smooth 2D value noise, two octaves, bounded by the
	// amplitude, the same at the same place every time. The contact model adds it to the patch penetration.
	DRIVESIMPHYSICS_API FMetres SurfaceRoughness(const FDSSurface& S, double X, double Y);
}
