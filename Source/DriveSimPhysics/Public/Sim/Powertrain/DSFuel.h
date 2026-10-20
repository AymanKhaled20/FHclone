#pragma once

// Fuel system (Phase 4.2): tank level and mass, the pickup starving under sustained g on a low tank, refuelling and
// the range estimate. Docs/Physics/06-fuel.md. Pure C++.
//
// The engine reports its fuel flow (FDSEngineOutput::FuelFlow); StepFuel drains the tank by it and returns the supply
// the engine gets next step. The chassis mass in the params already holds ReferenceFraction of a full tank (the EU
// kerb mass is measured 90 % full); FuelPointMass gives the difference, carried at the tank.

#include "Sim/DSMath.h"

#include <cstdint>

namespace DS
{
	struct FDSFuelParams
	{
		double TankLitres = 63.0;
		double DensityKgPerLitre = 0.745;   // EN 228 petrol, 720-775 kg/m^3 at 15 C
		double ReferenceFraction = 0.9;     // fill the chassis mass was measured at
		FVec3d TankPosition;                // body frame: the fuel's centre of mass

		// Starvation: below StarvationLitres, horizontal g above StarvationG held for StarvationDelay uncovers the
		// pickup. The supply then cuts in random StutterSlot slots, more often the emptier the tank.
		double StarvationLitres = 8.0;
		double StarvationG = 0.8;
		FSeconds StarvationDelay = 1.5;
		FSeconds StarvationRecovery = 0.5;  // the pickup covers again once the g has stayed low this long
		FSeconds StutterSlot = 0.05;

		double LowFuelLitres = 9.0;          // the cluster's warning (Phase 12)
		FMetres RangeWindow = 20000.0;       // the range estimate averages consumption over about this distance
		double DefaultLitresPer100Km = 10.4; // until the car has driven: the cited WLTP combined midpoint
	};

	struct FDSFuelState
	{
		double Litres = 0.0;
		FSeconds HighGTime = 0.0;    // sustained high g so far
		FSeconds LowGTime = 0.0;     // time back under the threshold while starving
		bool bStarving = false;      // the pickup is uncovered
		// Distance-weighted moving average for the range estimate: fuel and distance, each decaying over RangeWindow.
		double AvgLitres = 0.0;
		FMetres AvgDistance = 0.0;
	};

	struct FDSFuelSupply
	{
		double Supply = 1.0;         // 0 or 1: whether the injectors get fuel next step
		bool bEmpty = false;
		bool bStarving = false;
	};

	DRIVESIMPHYSICS_API FDSFuelState MakeFuelState(const FDSFuelParams& P, double Litres);

	// Empty when usable; otherwise the problem.
	DRIVESIMPHYSICS_API const char* CheckFuelParams(const FDSFuelParams& P);

	// Drains FuelFlow (kg/s) for Dt and works out the supply. HorizontalAccel is the chassis acceleration in the ground
	// plane, m/s^2; Distance the ground covered this step. Step indexes the deterministic stutter pattern.
	DRIVESIMPHYSICS_API FDSFuelSupply StepFuel(const FDSFuelParams& P, FDSFuelState& S, double FuelFlow, double HorizontalAccel,
		FMetres Distance, FSeconds Dt, std::int64_t Step);

	// Adds up to Litres, as far as the tank holds; returns what went in.
	DRIVESIMPHYSICS_API double Refuel(const FDSFuelParams& P, FDSFuelState& S, double Litres);

	inline double FuelMassKg(const FDSFuelParams& P, const FDSFuelState& S) { return S.Litres * P.DensityKgPerLitre; }

	// Fuel mass beyond what the chassis mass includes (negative below the reference fill).
	inline double FuelPointMass(const FDSFuelParams& P, const FDSFuelState& S)
	{
		return (S.Litres - P.ReferenceFraction * P.TankLitres) * P.DensityKgPerLitre;
	}

	// Recent consumption, l/100 km, and the distance the tank holds at that rate, m.
	DRIVESIMPHYSICS_API double AverageLitresPer100Km(const FDSFuelParams& P, const FDSFuelState& S);
	DRIVESIMPHYSICS_API FMetres RangeEstimate(const FDSFuelParams& P, const FDSFuelState& S);
}
