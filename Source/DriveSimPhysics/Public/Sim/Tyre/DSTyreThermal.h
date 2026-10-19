#pragma once

// Tyre thermal model (Phase 3.4): three lumped nodes per tyre, the tread surface Ts, the carcass Tc and the
// inflation gas Tg, plus the gas mass, from which the pressure follows. Docs/Physics/04-tyres.md, "Temperature,
// pressure and wear". Pure C++.
//
//   Cs dTs/dt = eta Pslip + (1 - r) Proll - Gsc (Ts - Tc) - Gsa(V) (Ts - Tair) - Gsr (Ts - Troad)
//   Cc dTc/dt = r Proll + Gsc (Ts - Tc) - Gcg (Tc - Tg) - Gca(V) (Tc - Tair)
//   Cg dTg/dt = Gcg (Tc - Tg) - Ggr (Tg - Tair)            gas -> rim -> air (the brakes heat the rim in Phase 5)
//   G(V) = (h0 + h1 V^0.8) A                               forced convection, tread and sidewalls
//   p_abs = m R Tg / V                                     ideal gas in a constant volume
// Pslip is the frictional power of the patch, |Fx Vsx| + |Fy Vsy|; a share eta heats the tread and the rest the
// road. Proll is the rolling resistance power My |omega|, the carcass hysteresis. One implicit Euler step per call,
// so any Dt is stable. A hole (puncture, Phase 8) lets the gas out through an orifice.

#include "Sim/DSMath.h"
#include "Sim/Tyre/DSTyreParams.h"

namespace DS
{
	using FKelvin = double;

	inline constexpr double AtmosphericPressure = 101325.0;  // Pa
	inline constexpr double AirGasConstant = 287.05;         // J/(kg K)
	inline constexpr double AirCv = 718.0;                   // J/(kg K), constant volume
	inline constexpr FKelvin CelsiusZero = 273.15;

	// Values marked (est.) are estimates from the tyre's build, not measurements: Docs/Physics/04-tyres.md.
	struct FDSTyreThermalParams
	{
		double SurfaceHeatCapacity = 1500.0;   // J/K: ~0.8 kg of tread rubber at 1.8 kJ/(kg K) (est.)
		double CarcassHeatCapacity = 12000.0;  // J/K: the rest of a ~11 kg tyre, rubber, steel and textile (est.)
		double SurfaceCarcassConductance = 60.0; // W/K through the tread (est.)
		double CarcassGasConductance = 30.0;   // W/K: ~35 W/(m^2 K) over the inner liner (est.)
		double GasRimConductance = 4.0;        // W/K: gas -> wheel -> air (est.)
		double ConvectionH0 = 10.0;            // W/(m^2 K) at rest
		double ConvectionH1 = 5.0;             // W/(m^2 K) per (m/s)^0.8 (flat-plate forced convection, est.)
		double RoadConductance = 20.0;         // W/K tread -> road through the patch, at FNOMIN (est.)
		double WetCooling = 2.0;               // a soaked road multiplies tread convection and road conduction by 1 + this (est.)
		double SlipHeatShare = 0.7;            // eta: share of the slip power that heats the tread
		double RollingHeatToCarcass = 0.85;    // r: share of the rolling loss that heats the carcass

		// Grip versus the tread temperature (0.6 Ts + 0.4 Tc): a multiplier on LMUX and LMUY that is 1 at the
		// optimum and falls along a Gaussian towards a floor on either side. Road compound (est.).
		FKelvin OptimumTemperature = CelsiusZero + 80.0;
		double ColdWidth = 40.0;               // K
		double HotWidth = 35.0;                // K
		double ColdGrip = 0.90;                // floor far below the optimum
		double HotGrip = 0.85;                 // floor far above it
		double GripSurfaceWeight = 0.6;

		bool bSimulateHeat = true;             // false holds the temperatures where they are set (tests, assists)
		double LeakDischargeCoefficient = 0.6; // of a puncture hole, as a sharp-edged orifice

		// Surroundings until the weather system (Phase 16) supplies them.
		FKelvin AirTemperature = CelsiusZero + 20.0;
		FKelvin RoadTemperature = CelsiusZero + 25.0;
	};

	// Sizes that follow from the tyre's dimensions.
	struct FDSTyreGeometry
	{
		double GasVolume = 0.03;      // m^3, torus between the rim and the tread
		double TreadArea = 0.5;       // m^2, outer running surface
		double SidewallArea = 0.3;    // m^2, both sidewalls
	};

	DRIVESIMPHYSICS_API FDSTyreGeometry MakeTyreGeometry(const FDSMagicFormulaParams& P);

	struct FDSTyreThermalState
	{
		FKelvin Surface = CelsiusZero + 20.0;
		FKelvin Carcass = CelsiusZero + 20.0;
		FKelvin Gas = CelsiusZero + 20.0;
		double GasMass = 0.0;         // kg
	};

	struct FDSTyreThermalInput
	{
		double SlipPower = 0.0;       // W, |Fx Vsx| + |Fy Vsy|
		double RollingPower = 0.0;    // W, My |omega|
		double Speed = 0.0;           // m/s of the wheel through the air
		FNewtons Fz = 0.0;            // 0 off the ground: no road conduction
		double LeakArea = 0.0;        // m^2 hole in the tyre
		double Wetness = 0.0;         // of the road under it, 0 to 1: water carries heat off the tread
	};

	// Tyre at the air temperature, inflated to the gauge pressure SetPressure (Pa).
	DRIVESIMPHYSICS_API FDSTyreThermalState MakeColdTyre(const FDSTyreThermalParams& TP, const FDSTyreGeometry& G, double SetPressure);

	// Gauge pressure, Pa (0 when flat).
	DRIVESIMPHYSICS_API double TyreGaugePressure(const FDSTyreGeometry& G, const FDSTyreThermalState& S);

	DRIVESIMPHYSICS_API FDSTyreThermalState StepTyreThermal(const FDSTyreThermalParams& TP, const FDSTyreGeometry& G,
		const FDSMagicFormulaParams& P, const FDSTyreThermalState& S, const FDSTyreThermalInput& In, FSeconds Dt);

	// Friction multiplier from the tread temperature, in (0, 1].
	DRIVESIMPHYSICS_API double TyreTemperatureGrip(const FDSTyreThermalParams& TP, const FDSTyreThermalState& S);
}
