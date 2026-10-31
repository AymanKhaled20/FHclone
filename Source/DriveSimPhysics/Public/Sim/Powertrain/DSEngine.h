#pragma once

// Combustion engine (Phase 4.1): torque map, friction and pumping losses, crank inertia, starter, idle control,
// stall and rev limiter. Docs/Physics/05-engine.md. Pure C++.
//
// Net crank torque at speed w, throttle-plate load L (manifold pressure ratio, 0..1):
//   T = (T_full(w) + T_fric(w)) * L * Spark * Fuel  -  T_fric(w)  -  T_pump * (1 - L)  +  T_starter
// T_full is the published brake-torque curve, so at full load the net torque reproduces it exactly. The
// friction is a Heywood-style mean effective pressure, fmep = a + b (N/1000) + c (N/1000)^2, on the displacement.
// The load comes from the plate's open area against the engine's demand: L = A / (A + (1 - A) rpm / RefRpm).
// The engine integrates its own speed only when nothing is coupled to it (StepEngine); the driveline solve
// (Phase 4.6) takes EvaluateEngine's torque and integrates the coupled inertia itself.

#include "Sim/DSMath.h"

#include <vector>

namespace DS
{
	struct FDSEngineParams
	{
		// Full-load brake torque, Nm, against crank speed, rad/s (increasing). Below the first point the torque
		// falls linearly to 0 at standstill; past the last it falls to 0 over another 15 % of that speed.
		std::vector<double> CurveSpeed;
		std::vector<double> CurveTorque;

		double FrictionT0 = 0.0;          // Nm: friction torque = T0 + T1 w + T2 w^2
		double FrictionT1 = 0.0;          // Nm s/rad
		double FrictionT2 = 0.0;          // Nm s^2/rad^2
		double PumpingTorque = 0.0;       // Nm of pumping loss with the plate shut (L = 0)
		double Inertia = 0.20;            // kg m^2: crank, flywheel, clutch drum

		double PedalExponent = 0.6;       // plate = pedal^exponent; drive modes change it (Phase 12)
		double LoadRefSpeed = 0.0;        // rad/s, RefRpm in the load law
		double IdleBypassMax = 0.08;      // largest open area the idle valve adds

		FRadPerSec IdleSpeed = 0.0;
		double IdleKp = 2e-3;             // bypass area per rad/s of error
		double IdleKi = 1e-2;             // per rad of integrated error

		FRadPerSec StallSpeed = 0.0;
		FRadPerSec OverrunCutSpeed = 0.0; // closed pedal above this cuts fuel...
		FRadPerSec OverrunResumeSpeed = 0.0; // ...until the engine falls below this

		FNewtonMetres StarterTorque = 120.0;  // at standstill, falling linearly to 0 at StarterFreeSpeed
		FRadPerSec StarterFreeSpeed = 0.0;
		FSeconds CrankTime = 0.7;             // cranking before the first firing
		FRadPerSec FireSpeed = 0.0;           // the engine fires only above this

		FRadPerSec RedlineSpeed = 0.0;        // hard fuel cut here
		FRadPerSec SoftCutWidth = 0.0;        // spark retard ramps in over the last stretch below the redline
		double SoftCutFloor = 0.8;            // spark efficiency at the redline
		FRadPerSec LimiterHysteresis = 0.0;   // fuel returns below redline minus this...
		FSeconds LimiterMinCut = 0.03;        // ...and not before the cut has lasted this long
		FRadPerSec OverRevSpeed = 0.0;        // speeds above this are recorded as over-rev damage (Phase 8)

		// Fuel (Phase 4.2): flow = gross indicated power / (efficiency x heating value) x enrichment.
		double IndicatedEfficiency = 0.39;    // gross indicated thermal efficiency
		double FuelHeatingValue = 42.5e6;     // J/kg, lower heating value of E5-E10 petrol
		double EnrichStartLoad = 0.9;         // full-load enrichment ramps in above this load...
		double EnrichMax = 0.12;              // ...to this much extra fuel at full load (lambda ~0.9, component protection)
	};

	// What makes the 992.2's engine: the published torque curve and displacement, the rest typical values
	// (Docs/Reference/911-carrera-992-2.md marks them as estimates).
	struct FDSEngineSpec
	{
		std::vector<double> CurveRpm;
		std::vector<double> CurveNm;
		double DisplacementM3 = 0.0;
		double MaxRpm = 0.0;
		double IdleRpm = 800.0;
	};

	DRIVESIMPHYSICS_API FDSEngineParams MakeEngineParams(const FDSEngineSpec& Spec);

	// Empty when usable; otherwise the problem.
	DRIVESIMPHYSICS_API const char* CheckEngineParams(const FDSEngineParams& P);

	struct FDSEngineInputs
	{
		double Pedal = 0.0;            // 0..1
		bool bIgnition = true;
		bool bStarter = false;
		double ThrottleLimit = 1.0;    // ECU override cap on the plate (TCS, ESC, limp mode)
		double SparkCut = 0.0;         // ECU torque cut request, 0..1 (TCS, upshift)
		FNewtonMetres AccessoryLoad = 0.0; // alternator, A/C: taken off the crank
		double FuelSupply = 1.0;       // from the tank (FDSFuelSupply): below 0.5 the injectors get nothing
		double LoadGain = 1.0;         // turbo overboost: the plate's load times this (DSTurbo.h)
		double LoadLimit = 1e9;        // the most charge the turbo's current boost allows (BoostLoadLimit); none by default
	};

	struct FDSEngineState
	{
		FRadPerSec Omega = 0.0;
		bool bRunning = false;
		bool bRunUp = false;          // has reached idle since firing; stall applies from then on
		bool bLimiterCut = false;
		bool bOverrunCut = false;
		FSeconds CutTime = 0.0;
		FSeconds CrankTime = 0.0;
		double IdleIntegral = 0.0;
		FRadPerSec PeakOverRev = 0.0; // highest speed seen above OverRevSpeed, 0 if none
	};

	struct FDSEngineOutput
	{
		FNewtonMetres Torque = 0.0;    // net at the crank, after losses and accessories
		double Load = 0.0;             // manifold pressure ratio, after the turbo's limit
		double DemandLoad = 0.0;       // what the plate asks for (the turbo's target follows it)
		double Plate = 0.0;            // plate opening the pedal and idle valve give
		bool bFuelCut = false;         // limiter cut this step: audio's bounce stutter
		bool bStalled = false;         // stalled this step
		double FuelFlow = 0.0;         // kg/s the injectors deliver
		FDSEngineState Next;           // control state after Dt (Omega unchanged); commit once Omega is final
	};

	// Torque at S.Omega and the control state after Dt. Speeds above the redline under drive also stay in fuel cut.
	DRIVESIMPHYSICS_API FDSEngineOutput EvaluateEngine(const FDSEngineParams& P, const FDSEngineState& S, const FDSEngineInputs& In, FSeconds Dt);

	// The uncoupled engine (clutch open, or a dyno): evaluate, then integrate the speed against LoadTorque.
	DRIVESIMPHYSICS_API FDSEngineOutput StepEngine(const FDSEngineParams& P, FDSEngineState& S, const FDSEngineInputs& In, FNewtonMetres LoadTorque, FSeconds Dt);

	// Full-load brake torque at w, Nm.
	DRIVESIMPHYSICS_API double FullLoadTorque(const FDSEngineParams& P, FRadPerSec W);
	DRIVESIMPHYSICS_API double FrictionTorque(const FDSEngineParams& P, FRadPerSec W);

	// Over-rev damage measure for Phase 8: fractional excess of the peak over the redline.
	inline double OverRevSeverity(const FDSEngineParams& P, const FDSEngineState& S)
	{
		return S.PeakOverRev > 0.0 ? (S.PeakOverRev - P.RedlineSpeed) / P.RedlineSpeed : 0.0;
	}
}
