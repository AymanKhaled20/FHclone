#pragma once

// Gearbox (Phase 4.4): the 8-speed PDK (dual clutch) with its automatic shift logic and paddle mode, and an
// H-pattern manual with a clutch pedal for wheel users. Docs/Physics/08-clutch-gearbox.md. Pure C++.
//
// The gearbox is the control side: each step it decides the gear and what each clutch may carry (FDSClutchLink),
// plus the ignition cut and throttle blip a shift asks of the engine. The clutches' torques come from the coupling
// solve (DSClutch.h).
//
// PDK: odd gears on clutch 0, even gears and reverse on clutch 1, so the next gear is always pre-selected.
//   Upshift: the torque phase hands the engine's torque from the off-going to the on-coming clutch, then the
//   inertia phase pulls the engine down to the new gear's speed on the on-coming clutch (with an ignition cut),
//   timed to lock at the configured shift time. Downshift: the off-going clutch lets go, the engine blips up to the
//   new gear's speed (the on-coming clutch drags it if the blip falls short), and the on-coming clutch locks.
//   Pulling away and creeping, the clutch slips under control; held on the brake, it opens.

#include "Sim/DSMath.h"
#include "Sim/Powertrain/DSClutch.h"

#include <cstdint>
#include <vector>

namespace DS
{
	struct FDSEngineParams;

	enum class EDSGearboxMode : std::uint8_t
	{
		Auto = 0,      // PDK in D; a paddle gives manual control for ManualHoldTime
		Manual = 1,    // PDK on the paddles
		HPattern = 2,  // manual gearbox with a clutch pedal: no protection
	};

	struct FDSGearboxParams
	{
		std::vector<double> GearRatios;   // 1st first
		double ReverseRatio = 0.0;
		double FinalDrive = 0.0;
		double Efficiency = 0.88;         // crank to wheels in the most efficient gear (the one nearest 1:1)
		// Crank to wheels in each gear, final drive included (MakeGearboxParams); empty: Efficiency in every gear.
		std::vector<double> GearEfficiency;
		double ReverseEfficiency = 0.0;   // 0: Efficiency
		// kg*m^2 at crank speed: one input shaft with its clutch plates and gears. The engaged gear reflects it to
		// the axle by the overall ratio squared (DSPowertrain.h, ReflectedGearboxInertia).
		double InputShaftInertia = 0.0;
		FDSClutchParams Clutch;           // each of the PDK's two clutches, or the H-pattern's one

		// Shift times: request to the on-coming clutch locking (Normal mode; drive modes change them in Phase 12).
		FSeconds UpshiftTime = 0.15;
		FSeconds DownshiftTime = 0.20;   // the blip's target; the engine's own pull sets the real time
		double TorquePhaseShare = 0.4;    // upshift: the handover's share of the shift; the rest is the inertia phase
		double ReleaseShare = 0.3;        // downshift: the off-going clutch lets go over this share
		double UpshiftSparkCut = 0.4;     // ignition cut through the inertia phase
		FNewtonMetres DownshiftDrag = 60.0; // most the on-coming clutch drags the engine up a downshift
		FSeconds BlipHorizon = 0.05;      // the blip aims to reach the new speed no sooner than this ahead

		// Shift map, engine rpm against the pedal (linear from light to full).
		double UpRpmLight = 2000.0, UpRpmFull = 7200.0;
		double DownRpmLight = 1100.0, DownRpmFull = 3600.0;
		double DownTargetShare = 0.75;    // a downshift drops to the lowest gear under this share of the upshift rpm
		FSeconds MinShiftInterval = 0.4;  // between automatic shifts
		double CornerHoldAccel = 0.4 * 9.80665; // m/s^2 lateral: no automatic upshift (except near the limiter)
		double ProtectRpm = 200.0;        // PDK refuses downshifts past the redline plus this
		FSeconds ManualHoldTime = 5.0;

		// Clutch control at low speed.
		FNewtonMetres CreepTorque = 40.0; // at the crank, pedal off and brake released
		double CreepBrake = 0.3;          // brake pedal that cancels the creep
		double PullAwayRpmFull = 2500.0;  // engine speed held while pulling away flat out (no launch control)
		double PullAwayBelowRpm = 950.0;  // on the throttle the clutch starts to slip only below this speed in gear
		double PullAwayGain = 3.0;        // Nm of capacity per rad/s of engine speed above the pull-away speed

		// H-pattern clutch pedal (1 = pressed): the clutch starts to bite here and is fully home here.
		double BiteStart = 0.8, BiteEnd = 0.2;

		double ParkSpeed = 2.0 / 3.6;    // the pawl only drops in below this
		FNewtonMetres ParkLockTorque = 20000.0; // at the driven axle
	};

	// The gearbox as the vehicle data gives it; the clutch capacity, the shift behaviour, the split of the losses
	// over the gears and the input shafts' inertia are estimates. Efficiency: crank to wheels in the best gear.
	DRIVESIMPHYSICS_API FDSGearboxParams MakeGearboxParams(const std::vector<double>& GearRatios, double ReverseRatio, double FinalDrive,
		double Efficiency, FNewtonMetres PeakEngineTorque);

	// Tooth friction of a gear pair against a 1:1 pair on the same centres: (1 + u)^2 / 4u, with u the tooth ratio
	// (the gear ratio, or its inverse for an overdrive). 1 at 1:1, 1.77 at 4.89:1.
	inline double MeshLossFactor(double Ratio)
	{
		const double U = Ratio >= 1.0 ? Ratio : 1.0 / std::max(Ratio, 1e-6);
		return (1.0 + U) * (1.0 + U) / (4.0 * U);
	}

	// Empty when usable; otherwise the problem.
	DRIVESIMPHYSICS_API const char* CheckGearboxParams(const FDSGearboxParams& P);

	inline int NumGears(const FDSGearboxParams& P) { return static_cast<int>(P.GearRatios.size()); }

	// Crank speed / axle speed in a gear: -1 reverse, 0 neutral, 1..N.
	inline double OverallRatio(const FDSGearboxParams& P, int Gear)
	{
		if (Gear > 0 && Gear <= NumGears(P)) { return P.GearRatios[Gear - 1] * P.FinalDrive; }
		return Gear < 0 ? -P.ReverseRatio * P.FinalDrive : 0.0;
	}

	// Crank to wheels in a gear: -1 reverse, 1..N; 1 in neutral, which carries nothing.
	inline double GearEfficiency(const FDSGearboxParams& P, int Gear)
	{
		if (Gear == 0) { return 1.0; }
		if (Gear < 0) { return P.ReverseEfficiency > 0.0 ? P.ReverseEfficiency : P.Efficiency; }
		return Gear <= static_cast<int>(P.GearEfficiency.size()) ? P.GearEfficiency[Gear - 1] : P.Efficiency;
	}

	// The PDK clutch that drives a gear: 0 for odd gears, 1 for even gears and reverse.
	inline int ClutchFor(int Gear) { return Gear > 0 && Gear % 2 == 1 ? 0 : 1; }

	// Road speed in a gear at an engine speed, for a rolling radius: rpm 2 pi Re / (60 ratio final drive).
	inline double GearSpeed(const FDSGearboxParams& P, int Gear, FRadPerSec EngineSpeed, FMetres RollingRadius)
	{
		const double R = OverallRatio(P, Gear);
		return R != 0.0 ? EngineSpeed * RollingRadius / std::abs(R) : 0.0;
	}

	struct FDSGearboxInputs
	{
		EDSGearboxMode Mode = EDSGearboxMode::Auto;
		int Selector = 1;            // PDK: 1 drive, 0 neutral, -1 reverse. H-pattern: the lever's gear, -1..N
		int ShiftUps = 0;            // paddle presses so far
		int ShiftDowns = 0;
		bool bPark = false;
		double Pedal = 0.0;          // throttle 0..1
		double Brake = 0.0;
		double ClutchPedal = 0.0;    // H-pattern, 1 = pressed
		FRadPerSec EngineSpeed = 0.0;
		FNewtonMetres EngineTorque = 0.0; // net, last step
		bool bEngineRunning = true;
		FRadPerSec AxleSpeed = 0.0;  // the output shaft after the final drive (DSDriveline.h)
		double Speed = 0.0;          // m/s forward, signed
		double LateralAccel = 0.0;   // m/s^2
	};

	struct FDSGearboxState
	{
		int Gear = 0;                // engaged: -1 reverse, 0 neutral, 1..N
		int NextGear = 0;            // the on-coming gear while a PDK shift runs, 0 otherwise
		FSeconds ShiftClock = 0.0;
		FSeconds SinceShift = 1e9;
		FSeconds ManualHold = 0.0;
		int Locked = -1;             // the clutch locked to the engine (coupling solve), -1 if none
		bool bPullingAway = false;   // in gear, engine running, the clutch under slip control: moving off, creeping, or held open on the brake
		FDSClutchState Clutch[2];
		int ShiftUps = 0, ShiftDowns = 0; // paddle presses already acted on (or dropped)
		bool bParked = false;        // pawl engaged
		bool bGrinding = false;      // H-pattern: a gear pushed in without the clutch
		int Grinds = 0;              // grind events so far (audio, Phase 8 wear)
		int Shifts = 0;              // completed shifts
		FSeconds LastShiftTime = 0.0; // request to lock of the last completed shift
		FRadPerSec PrevAxleSpeed = 0.0;
		bool bHasPrevAxle = false;
		double AxleAccel = 0.0;      // rad/s^2, filtered
		EDSGearboxMode Mode = EDSGearboxMode::Auto;
	};

	struct FDSGearboxCommand
	{
		FDSClutchLink Links[2];
		double SparkCut = 0.0;       // ignition cut request, 0..1
		double MinPedal = 0.0;       // throttle blip: the engine gets at least this pedal
		bool bParkLock = false;
		bool bGrind = false;         // a grind started this step
	};

	// The shift map at a pedal, rpm.
	inline double UpshiftRpm(const FDSGearboxParams& P, double Pedal) { return P.UpRpmLight + (P.UpRpmFull - P.UpRpmLight) * Clamp(Pedal, 0.0, 1.0); }
	inline double DownshiftRpm(const FDSGearboxParams& P, double Pedal) { return P.DownRpmLight + (P.DownRpmFull - P.DownRpmLight) * Clamp(Pedal, 0.0, 1.0); }

	// One control step: shifts, clutch capacities and engine requests.
	DRIVESIMPHYSICS_API FDSGearboxCommand StepGearbox(const FDSGearboxParams& P, const FDSEngineParams& Engine, FDSGearboxState& S,
		const FDSGearboxInputs& In, FSeconds Dt);
}
