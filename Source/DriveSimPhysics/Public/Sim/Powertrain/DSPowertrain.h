#pragma once

// The engine, turbo, clutches and gearbox driving the axle (Phase 4.4). Docs/Physics/08-clutch-gearbox.md.
// Pure C++.
//
// Each physics step: the gearbox decides the gear and the clutches' capacities, the engine is evaluated once at its
// current speed (with the gearbox's ignition cut or blip, and the turbo's boost), and the turbo steps. Then in each
// wheel substep the coupling solve finds the clutch torques against the driven wheels' response, and the engine's
// speed is integrated with them. The axle torque reaches the driven wheels through the output shaft's inertia,
// the differentials and the half-shafts (DSDriveline.h).

#include "Sim/DSVehicleInputs.h"
#include "Sim/Powertrain/DSClutch.h"
#include "Sim/Powertrain/DSEngine.h"
#include "Sim/Powertrain/DSFuel.h"
#include "Sim/Powertrain/DSGearbox.h"
#include "Sim/Powertrain/DSTurbo.h"

namespace DS
{
	struct FDSPowertrainState
	{
		bool bHasEngine = false;     // false on cars that run the placeholder drive
		FDSEngineState Engine;
		FDSTurboState Turbo;
		FDSGearboxState Gearbox;

		// The last step, for display, telemetry and audio.
		FNewtonMetres EngineTorque = 0.0;   // net at the crank
		double Pedal = 0.0;                 // what the engine got: the driver's, or the blip
		double BoostTarget = 0.0;           // bar gauge the wastegate holds to
		double BlowOff = 0.0;               // > 0 on the step the blow-off valve opens: intensity 0..1
		double TurboShaft = 0.0;            // normalised turbine speed
		bool bFuelCut = false;              // limiter cut (audio's bounce stutter)
		bool bGrind = false;                // a grind started this step
		FNewtonMetres ClutchTorque[2] = { 0.0, 0.0 };
		FRadPerSec ClutchSlip[2] = { 0.0, 0.0 }; // engine minus the gear's side
		FNewtonMetres AxleTorque = 0.0;
	};

	// An engine running at idle, as the car spawns (the key comes in Phase 12).
	DRIVESIMPHYSICS_API FDSPowertrainState MakeRunningPowertrain(const FDSEngineParams& Engine);

	struct FDSPowertrainParamsRef
	{
		const FDSEngineParams* Engine = nullptr;
		const FDSTurboParams* Turbo = nullptr;
		const FDSGearboxParams* Gearbox = nullptr;
	};

	// What the step applies, set up before the wheel substeps.
	struct FDSPowertrainStep
	{
		FDSClutchLink Links[2];
		FDSEngineOutput Engine;     // evaluated at the step's start
		bool bParkLock = false;
		double SlipEnergy[2] = { 0.0, 0.0 }; // J dissipated in each clutch this step
		FDSCouplingResult Coupling;          // the last substep's
	};

	// The gearbox's turning parts as the axle feels them: each input shaft with a gear engaged, by its overall
	// ratio squared. (A PDK's idle shaft turns with its pre-selected gear too; only shifts engage it here.)
	inline double ReflectedGearboxInertia(const FDSPowertrainParamsRef& P, const FDSPowertrainStep& Step)
	{
		return P.Gearbox->InputShaftInertia * (Step.Links[0].Ratio * Step.Links[0].Ratio + Step.Links[1].Ratio * Step.Links[1].Ratio);
	}

	// TorqueLimit: the traction control's share of the engine's torque (Aids/DSTCS.h), 1 for all; taken by the ignition.
	DRIVESIMPHYSICS_API FDSPowertrainStep BeginPowertrainStep(const FDSPowertrainParamsRef& P, FDSPowertrainState& S, const FDSVehicleInputs& Inputs,
		FRadPerSec AxleSpeed, double Speed, double LateralAccel, const FDSFuelSupply& Supply, FSeconds Dt, double TorqueLimit = 1.0);

	// One wheel substep: the axle torque the clutches deliver, given how the axle responds to it.
	DRIVESIMPHYSICS_API FNewtonMetres SolvePowertrainSubstep(const FDSPowertrainParamsRef& P, FDSPowertrainStep& Step, const FDSPowertrainState& S,
		FRadPerSec AxleSpeed, const FDSAxleResponse& Axle, FSeconds H);

	// After the wheels moved: the engine's speed, the clutch lock and the slip heat.
	DRIVESIMPHYSICS_API void FinishPowertrainSubstep(const FDSPowertrainParamsRef& P, FDSPowertrainStep& Step, FDSPowertrainState& S,
		FRadPerSec AxleSpeed, FRadPerSec AxleSpeedNew, FSeconds H);

	// Commit the engine's control state and the clutches' temperatures.
	DRIVESIMPHYSICS_API void EndPowertrainStep(const FDSPowertrainParamsRef& P, const FDSPowertrainStep& Step, FDSPowertrainState& S, FSeconds Dt);
}
