#pragma once

// Stand-in until the gearbox (4.4) and the coupled driveline (4.6): the placeholder drive still pushes the car, and
// the real engine model runs behind it to say what that costs. Each step it picks a gear on the real ratios, takes the
// engine speed from the driven wheels, finds the pedal that gives the drive's torque at the crank, and reports the
// engine's fuel flow. The tank's supply gates the drive: a stutter drops the torque, an empty tank stops the engine.
// The turbo's lag scales the drive too: the drive is the steady torque, the engine only makes what its boost allows.
// Docs/Physics/06-fuel.md. Pure C++; removed when 4.6 couples the engine for real.

#include "Sim/Powertrain/DSEngine.h"
#include "Sim/Powertrain/DSFuel.h"
#include "Sim/Powertrain/DSTurbo.h"

#include <vector>

namespace DS
{
	struct FDSTransmissionParams
	{
		std::vector<double> GearRatios;  // 1st first
		double FinalDrive = 0.0;
		double Efficiency = 0.88;        // crank to wheels
	};

	struct FDSEngineBridgeState
	{
		int Gear = 1;
		bool bRunning = true;
		FRadPerSec Omega = 0.0;
		double Pedal = 0.0;   // the pedal the engine needs for the drive's torque
		FDSTurboState Turbo;
		double BoostTarget = 0.0;  // bar gauge the wastegate holds to
		double BlowOff = 0.0;      // > 0 on the step the blow-off valve opens: intensity 0..1 (audio)
		double TurboShaft = 0.0;   // normalised turbine speed (audio)
	};

	struct FDSEngineBridgeOutput
	{
		double FuelFlow = 0.0;     // kg/s
		double TorqueScale = 1.0;  // multiplies the placeholder drive: 0 while the fuel is cut off, below 1 in turbo lag
	};

	// Upshift and downshift engine speeds at a throttle, rpm: short shifts on a light foot, 6500 rpm flat out.
	inline double BridgeUpshiftRpm(double Throttle) { return 2000.0 + 4500.0 * Clamp(Throttle, 0.0, 1.0); }
	inline double BridgeDownshiftRpm(double Throttle) { return 1100.0 + 2500.0 * Clamp(Throttle, 0.0, 1.0); }

	// AxleOmega: mean spin of the driven wheels; AxleTorque: what the placeholder drive delivers there.
	DRIVESIMPHYSICS_API FDSEngineBridgeOutput StepEngineBridge(const FDSEngineParams& Engine, const FDSTurboParams& Turbo,
		const FDSTransmissionParams& Trans, FDSEngineBridgeState& S, double Throttle, int DriverGear, FRadPerSec AxleOmega, FNewtonMetres AxleTorque,
		const FDSFuelSupply& Supply, FSeconds Dt);
}
