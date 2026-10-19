#include "Sim/Powertrain/DSEngineBridge.h"

#include "Sim/DSUnits.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	FDSEngineBridgeOutput StepEngineBridge(const FDSEngineParams& Engine, const FDSTransmissionParams& Trans, FDSEngineBridgeState& S,
		double Throttle, int DriverGear, FRadPerSec AxleOmega, FNewtonMetres AxleTorque, const FDSFuelSupply& Supply, FSeconds Dt)
	{
		using Units::RpmToRadS;
		FDSEngineBridgeOutput Out;
		const int NumGears = static_cast<int>(Trans.GearRatios.size());
		if (NumGears == 0 || Trans.FinalDrive <= 0.0) { return Out; }

		// An empty tank stops the engine; with fuel back it starts again (the key and button come in Phase 12).
		if (Supply.bEmpty) { S.bRunning = false; }
		else if (!S.bRunning) { S.bRunning = true; }
		if (!S.bRunning)
		{
			S.Omega = 0.0;
			S.Pedal = 0.0;
			Out.TorqueScale = 0.0;
			return Out;
		}

		// Gear on the real ratios: reverse and neutral use 1st's ratio for the engine speed.
		const double Spin = std::abs(AxleOmega) * Trans.FinalDrive;
		if (DriverGear > 0)
		{
			S.Gear = std::clamp(S.Gear, 1, NumGears);
			if (S.Gear < NumGears && Spin * Trans.GearRatios[S.Gear - 1] > RpmToRadS(BridgeUpshiftRpm(Throttle))) { ++S.Gear; }
			else if (S.Gear > 1 && Spin * Trans.GearRatios[S.Gear - 1] < RpmToRadS(BridgeDownshiftRpm(Throttle))) { --S.Gear; }
		}
		else { S.Gear = 1; }
		const double Ratio = Trans.GearRatios[S.Gear - 1] * Trans.FinalDrive;
		// Below idle the clutch slips and the engine holds idle; in neutral it idles too.
		S.Omega = DriverGear == 0 ? Engine.IdleSpeed : std::max(std::abs(AxleOmega) * Ratio, Engine.IdleSpeed);

		// A stutter from the tank: no fuel, no drive this step.
		if (Supply.Supply < 0.5)
		{
			S.Pedal = 0.0;
			Out.TorqueScale = 0.0;
			return Out;
		}

		FDSEngineState Running;
		Running.Omega = S.Omega;
		Running.bRunning = true;
		Running.bRunUp = true;
		// Overrun: a closed pedal above the cut speed burns nothing.
		if (Throttle <= 0.0 && S.Omega > Engine.OverrunCutSpeed)
		{
			S.Pedal = 0.0;
			return Out;
		}

		// The pedal that makes the drive's torque at the crank (0 Nm at idle or coasting: the idle fuel).
		const double Need = DriverGear == 0 ? 0.0 : std::abs(AxleTorque) / (Ratio * Trans.Efficiency);
		double Lo = 0.0, Hi = 1.0;
		FDSEngineOutput E;
		for (int i = 0; i < 24; ++i)
		{
			FDSEngineInputs In;
			In.Pedal = 0.5 * (Lo + Hi);
			E = EvaluateEngine(Engine, Running, In, Dt);
			(E.Torque < Need ? Lo : Hi) = In.Pedal;
		}
		S.Pedal = 0.5 * (Lo + Hi);
		Out.FuelFlow = E.FuelFlow;
		return Out;
	}
}
