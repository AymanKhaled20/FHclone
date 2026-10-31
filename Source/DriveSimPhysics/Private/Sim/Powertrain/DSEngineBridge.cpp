#include "Sim/Powertrain/DSEngineBridge.h"

#include "Sim/DSUnits.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	FDSEngineBridgeOutput StepEngineBridge(const FDSEngineParams& Engine, const FDSTurboParams& Turbo, const FDSTransmissionParams& Trans, FDSEngineBridgeState& S,
		double Throttle, int DriverGear, FRadPerSec AxleOmega, FNewtonMetres AxleTorque, const FDSFuelSupply& Supply, FSeconds Dt)
	{
		using Units::RpmToRadS;
		FDSEngineBridgeOutput Out;
		const int NumGears = static_cast<int>(Trans.GearRatios.size());
		if (NumGears == 0 || Trans.FinalDrive <= 0.0) { return Out; }

		// An empty tank stops the engine; with fuel back it starts again (the key and button come in Phase 12).
		if (Supply.bEmpty) { S.bRunning = false; }
		else if (!S.bRunning) { S.bRunning = true; }
		S.BlowOff = 0.0;
		if (!S.bRunning)
		{
			S.Omega = 0.0;
			S.Pedal = 0.0;
			S.Turbo = FDSTurboState();
			S.BoostTarget = S.TurboShaft = 0.0;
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

		// The turbo steps whatever happens below, so a lift spools it down (and blows off).
		double Demand = 0.0, Burned = 0.0;
		auto StepBoost = [&]()
		{
			const FDSTurboOutput T = StepTurbo(Turbo, S.Turbo, S.Omega, Demand, Burned, false, Dt);
			S.BoostTarget = T.Target;
			S.BlowOff = T.BlowOff;
			S.TurboShaft = T.ShaftSpeed;
		};

		// A stutter from the tank: no fuel, no drive this step.
		if (Supply.Supply < 0.5)
		{
			S.Pedal = 0.0;
			Out.TorqueScale = 0.0;
			StepBoost();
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
			StepBoost();
			return Out;
		}

		// The pedal that makes the drive's torque at the crank (0 Nm at idle or coasting: the idle fuel), with the
		// boost spooled up: the placeholder drive is the steady torque.
		const double Need = DriverGear == 0 ? 0.0 : std::abs(AxleTorque) / (Ratio * Trans.Efficiency);
		double Lo = 0.0, Hi = 1.0;
		FDSEngineOutput Steady;
		FDSEngineInputs In;
		for (int i = 0; i < 24; ++i)
		{
			In.Pedal = 0.5 * (Lo + Hi);
			Steady = EvaluateEngine(Engine, Running, In, Dt);
			(Steady.Torque < Need ? Lo : Hi) = In.Pedal;
		}
		S.Pedal = 0.5 * (Lo + Hi);

		// What the engine makes on the boost it has now: a lagging turbo cuts the drive by the same share.
		In.Pedal = S.Pedal;
		In.LoadLimit = BoostLoadLimit(Turbo, S.Turbo, S.Omega);
		const FDSEngineOutput E = EvaluateEngine(Engine, Running, In, Dt);
		if (Steady.Torque > 1.0) { Out.TorqueScale = std::clamp(E.Torque / Steady.Torque, 0.0, 1.0); }
		Out.FuelFlow = E.FuelFlow;
		Demand = E.DemandLoad;
		Burned = E.Load;
		StepBoost();
		return Out;
	}
}
