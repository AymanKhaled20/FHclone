#include "Sim/Powertrain/DSPowertrain.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	FDSPowertrainState MakeRunningPowertrain(const FDSEngineParams& Engine)
	{
		FDSPowertrainState S;
		S.bHasEngine = true;
		S.Engine.Omega = Engine.IdleSpeed;
		S.Engine.bRunning = true;
		S.Engine.bRunUp = true;
		return S;
	}

	FDSPowertrainStep BeginPowertrainStep(const FDSPowertrainParamsRef& P, FDSPowertrainState& S, const FDSVehicleInputs& Inputs,
		FRadPerSec AxleSpeed, double Speed, double LateralAccel, const FDSFuelSupply& Supply, FSeconds Dt, double TorqueLimit)
	{
		const FDSEngineParams& E = *P.Engine;
		const FDSGearboxParams& G = *P.Gearbox;
		FDSPowertrainStep Step;

		FDSGearboxInputs GIn;
		GIn.Mode = static_cast<EDSGearboxMode>(std::min<int>(Inputs.GearboxMode, 2));
		GIn.Selector = Inputs.Gear;
		GIn.ShiftUps = Inputs.ShiftUps;
		GIn.ShiftDowns = Inputs.ShiftDowns;
		GIn.bPark = Inputs.bPark;
		GIn.Pedal = Clamp(Inputs.Throttle, 0.0, 1.0);
		GIn.Brake = Clamp(Inputs.Brake, 0.0, 1.0);
		GIn.ClutchPedal = Clamp(Inputs.Clutch, 0.0, 1.0);
		GIn.EngineSpeed = S.Engine.Omega;
		GIn.EngineTorque = S.EngineTorque;
		GIn.bEngineRunning = S.Engine.bRunning;
		GIn.AxleSpeed = AxleSpeed;
		GIn.Speed = Speed;
		GIn.LateralAccel = LateralAccel;
		const FDSGearboxCommand Cmd = StepGearbox(G, E, S.Gearbox, GIn, Dt);
		Step.Links[0] = Cmd.Links[0];
		Step.Links[1] = Cmd.Links[1];
		Step.bParkLock = Cmd.bParkLock;
		S.bGrind = Cmd.bGrind;

		// The engine at its current speed. A stopped engine cranks on its own once it can (the PDK opens its clutch
		// first; the H-pattern needs the clutch pressed or neutral), as long as there is fuel.
		const bool bFree = GIn.Mode != EDSGearboxMode::HPattern || S.Gearbox.Gear == 0 || GIn.ClutchPedal >= G.BiteStart;
		FDSEngineInputs In;
		In.Pedal = std::max(GIn.Pedal, Cmd.MinPedal);
		// An empty tank stops the engine even while the wheels still turn it; it starts again once refuelled.
		In.bIgnition = !Supply.bEmpty;
		In.bStarter = !S.Engine.bRunning && bFree && Supply.Supply >= 0.5;
		// Traction control's cut is the ignition's, as fast as a real retard and without losing the boost.
		In.SparkCut = 1.0 - (1.0 - Clamp(Cmd.SparkCut, 0.0, 1.0)) * Clamp(TorqueLimit, 0.0, 1.0);
		In.FuelSupply = Supply.Supply;
		In.LoadGain = OverboostGain(*P.Turbo, S.Turbo, S.Engine.Omega, false);
		In.LoadLimit = BoostLoadLimit(*P.Turbo, S.Turbo, S.Engine.Omega);
		Step.Engine = EvaluateEngine(E, S.Engine, In, Dt);
		S.Pedal = In.Pedal;
		S.EngineTorque = Step.Engine.Torque;
		S.bFuelCut = Step.Engine.bFuelCut;

		const FDSTurboOutput T = StepTurbo(*P.Turbo, S.Turbo, S.Engine.Omega, Step.Engine.DemandLoad, Step.Engine.Load, false, Dt);
		S.BoostTarget = T.Target;
		S.BlowOff = T.BlowOff;
		S.TurboShaft = T.ShaftSpeed;
		return Step;
	}

	FNewtonMetres SolvePowertrainSubstep(const FDSPowertrainParamsRef& P, FDSPowertrainStep& Step, const FDSPowertrainState& S,
		FRadPerSec AxleSpeed, const FDSAxleResponse& Axle, FSeconds H)
	{
		Step.Coupling = SolveClutchCoupling(Step.Links, S.Gearbox.Locked, S.Engine.Omega, AxleSpeed, Step.Engine.Torque, P.Engine->Inertia, Axle, H);
		return Step.Coupling.AxleTorque;
	}

	void FinishPowertrainSubstep(const FDSPowertrainParamsRef& P, FDSPowertrainStep& Step, FDSPowertrainState& S,
		FRadPerSec AxleSpeed, FRadPerSec AxleSpeedNew, FSeconds H)
	{
		for (int k = 0; k < 2; ++k)
		{
			const double Slip = S.Engine.Omega - Step.Links[k].Ratio * AxleSpeed;
			Step.SlipEnergy[k] += std::abs(Step.Coupling.ClutchTorque[k] * Slip) * H;
			S.ClutchSlip[k] = Slip;
			S.ClutchTorque[k] = Step.Coupling.ClutchTorque[k];
		}
		S.AxleTorque = Step.Coupling.AxleTorque;
		FRadPerSec WeNew = 0.0;
		S.Gearbox.Locked = FinishClutchCoupling(Step.Links, Step.Coupling, S.Engine.Omega, AxleSpeed, AxleSpeedNew, Step.Engine.Torque,
			P.Engine->Inertia, H, WeNew);
		S.Engine.Omega = WeNew;
	}

	void EndPowertrainStep(const FDSPowertrainParamsRef& P, const FDSPowertrainStep& Step, FDSPowertrainState& S, FSeconds Dt)
	{
		const FRadPerSec W = S.Engine.Omega;
		S.Engine = Step.Engine.Next;
		S.Engine.Omega = W;
		for (int k = 0; k < 2; ++k) { StepClutchHeat(P.Gearbox->Clutch, S.Gearbox.Clutch[k], Step.SlipEnergy[k] / Dt, Dt); }
	}
}
