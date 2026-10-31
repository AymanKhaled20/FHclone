#include "Sim/Powertrain/DSClutch.h"

#include <cmath>

namespace DS
{
	void StepClutchHeat(const FDSClutchParams& P, FDSClutchState& S, double SlipPower, FSeconds Dt)
	{
		const double Settle = P.OilTemperature + std::max(SlipPower, 0.0) / P.Cooling;
		S.Temperature = Settle + (S.Temperature - Settle) * std::exp(-Dt * P.Cooling / P.HeatCapacity);
	}

	namespace
	{
		// Power to the wheels loses (1 - efficiency); power back from them (engine braking) loses it the other way.
		double Eta(FNewtonMetres T, double Efficiency) { return T >= 0.0 ? Efficiency : 1.0 / Efficiency; }
	}

	FDSCouplingResult SolveClutchCoupling(const FDSClutchLink Links[2], int Locked, FRadPerSec We, FRadPerSec Wa,
		FNewtonMetres Te, double Ie, double Efficiency, const FDSAxleResponse& Axle, FSeconds H)
	{
		FDSCouplingResult R;
		if (Locked >= 0 && !(Links[Locked].Capacity > 0.0)) { Locked = -1; }

		// The slipping clutches carry their capacity in the direction of their slip.
		for (int k = 0; k < 2; ++k)
		{
			if (k != Locked) { R.ClutchTorque[k] = Links[k].Capacity * Sign(We - Links[k].Ratio * Wa); }
		}

		if (Locked >= 0)
		{
			// The torque that keeps the locked clutch's sides together: the engine's speed after the substep equals
			// the ratio times the axle's.
			const int j = 1 - Locked;
			const double Rk = Links[Locked].Ratio;
			const double Tj = R.ClutchTorque[j];
			const double AxleOther = Links[j].Ratio * Tj * Eta(Tj, Efficiency);
			double Tk = 0.0;
			for (const double E : { Efficiency, 1.0 / Efficiency })
			{
				const double Num = We + H * (Te - Tj) / Ie - Rk * (Axle.Omega0 + Axle.Gain * AxleOther);
				const double Den = H / Ie + Rk * Rk * Axle.Gain * E;
				Tk = Num / Den;
				if ((Tk >= 0.0) == (E == Efficiency)) { break; }
			}
			if (std::abs(Tk) <= Links[Locked].Capacity) { R.Locked = Locked; }
			else { Tk = Links[Locked].Capacity * Sign(Tk); }
			R.ClutchTorque[Locked] = Tk;
		}

		for (int k = 0; k < 2; ++k)
		{
			R.AxleTorque += Links[k].Ratio * R.ClutchTorque[k] * Eta(R.ClutchTorque[k], Efficiency);
		}
		return R;
	}

	int FinishClutchCoupling(const FDSClutchLink Links[2], const FDSCouplingResult& R, FRadPerSec We, FRadPerSec Wa,
		FRadPerSec WaNew, FNewtonMetres Te, double Ie, FSeconds H, FRadPerSec& WeNew)
	{
		WeNew = We + H * (Te - R.ClutchTorque[0] - R.ClutchTorque[1]) / Ie;
		int Locked = R.Locked;
		if (Locked < 0)
		{
			// A slipping clutch whose slip crossed zero locks; with two (a tie-up), the one that can hold more.
			for (int k = 0; k < 2; ++k)
			{
				if (!(Links[k].Capacity > 0.0)) { continue; }
				const double Before = We - Links[k].Ratio * Wa;
				const double After = WeNew - Links[k].Ratio * WaNew;
				if (Before * After <= 0.0 && (Locked < 0 || Links[k].Capacity > Links[Locked].Capacity)) { Locked = k; }
			}
		}
		if (Locked >= 0) { WeNew = Links[Locked].Ratio * WaNew; }
		// The crank cannot turn backwards: a car rolling back against a forward gear drags it to a stop and the clutch lets go.
		if (WeNew < 0.0) { WeNew = 0.0; Locked = -1; }
		return Locked;
	}
}
