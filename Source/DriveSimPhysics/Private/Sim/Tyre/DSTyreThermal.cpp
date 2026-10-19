#include "Sim/Tyre/DSTyreThermal.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	namespace
	{
		constexpr double Pi = 3.14159265358979323846;
		constexpr double GasShapeFactor = 0.85; // the section is rounder than the rectangle R0 - Rrim by WIDTH

		double ConvectionCoefficient(const FDSTyreThermalParams& TP, double Speed)
		{
			return TP.ConvectionH0 + TP.ConvectionH1 * std::pow(std::abs(Speed), 0.8);
		}
	}

	FDSTyreGeometry MakeTyreGeometry(const FDSMagicFormulaParams& P)
	{
		const double R = P.UNLOADED_RADIUS;
		const double Rim = std::min(P.RIM_RADIUS, 0.95 * R);
		FDSTyreGeometry G;
		G.GasVolume = Pi * (R * R - Rim * Rim) * P.WIDTH * GasShapeFactor;
		G.TreadArea = 2.0 * Pi * R * P.WIDTH;
		G.SidewallArea = 2.0 * Pi * (R * R - Rim * Rim);
		return G;
	}

	FDSTyreThermalState MakeColdTyre(const FDSTyreThermalParams& TP, const FDSTyreGeometry& G, double SetPressure)
	{
		FDSTyreThermalState S;
		S.Surface = S.Carcass = S.Gas = TP.AirTemperature;
		S.GasMass = (std::max(SetPressure, 0.0) + AtmosphericPressure) * G.GasVolume / (AirGasConstant * TP.AirTemperature);
		return S;
	}

	double TyreGaugePressure(const FDSTyreGeometry& G, const FDSTyreThermalState& S)
	{
		return std::max(S.GasMass * AirGasConstant * S.Gas / G.GasVolume - AtmosphericPressure, 0.0);
	}

	FDSTyreThermalState StepTyreThermal(const FDSTyreThermalParams& TP, const FDSTyreGeometry& G,
		const FDSMagicFormulaParams& P, const FDSTyreThermalState& S, const FDSTyreThermalInput& In, FSeconds Dt)
	{
		FDSTyreThermalState Out = S;
		if (!(Dt > 0.0)) { return Out; }

		// Gas through a hole: a sharp-edged orifice, mdot = Cd A sqrt(2 rho dp), never below atmospheric.
		if (In.LeakArea > 0.0)
		{
			const double MinMass = AtmosphericPressure * G.GasVolume / (AirGasConstant * S.Gas);
			const double Abs = S.GasMass * AirGasConstant * S.Gas / G.GasVolume;
			const double Rho = S.GasMass / G.GasVolume;
			const double Flow = TP.LeakDischargeCoefficient * In.LeakArea * std::sqrt(2.0 * Rho * std::max(Abs - AtmosphericPressure, 0.0));
			Out.GasMass = std::max(S.GasMass - Flow * Dt, std::min(MinMass, S.GasMass));
		}

		const double H = ConvectionCoefficient(TP, In.Speed);
		const double Wet = 1.0 + TP.WetCooling * std::clamp(In.Wetness, 0.0, 1.0);
		const double Gsa = H * G.TreadArea * Wet;
		const double Gca = H * G.SidewallArea;
		const double Gsr = In.Fz > 0.0 ? TP.RoadConductance * Wet * In.Fz / std::max(P.FNOMIN, 1.0) : 0.0;
		const double Gsc = TP.SurfaceCarcassConductance;
		const double Gcg = TP.CarcassGasConductance;
		const double Ggr = TP.GasRimConductance;
		const double Qs = TP.SlipHeatShare * std::max(In.SlipPower, 0.0) + (1.0 - TP.RollingHeatToCarcass) * std::max(In.RollingPower, 0.0);
		const double Qc = TP.RollingHeatToCarcass * std::max(In.RollingPower, 0.0);
		const double Cs = TP.SurfaceHeatCapacity / Dt;
		const double Cc = TP.CarcassHeatCapacity / Dt;
		const double Cg = Out.GasMass * AirCv / Dt;
		const double Ta = TP.AirTemperature;

		// Implicit Euler: a tridiagonal 3x3 system in (Ts, Tc, Tg), solved by elimination.
		const double B0 = Cs + Gsc + Gsa + Gsr, C0 = -Gsc;
		const double A1 = -Gsc, B1 = Cc + Gsc + Gcg + Gca, C1 = -Gcg;
		const double A2 = -Gcg, B2 = Cg + Gcg + Ggr;
		const double D0 = Cs * S.Surface + Qs + Gsa * Ta + Gsr * TP.RoadTemperature;
		const double D1 = Cc * S.Carcass + Qc + Gca * Ta;
		const double D2 = Cg * S.Gas + Ggr * Ta;

		const double CP0 = C0 / B0, DP0 = D0 / B0;
		const double Den1 = B1 - A1 * CP0;
		const double CP1 = C1 / Den1, DP1 = (D1 - A1 * DP0) / Den1;
		const double Den2 = B2 - A2 * CP1;
		Out.Gas = (D2 - A2 * DP1) / Den2;
		Out.Carcass = DP1 - CP1 * Out.Gas;
		Out.Surface = DP0 - CP0 * Out.Carcass;
		return Out;
	}

	double TyreTemperatureGrip(const FDSTyreThermalParams& TP, const FDSTyreThermalState& S)
	{
		const double T = TP.GripSurfaceWeight * S.Surface + (1.0 - TP.GripSurfaceWeight) * S.Carcass;
		const double D = T - TP.OptimumTemperature;
		const bool bCold = D < 0.0;
		const double Width = std::max(bCold ? TP.ColdWidth : TP.HotWidth, 1.0);
		const double Floor = bCold ? TP.ColdGrip : TP.HotGrip;
		return Floor + (1.0 - Floor) * std::exp(-(D / Width) * (D / Width));
	}
}
