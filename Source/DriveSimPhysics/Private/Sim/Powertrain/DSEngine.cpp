#include "Sim/Powertrain/DSEngine.h"

#include "Sim/DSUnits.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	namespace
	{
		// Heywood (1988), eq. 13.20: total friction mean effective pressure of a spark-ignition engine at wide-open
		// throttle, fmep (bar) = 0.97 + 0.15 (N/1000) + 0.05 (N/1000)^2. Fitted on small four-cylinders: an estimate here.
		constexpr double FmepA = 0.97e5, FmepB = 0.15e5, FmepC = 0.05e5; // Pa, Pa per krpm, Pa per krpm^2
		constexpr double PumpMep = 0.9e5;  // Pa: atmosphere less ~0.1 bar manifold pressure with the plate shut
		constexpr double LoadRefRpm = 11700.0; // idle at ~2 % open area and ~0.23 load

		double Clamp01(double X) { return std::clamp(X, 0.0, 1.0); }

		// Open area fraction of a butterfly plate at opening 0..1 (0 shut, 1 at 90 degrees).
		double PlateArea(double Opening) { return 1.0 - std::cos(Clamp01(Opening) * Units::Pi / 2.0); }

		double LoadFromArea(const FDSEngineParams& P, double Area, double W)
		{
			if (Area <= 0.0) { return 0.0; }
			const double Demand = std::max(W, 0.0) / P.LoadRefSpeed;
			return Area / (Area + (1.0 - Area) * Demand);
		}
	}

	FDSEngineParams MakeEngineParams(const FDSEngineSpec& Spec)
	{
		using namespace Units;
		FDSEngineParams P;
		for (size_t i = 0; i < Spec.CurveRpm.size(); ++i)
		{
			P.CurveSpeed.push_back(RpmToRadS(Spec.CurveRpm[i]));
			P.CurveTorque.push_back(i < Spec.CurveNm.size() ? Spec.CurveNm[i] : 0.0);
		}
		// Mean effective pressure p gives torque p Vd / (4 pi) on a four-stroke.
		const double PerPa = Spec.DisplacementM3 / (4.0 * Pi);
		const double KrpmPerRadS = RadSToRpm(1.0) / 1000.0;
		P.FrictionT0 = FmepA * PerPa;
		P.FrictionT1 = FmepB * PerPa * KrpmPerRadS;
		P.FrictionT2 = FmepC * PerPa * KrpmPerRadS * KrpmPerRadS;
		P.PumpingTorque = PumpMep * PerPa;
		P.LoadRefSpeed = RpmToRadS(LoadRefRpm);

		P.IdleSpeed = RpmToRadS(Spec.IdleRpm);
		P.StallSpeed = RpmToRadS(500.0);
		P.OverrunCutSpeed = RpmToRadS(1400.0);
		P.OverrunResumeSpeed = RpmToRadS(1100.0);
		P.StarterFreeSpeed = RpmToRadS(300.0);
		P.FireSpeed = RpmToRadS(150.0);

		P.RedlineSpeed = RpmToRadS(Spec.MaxRpm);
		P.SoftCutWidth = RpmToRadS(100.0);
		P.LimiterHysteresis = RpmToRadS(15.0);
		P.OverRevSpeed = RpmToRadS(Spec.MaxRpm + 200.0);
		return P;
	}

	const char* CheckEngineParams(const FDSEngineParams& P)
	{
		if (P.CurveSpeed.size() < 2 || P.CurveSpeed.size() != P.CurveTorque.size()) { return "torque curve needs two or more matching points"; }
		for (size_t i = 0; i < P.CurveSpeed.size(); ++i)
		{
			if (!(P.CurveTorque[i] >= 0.0)) { return "torque curve values must be non-negative"; }
			if (i > 0 && !(P.CurveSpeed[i] > P.CurveSpeed[i - 1])) { return "torque curve speeds must increase"; }
		}
		if (!(P.Inertia > 0.0)) { return "engine inertia must be positive"; }
		if (!(P.LoadRefSpeed > 0.0)) { return "load reference speed must be positive"; }
		if (!(P.IdleSpeed > P.StallSpeed && P.StallSpeed > 0.0)) { return "idle speed must be above a positive stall speed"; }
		if (!(P.RedlineSpeed > P.IdleSpeed + P.SoftCutWidth)) { return "redline must be well above idle"; }
		if (!(P.IndicatedEfficiency > 0.1 && P.IndicatedEfficiency < 0.6 && P.FuelHeatingValue > 0.0)) { return "indicated efficiency must be 0.1-0.6 and the heating value positive"; }
		if (!(P.OverrunCutSpeed > P.OverrunResumeSpeed && P.OverrunResumeSpeed > P.IdleSpeed)) { return "overrun cut speeds must sit above idle, cut above resume"; }
		return "";
	}

	double FullLoadTorque(const FDSEngineParams& P, FRadPerSec W)
	{
		const std::vector<double>& X = P.CurveSpeed;
		const std::vector<double>& Y = P.CurveTorque;
		if (X.empty()) { return 0.0; }
		if (W <= X.front()) { return Y.front() * std::max(W, 0.0) / X.front(); }
		for (size_t i = 1; i < X.size(); ++i)
		{
			if (W <= X[i])
			{
				const double T = (W - X[i - 1]) / (X[i] - X[i - 1]);
				return Y[i - 1] + T * (Y[i] - Y[i - 1]);
			}
		}
		return std::max(0.0, Y.back() * (1.0 - (W - X.back()) / (0.15 * X.back())));
	}

	double FrictionTorque(const FDSEngineParams& P, FRadPerSec W)
	{
		const double A = std::abs(W);
		const double T = P.FrictionT0 + P.FrictionT1 * A + P.FrictionT2 * A * A;
		// Fades to zero at standstill so a stopped engine does not jitter about zero speed.
		return T * std::min(1.0, A / 5.0) * (W < 0.0 ? -1.0 : 1.0);
	}

	FDSEngineOutput EvaluateEngine(const FDSEngineParams& P, const FDSEngineState& S, const FDSEngineInputs& In, FSeconds Dt)
	{
		FDSEngineOutput Out;
		FDSEngineState& N = Out.Next;
		N = S;
		const double W = S.Omega;

		// Starting: crank, then fire once the crank time has passed with the engine turning.
		if (!In.bIgnition) { N.bRunning = false; N.bRunUp = false; N.CrankTime = 0.0; }
		double Starter = 0.0;
		if (In.bIgnition && !S.bRunning && In.bStarter)
		{
			Starter = P.StarterTorque * std::max(0.0, 1.0 - W / P.StarterFreeSpeed);
			N.CrankTime = S.CrankTime + Dt;
			if (N.CrankTime >= P.CrankTime && W >= P.FireSpeed && In.FuelSupply >= 0.5) { N.bRunning = true; N.bRunUp = false; }
		}
		else if (!S.bRunning) { N.CrankTime = 0.0; }
		const bool bFiring = N.bRunning;

		const double Pedal = Clamp01(In.Pedal);

		// Idle valve: a PI loop on speed, with the integral held inside the valve's range (no wind-up).
		double Bypass = 0.0;
		if (bFiring)
		{
			const double Err = P.IdleSpeed - W;
			N.IdleIntegral = std::clamp(S.IdleIntegral + P.IdleKi * Err * Dt, 0.0, P.IdleBypassMax);
			Bypass = std::clamp(N.IdleIntegral + P.IdleKp * Err, 0.0, P.IdleBypassMax);
		}
		else { N.IdleIntegral = 0.0; }

		const double Plate = std::min(std::pow(Pedal, P.PedalExponent), Clamp01(In.ThrottleLimit));
		const double Area = std::min(1.0, PlateArea(Plate) + Bypass);
		// The plate asks for a load; a lagging turbo may not yet have the boost for it.
		const double Demand = LoadFromArea(P, Area, W) * std::max(In.LoadGain, 0.0);
		const double Load = std::min(Demand, std::max(In.LoadLimit, 0.0));
		Out.Plate = Plate;
		Out.Load = Load;
		Out.DemandLoad = Demand;

		// Overrun fuel cut on a closed pedal; fuel returns as the engine nears idle.
		if (Pedal > 0.0 || W < P.OverrunResumeSpeed) { N.bOverrunCut = false; }
		else if (W > P.OverrunCutSpeed) { N.bOverrunCut = true; }

		// Rev limiter: hard fuel cut at the redline, back on below the hysteresis band after the minimum cut time.
		if (W >= P.RedlineSpeed) { N.bLimiterCut = true; }
		if (N.bLimiterCut)
		{
			N.CutTime = S.bLimiterCut ? S.CutTime + Dt : Dt;
			if (W < P.RedlineSpeed - P.LimiterHysteresis && N.CutTime >= P.LimiterMinCut) { N.bLimiterCut = false; N.CutTime = 0.0; }
		}
		Out.bFuelCut = N.bLimiterCut;

		// Soft cut: spark retard over the last stretch below the redline, plus any ECU request.
		const double Retard = Clamp01((W - (P.RedlineSpeed - P.SoftCutWidth)) / std::max(P.SoftCutWidth, 1e-9));
		const double Spark = (1.0 - (1.0 - P.SoftCutFloor) * Retard) * (1.0 - Clamp01(In.SparkCut));

		const bool bFuel = bFiring && !N.bLimiterCut && !N.bOverrunCut && In.FuelSupply >= 0.5;
		const double Friction = FrictionTorque(P, W);
		// Spark retard wastes fuel: the flow follows the charge, the torque the charge times the spark efficiency.
		const double Charge = bFuel ? (FullLoadTorque(P, W) + Friction) * Load : 0.0;
		const double Indicated = Charge * Spark;
		const double Enrich = 1.0 + P.EnrichMax * Clamp01((Load - P.EnrichStartLoad) / std::max(1.0 - P.EnrichStartLoad, 1e-9));
		Out.FuelFlow = std::max(Charge * W, 0.0) / (P.IndicatedEfficiency * P.FuelHeatingValue) * Enrich;
		const double Pumping = P.PumpingTorque * std::max(1.0 - Load, 0.0) * std::min(1.0, std::abs(W) / 5.0) * (W < 0.0 ? -1.0 : 1.0);
		const double Accessory = In.AccessoryLoad * std::min(1.0, std::abs(W) / 5.0);
		Out.Torque = Indicated - Friction - Pumping - Accessory + Starter;

		// Stall: once it has run up to idle, an engine pulled below the stall speed dies. One that has only just fired
		// dies too if a clutch drags it back below half its firing speed before it runs up (else it would sit
		// "running" at 0 rpm with the starter locked out).
		if (N.bRunning && W >= 0.9 * P.IdleSpeed) { N.bRunUp = true; }
		if (N.bRunning && W < (N.bRunUp ? P.StallSpeed : 0.5 * P.FireSpeed)) { N.bRunning = false; N.bRunUp = false; Out.bStalled = true; }

		if (W > P.OverRevSpeed) { N.PeakOverRev = std::max(S.PeakOverRev, W); }
		return Out;
	}

	FDSEngineOutput StepEngine(const FDSEngineParams& P, FDSEngineState& S, const FDSEngineInputs& In, FNewtonMetres LoadTorque, FSeconds Dt)
	{
		FDSEngineOutput Out = EvaluateEngine(P, S, In, Dt);
		const double Omega = S.Omega + (Out.Torque - LoadTorque) / P.Inertia * Dt;
		S = Out.Next;
		// Losses cannot drive a stopped engine backwards.
		S.Omega = (S.Omega >= 0.0 && Omega < 0.0 && LoadTorque <= 0.0) ? 0.0 : Omega;
		return Out;
	}
}
