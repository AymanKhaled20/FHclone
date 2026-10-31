#include "Sim/Powertrain/DSTurbo.h"

#include "Sim/DSUnits.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	FDSTurboParams MakeTurboParams(const std::vector<double>& BoostRpm, const std::vector<double>& BoostBar)
	{
		FDSTurboParams P;
		for (size_t i = 0; i < BoostRpm.size(); ++i)
		{
			P.BoostSpeed.push_back(Units::RpmToRadS(BoostRpm[i]));
			P.BoostBar.push_back(i < BoostBar.size() ? BoostBar[i] : 0.0);
		}
		P.RefSpeed = Units::RpmToRadS(3000.0);
		return P;
	}

	const char* CheckTurboParams(const FDSTurboParams& P)
	{
		if (!HasTurbo(P)) { return P.BoostSpeed.empty() ? "" : "boost curve needs two or more points"; }
		if (P.BoostSpeed.size() != P.BoostBar.size()) { return "boost curve needs matching points"; }
		for (size_t i = 0; i < P.BoostSpeed.size(); ++i)
		{
			if (!(P.BoostBar[i] >= 0.0 && P.BoostBar[i] < 4.0)) { return "boost must be 0-4 bar"; }
			if (i > 0 && !(P.BoostSpeed[i] > P.BoostSpeed[i - 1])) { return "boost curve speeds must increase"; }
		}
		if (!(P.RefSpeed > 0.0 && P.TauRef > 0.0 && P.TauMin > 0.0 && P.TauMax >= P.TauMin && P.TauDown > 0.0 && P.BlowOffTau > 0.0))
		{
			return "turbo time constants and reference speed must be positive";
		}
		return "";
	}

	double FullLoadBoost(const FDSTurboParams& P, FRadPerSec W)
	{
		const std::vector<double>& X = P.BoostSpeed;
		const std::vector<double>& Y = P.BoostBar;
		if (X.size() < 2) { return 0.0; }
		if (W <= X.front()) { return Y.front(); }
		if (W >= X.back()) { return Y.back(); }
		size_t i = 1;
		while (W > X[i]) { ++i; }
		return Y[i - 1] + (W - X[i - 1]) / (X[i] - X[i - 1]) * (Y[i] - Y[i - 1]);
	}

	double BoostLoadLimit(const FDSTurboParams& P, const FDSTurboState& S, FRadPerSec W)
	{
		if (!HasTurbo(P)) { return 1e9; }
		return (1.0 + std::max(S.Boost, 0.0)) / (1.0 + FullLoadBoost(P, W));
	}

	double OverboostGain(const FDSTurboParams& P, const FDSTurboState& S, FRadPerSec W, bool bOverboost)
	{
		if (!HasTurbo(P) || !bOverboost || S.OverboostUsed >= P.OverboostTime) { return 1.0; }
		const double Full = FullLoadBoost(P, W);
		return (1.0 + Full + P.OverboostBar) / (1.0 + Full);
	}

	FDSTurboOutput StepTurbo(const FDSTurboParams& P, FDSTurboState& S, FRadPerSec W, double DemandLoad,
		double ActualLoad, bool bOverboost, FSeconds Dt)
	{
		FDSTurboOutput Out;
		if (!HasTurbo(P)) { S = FDSTurboState(); return Out; }
		const double Full = FullLoadBoost(P, W);
		// The wastegate holds the boost the plate asks for, never more than the steady map (plus any overboost).
		const double Gain = OverboostGain(P, S, W, bOverboost);
		Out.Target = std::clamp(std::max(DemandLoad, 0.0) * (1.0 + Full) - 1.0, 0.0, (1.0 + Full) * Gain - 1.0);

		// Overboost runs for its time at full load, and is ready again once the driver backs off.
		if (Gain > 1.0 && DemandLoad > 1.0) { S.OverboostUsed += Dt; }
		else if (DemandLoad < 0.9) { S.OverboostUsed = 0.0; }

		// Blow-off: a lift that leaves the charge well above what the plate now wants vents it.
		const bool bWasVenting = S.bVenting;
		if (S.Boost > P.BlowOffBar && Out.Target < S.Boost - P.BlowOffBar) { S.bVenting = true; }
		else if (S.Boost <= Out.Target + 0.05) { S.bVenting = false; }
		if (S.bVenting && !bWasVenting)
		{
			const double Peak = std::max(FullLoadBoost(P, P.RefSpeed), 1e-6);
			Out.BlowOff = std::clamp(S.Boost / Peak, 0.0, 1.0);
		}

		double Tau;
		if (Out.Target >= S.Boost)
		{
			const double Exhaust = std::max(ActualLoad, P.MinExhaustLoad) * std::max(W, 1.0) / P.RefSpeed;
			Tau = std::clamp(P.TauRef / Exhaust, P.TauMin, P.TauMax);
		}
		else { Tau = S.bVenting ? P.BlowOffTau : P.TauDown; }
		// Exact first-order step, stable at any Dt.
		S.Boost = Out.Target + (S.Boost - Out.Target) * std::exp(-Dt / Tau);

		const double PeakBoost = std::max(*std::max_element(P.BoostBar.begin(), P.BoostBar.end()), 1e-6);
		Out.ShaftSpeed = std::sqrt(std::clamp(S.Boost / PeakBoost, 0.0, 1.5));
		return Out;
	}
}
