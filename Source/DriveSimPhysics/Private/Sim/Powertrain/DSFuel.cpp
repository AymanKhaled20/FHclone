#include "Sim/Powertrain/DSFuel.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	namespace
	{
		constexpr double G = 9.80665;

		// SplitMix64 finaliser: a fixed pseudo-random value per stutter slot, so replays starve identically.
		double SlotNoise(std::uint64_t X)
		{
			X += 0x9E3779B97F4A7C15ull;
			X = (X ^ (X >> 30)) * 0xBF58476D1CE4E5B9ull;
			X = (X ^ (X >> 27)) * 0x94D049BB133111EBull;
			X ^= X >> 31;
			return static_cast<double>(X >> 11) * (1.0 / 9007199254740992.0);
		}
	}

	FDSFuelState MakeFuelState(const FDSFuelParams& P, double Litres)
	{
		FDSFuelState S;
		S.Litres = std::clamp(Litres, 0.0, P.TankLitres);
		// Seed the average with the default consumption over one window, so the first estimate is sensible.
		S.AvgDistance = P.RangeWindow;
		S.AvgLitres = P.DefaultLitresPer100Km * 1e-5 * P.RangeWindow;
		return S;
	}

	const char* CheckFuelParams(const FDSFuelParams& P)
	{
		if (!(P.TankLitres > 0.0)) { return "fuel tank must be positive"; }
		if (!(P.DensityKgPerLitre > 0.5 && P.DensityKgPerLitre < 1.0)) { return "fuel density must be 0.5-1.0 kg/l"; }
		if (!(P.ReferenceFraction >= 0.0 && P.ReferenceFraction <= 1.0)) { return "reference fill must be 0-1"; }
		if (!(P.StarvationLitres >= 0.0 && P.StarvationLitres < P.TankLitres)) { return "starvation level must sit inside the tank"; }
		if (!(P.StutterSlot > 0.0 && P.RangeWindow > 0.0 && P.DefaultLitresPer100Km > 0.0)) { return "stutter slot, range window and default consumption must be positive"; }
		return "";
	}

	FDSFuelSupply StepFuel(const FDSFuelParams& P, FDSFuelState& S, double FuelFlow, double HorizontalAccel, FMetres Distance, FSeconds Dt,
		std::int64_t Step)
	{
		const double Used = std::min(S.Litres, std::max(FuelFlow, 0.0) * Dt / P.DensityKgPerLitre);
		S.Litres -= Used;

		// Range average: both sums decay with the distance driven, so it tracks the last RangeWindow or so.
		const double D = std::max(Distance, 0.0);
		const double Keep = std::exp(-D / P.RangeWindow);
		S.AvgLitres = S.AvgLitres * Keep + Used;
		S.AvgDistance = S.AvgDistance * Keep + D;

		// Pickup: uncovered after StarvationDelay of high g on a low tank, covered again after StarvationRecovery of low g.
		const bool bHighG = std::abs(HorizontalAccel) > P.StarvationG * G;
		S.HighGTime = bHighG ? S.HighGTime + Dt : 0.0;
		S.LowGTime = bHighG ? 0.0 : S.LowGTime + Dt;
		if (S.Litres < P.StarvationLitres && S.HighGTime >= P.StarvationDelay) { S.bStarving = true; }
		if (S.bStarving && (S.LowGTime >= P.StarvationRecovery || S.Litres >= P.StarvationLitres)) { S.bStarving = false; }

		FDSFuelSupply Out;
		Out.bEmpty = S.Litres <= 0.0;
		Out.bStarving = S.bStarving;
		if (Out.bEmpty) { Out.Supply = 0.0; }
		else if (S.bStarving)
		{
			// Half the slots cut at the starvation level, rising to all of them as the tank empties.
			const double CutShare = 0.5 + 0.5 * (1.0 - S.Litres / std::max(P.StarvationLitres, 1e-9));
			const std::int64_t Slot = static_cast<std::int64_t>(std::floor(static_cast<double>(Step) * Dt / P.StutterSlot));
			Out.Supply = SlotNoise(static_cast<std::uint64_t>(Slot)) < CutShare ? 0.0 : 1.0;
		}
		return Out;
	}

	double Refuel(const FDSFuelParams& P, FDSFuelState& S, double Litres)
	{
		const double Added = std::clamp(Litres, 0.0, P.TankLitres - S.Litres);
		S.Litres += Added;
		if (S.Litres >= P.StarvationLitres) { S.bStarving = false; }
		return Added;
	}

	double AverageLitresPer100Km(const FDSFuelParams& P, const FDSFuelState& S)
	{
		return S.AvgDistance > 1.0 ? S.AvgLitres / S.AvgDistance * 1e5 : P.DefaultLitresPer100Km;
	}

	FMetres RangeEstimate(const FDSFuelParams& P, const FDSFuelState& S)
	{
		const double PerMetre = std::max(AverageLitresPer100Km(P, S), 1e-3) * 1e-5;
		return S.Litres / PerMetre;
	}
}
