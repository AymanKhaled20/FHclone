#include "Sim/Tyre/DSSurface.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace DS
{
	namespace
	{
		double SmoothStep01(double T)
		{
			T = std::clamp(T, 0.0, 1.0);
			return T * T * (3.0 - 2.0 * T);
		}

		uint32_t HashString(const std::string& S)
		{
			uint32_t H = 2166136261u; // FNV-1a: the same on every platform, unlike std::hash
			for (const char C : S) { H = (H ^ static_cast<uint8_t>(C)) * 16777619u; }
			return H;
		}

		// Lattice value in [-1, 1].
		double LatticeValue(int64_t IX, int64_t IY, uint32_t Seed)
		{
			uint64_t H = static_cast<uint64_t>(IX) * 0x9E3779B97F4A7C15ull ^ static_cast<uint64_t>(IY) * 0xC2B2AE3D27D4EB4Full ^ Seed;
			H ^= H >> 33; H *= 0xFF51AFD7ED558CCDull; H ^= H >> 33; H *= 0xC4CEB9FE1A85EC53ull; H ^= H >> 33;
			return static_cast<double>(H >> 11) / static_cast<double>(1ull << 52) - 1.0;
		}

		double ValueNoise(double X, double Y, uint32_t Seed)
		{
			const double FX = std::floor(X), FY = std::floor(Y);
			const int64_t IX = static_cast<int64_t>(FX), IY = static_cast<int64_t>(FY);
			const double TX = SmoothStep01(X - FX), TY = SmoothStep01(Y - FY);
			const double A = LatticeValue(IX, IY, Seed), B = LatticeValue(IX + 1, IY, Seed);
			const double C = LatticeValue(IX, IY + 1, Seed), D = LatticeValue(IX + 1, IY + 1, Seed);
			return (A + (B - A) * TX) + ((C + (D - C) * TX) - (A + (B - A) * TX)) * TY;
		}
	}

	double AquaplaneOnsetSpeed(const FDSAquaplaneParams& A, double GaugePressure, FMetres TreadDepth, FMetres FilmDepth)
	{
		const double Excess = FilmDepth - A.GrooveVoidFraction * std::max(TreadDepth, 0.0);
		if (!(Excess > 0.0)) { return std::numeric_limits<double>::infinity(); }
		const double Horne = A.HorneCoefficient * std::sqrt(std::max(GaugePressure, 0.0) / 1000.0) / 3.6;
		return Horne * std::max(1.0, std::pow(A.ReferenceFilm / Excess, A.DepthExponent));
	}

	double AquaplaneRoadShare(const FDSAquaplaneParams& A, double Speed, double Onset)
	{
		if (!std::isfinite(Onset)) { return 1.0; }
		const double Lo = Onset * (1.0 - A.TransitionBand);
		const double Hi = Onset * (1.0 + A.TransitionBand);
		const double T = Hi > Lo ? SmoothStep01((std::abs(Speed) - Lo) / (Hi - Lo)) : (std::abs(Speed) >= Onset ? 1.0 : 0.0);
		return 1.0 - (1.0 - A.MinRoadShare) * T;
	}

	FDSSurfaceGrip EvaluateSurfaceGrip(const FDSSurface& S, const FDSSurfaceConditions& C, const FDSSurfaceTyre& T,
		const FDSAquaplaneParams& A)
	{
		FDSSurfaceGrip G;
		// Standing water means the surface is soaked, whatever the wetness says.
		const double Wet = std::clamp(C.WaterDepth > 0.0 ? 1.0 : C.Wetness, 0.0, 1.0);
		const double TreadWet = std::clamp(T.TreadWetFactor, 0.0, 1.0);
		const double Film = std::max(C.WaterDepth - S.WaterDepthCapacity, 0.0);
		G.AquaplaneSpeed = AquaplaneOnsetSpeed(A, T.GaugePressure, T.TreadDepth, Film);
		G.RoadShare = AquaplaneRoadShare(A, T.Speed, G.AquaplaneSpeed);
		G.MuX = (S.MuX + (S.MuWetX * TreadWet - S.MuX) * Wet) * G.RoadShare;
		G.MuY = (S.MuY + (S.MuWetY * TreadWet - S.MuY) * Wet) * G.RoadShare;
		const double Sinkage = std::clamp(S.Sinkage, 0.0, 1.0);
		const double Loose = std::min(Sinkage / LooseSinkage, 1.0);
		const double Mu = 0.5 * (S.MuX + S.MuY);
		G.SlipStiffness = (1.0 + (Mu - 1.0) * Loose) / (1.0 + SinkageSlipWidening * Sinkage);
		G.RollingResistance = S.RollingResistance;
		return G;
	}

	FMetres SurfaceRoughness(const FDSSurface& S, double X, double Y)
	{
		if (!(S.RoughnessAmplitude > 0.0) || !(S.RoughnessWavelength > 0.0)) { return 0.0; }
		const uint32_t Seed = HashString(S.Id);
		const double K = 1.0 / S.RoughnessWavelength;
		// Two octaves, 0.7 + 0.3: bounded by the amplitude. The second is rotated so the lattices do not line up.
		const double N1 = ValueNoise(X * K, Y * K, Seed);
		const double N2 = ValueNoise((0.8 * X - 0.6 * Y) * 2.7 * K, (0.6 * X + 0.8 * Y) * 2.7 * K, Seed ^ 0x5bd1e995u);
		return S.RoughnessAmplitude * (0.7 * N1 + 0.3 * N2);
	}
}
