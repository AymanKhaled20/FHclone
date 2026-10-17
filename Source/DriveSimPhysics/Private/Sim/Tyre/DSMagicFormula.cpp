#include "Sim/Tyre/DSMagicFormula.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>

// Equation numbers refer to Pacejka, Tyre and Vehicle Dynamics, 3rd ed. (2012), sec. 4.3.2 and appendix 3,
// MF 6.1 form, with turn slip off (every zeta = 1).

namespace DS
{
	namespace
	{
		constexpr double Pi = 3.14159265358979323846;
		constexpr double Eps = 1e-9;  // keeps divisions finite at zero load / zero stiffness
		constexpr double Amu = 10.0;  // digressive friction scaling, (4.E8)

		double Sgn(double V) { return V < 0.0 ? -1.0 : 1.0; } // sgn(0) = +1: no dead zone at the origin
		double SignedEps(double V) { return V < 0.0 ? -Eps : Eps; }

		// D sin(C atan(B x - E (B x - atan(B x)))): the Magic Formula curve.
		double MagicSine(double B, double C, double D, double E, double X)
		{
			const double Bx = B * X;
			return D * std::sin(C * std::atan(Bx - E * (Bx - std::atan(Bx))));
		}

		// cos(C atan(B x - E (B x - atan(B x)))): the combined-slip weighting shape.
		double MagicCos(double B, double C, double E, double X)
		{
			const double Bx = B * X;
			return std::cos(C * std::atan(Bx - E * (Bx - std::atan(Bx))));
		}

		// Everything that depends only on load, pressure and camber, shared by the slip evaluations.
		struct FLoad
		{
			double Fz, Fz0, Dfz, Dpi, GammaS, R0;
			double LmuxS, LmuyS, LmuxP, LmuyP; // lambda*_mu (speed) and lambda'_mu (digressive)
			double Offset;                     // low-speed fade of the SH/SV offsets, 0..1
		};

		struct FLateral
		{
			double Fy0, Kya, By, Cy, Dy, SHy, SVy, MuY;
		};

		// Pure longitudinal slip (4.E9-4.E18).
		struct FLongitudinal
		{
			double Cx, Dx, Kxk, Bx, SHx, SVx, MuX, Ex0, Ex1; // Ex0/Ex1: E before the sgn(kappa_x) term and PEX4
		};

		FLongitudinal LongCoefficients(const FDSMagicFormulaParams& P, const FLoad& L)
		{
			FLongitudinal X;
			X.Cx = P.PCX1 * P.LCX;
			X.MuX = (P.PDX1 + P.PDX2 * L.Dfz) * (1.0 + P.PPX3 * L.Dpi + P.PPX4 * L.Dpi * L.Dpi)
				* (1.0 - P.PDX3 * L.GammaS * L.GammaS) * L.LmuxS;
			X.Dx = X.MuX * L.Fz;
			X.Kxk = L.Fz * (P.PKX1 + P.PKX2 * L.Dfz) * std::exp(P.PKX3 * L.Dfz)
				* (1.0 + P.PPX1 * L.Dpi + P.PPX2 * L.Dpi * L.Dpi) * P.LKX;
			X.Bx = X.Kxk / (X.Cx * X.Dx + SignedEps(X.Cx * X.Dx));
			X.SHx = (P.PHX1 + P.PHX2 * L.Dfz) * P.LHX * L.Offset;
			X.SVx = L.Fz * (P.PVX1 + P.PVX2 * L.Dfz) * P.LVX * L.LmuxP * L.Offset;
			X.Ex0 = (P.PEX1 + P.PEX2 * L.Dfz + P.PEX3 * L.Dfz * L.Dfz) * P.LEX;
			X.Ex1 = P.PEX4;
			return X;
		}

		double PureFx(const FLongitudinal& X, double Kappa)
		{
			const double Kx = Kappa + X.SHx;
			const double Ex = std::min(X.Ex0 * (1.0 - X.Ex1 * Sgn(Kx)), 1.0);
			return MagicSine(X.Bx, X.Cx, X.Dx, Ex, Kx) + X.SVx;
		}

		// Gx_alpha (4.E50-4.E57).
		double WeightFxAlpha(const FDSMagicFormulaParams& P, const FLoad& L, double Kappa, double AlphaS)
		{
			const double Bxa = (P.RBX1 + P.RBX3 * L.GammaS * L.GammaS) * std::cos(std::atan(P.RBX2 * Kappa)) * P.LXAL;
			const double Cxa = P.RCX1;
			const double Exa = std::min(P.REX1 + P.REX2 * L.Dfz, 1.0);
			const double SHxa = P.RHX1;
			return MagicCos(Bxa, Cxa, Exa, AlphaS + SHxa) / MagicCos(Bxa, Cxa, Exa, SHxa);
		}

		double CombinedFx(const FDSMagicFormulaParams& P, const FLoad& L, const FLongitudinal& X, double Kappa, double AlphaS)
		{
			return WeightFxAlpha(P, L, Kappa, AlphaS) * PureFx(X, Kappa);
		}

		// Pure lateral slip (4.E19-4.E30), at camber GammaS (sin gamma).
		FLateral PureLateral(const FDSMagicFormulaParams& P, const FLoad& L, double GammaS, double AlphaS)
		{
			FLateral Y;
			const double G2 = GammaS * GammaS;
			Y.Kya = P.PKY1 * L.Fz0 * (1.0 + P.PPY1 * L.Dpi) * (1.0 - P.PKY3 * std::abs(GammaS))
				* std::sin(P.PKY4 * std::atan((L.Fz / L.Fz0) / ((P.PKY2 + P.PKY5 * G2) * (1.0 + P.PPY2 * L.Dpi))))
				* P.LKY;
			const double SVyg = L.Fz * (P.PVY3 + P.PVY4 * L.Dfz) * GammaS * P.LKYC * L.LmuyP * L.Offset;
			const double Kyg0 = L.Fz * (P.PKY6 + P.PKY7 * L.Dfz) * (1.0 + P.PPY5 * L.Dpi) * P.LKYC;
			Y.SHy = ((P.PHY1 + P.PHY2 * L.Dfz) * P.LHY + (Kyg0 * GammaS - SVyg) / (Y.Kya + SignedEps(Y.Kya))) * L.Offset;
			Y.SVy = L.Fz * (P.PVY1 + P.PVY2 * L.Dfz) * P.LVY * L.LmuyP * L.Offset + SVyg;
			Y.Cy = P.PCY1 * P.LCY;
			Y.MuY = (P.PDY1 + P.PDY2 * L.Dfz) * (1.0 + P.PPY3 * L.Dpi + P.PPY4 * L.Dpi * L.Dpi) * (1.0 - P.PDY3 * G2) * L.LmuyS;
			Y.Dy = Y.MuY * L.Fz;
			Y.By = Y.Kya / (Y.Cy * Y.Dy + SignedEps(Y.Cy * Y.Dy));
			const double Ay = AlphaS + Y.SHy;
			const double Ey = std::min((P.PEY1 + P.PEY2 * L.Dfz) * (1.0 + P.PEY5 * G2 - (P.PEY3 + P.PEY4 * GammaS) * Sgn(Ay)) * P.LEY, 1.0);
			Y.Fy0 = MagicSine(Y.By, Y.Cy, Y.Dy, Ey, Ay) + Y.SVy;
			return Y;
		}

		// Gy_kappa (4.E58-4.E67); also returns SVy_kappa, the kappa-induced ply-steer force.
		double WeightFyKappa(const FDSMagicFormulaParams& P, const FLoad& L, double GammaS, double Kappa, double AlphaS)
		{
			const double Byk = (P.RBY1 + P.RBY4 * GammaS * GammaS) * std::cos(std::atan(P.RBY2 * (AlphaS - P.RBY3))) * P.LYKA;
			const double Cyk = P.RCY1;
			const double Eyk = std::min(P.REY1 + P.REY2 * L.Dfz, 1.0);
			const double SHyk = P.RHY1 + P.RHY2 * L.Dfz;
			return MagicCos(Byk, Cyk, Eyk, Kappa + SHyk) / MagicCos(Byk, Cyk, Eyk, SHyk);
		}

		double KappaInducedFy(const FDSMagicFormulaParams& P, const FLoad& L, const FLateral& Y, double GammaS, double Kappa, double AlphaS)
		{
			const double DVyk = Y.MuY * L.Fz * (P.RVY1 + P.RVY2 * L.Dfz + P.RVY3 * GammaS) * std::cos(std::atan(P.RVY4 * AlphaS));
			return DVyk * std::sin(P.RVY5 * std::atan(P.RVY6 * Kappa)) * P.LVYKA * L.Offset;
		}
	}

	FDSMagicFormulaOutput EvalMagicFormula(const FDSMagicFormulaParams& P, const FDSMagicFormulaInput& In)
	{
		FDSMagicFormulaOutput Out;
		if (!(In.Fz > 0.0)) { return Out; }

		// Clamp to the fitted ranges. Outside the load range, evaluate at the limit and scale the forces with the load.
		const double FzEval = std::clamp(In.Fz, std::max(P.FZMIN, 1e-3), P.FZMAX);
		const double LoadScale = In.Fz / FzEval;
		const double Kappa = std::clamp(In.Kappa, P.KPUMIN, P.KPUMAX);
		const double Alpha = std::clamp(In.Alpha, P.ALPMIN, P.ALPMAX);
		const double Gamma = std::clamp(In.Gamma, P.CAMMIN, P.CAMMAX);
		const double AlphaS = std::tan(Alpha); // alpha*
		const double SpeedAbs = std::abs(In.Vx);

		FLoad L;
		L.Fz = FzEval;
		L.Fz0 = P.FNOMIN * P.LFZO;                                  // (4.E1)
		L.Dfz = (L.Fz - L.Fz0) / L.Fz0;                             // (4.E2a)
		const double Pressure = std::clamp(In.Pressure > 0.0 ? In.Pressure : P.INFLPRES, P.PRESMIN, P.PRESMAX);
		L.Dpi = (Pressure - P.NOMPRES) / P.NOMPRES;                 // (4.E2b)
		L.GammaS = std::sin(Gamma);                              // (4.E4)
		L.R0 = P.UNLOADED_RADIUS;
		const double SlipSpeed = SpeedAbs * std::sqrt(Kappa * Kappa + AlphaS * AlphaS);
		L.LmuxS = P.LMUX / (1.0 + P.LMUV * SlipSpeed / P.LONGVL);  // (4.E7)
		L.LmuyS = P.LMUY / (1.0 + P.LMUV * SlipSpeed / P.LONGVL);
		L.LmuxP = Amu * L.LmuxS / (1.0 + (Amu - 1.0) * L.LmuxS);   // (4.E8)
		L.LmuyP = Amu * L.LmuyS / (1.0 + (Amu - 1.0) * L.LmuyS);
		L.Offset = SpeedAbs >= P.VXLOW || P.VXLOW <= 0.0 ? 1.0 : 0.5 * (1.0 - std::cos(Pi * SpeedAbs / P.VXLOW));

		// Longitudinal: pure, then combined with Gx_alpha (4.E50).
		const FLongitudinal X = LongCoefficients(P, L);
		Out.Fx0 = PureFx(X, Kappa);
		Out.Fx = WeightFxAlpha(P, L, Kappa, AlphaS) * Out.Fx0;
		Out.Kxk = X.Kxk;
		Out.MuX = X.MuX;
		const double H = 1e-4;
		Out.DFxDKappa = In.Kappa < P.KPUMIN || In.Kappa > P.KPUMAX ? 0.0
			: (CombinedFx(P, L, X, Kappa + H, AlphaS) - CombinedFx(P, L, X, Kappa - H, AlphaS)) / (2.0 * H);

		// Lateral: pure, then Gy_kappa and the kappa-induced force (4.E58).
		const FLateral Y = PureLateral(P, L, L.GammaS, AlphaS);
		Out.Fy0 = Y.Fy0;
		Out.Kya = Y.Kya;
		Out.MuY = Y.MuY;
		Out.Fy = WeightFyKappa(P, L, L.GammaS, Kappa, AlphaS) * Y.Fy0 + KappaInducedFy(P, L, Y, L.GammaS, Kappa, AlphaS);

		// Rolling resistance moment (4.E70), as a magnitude.
		const double Vr = In.Vx / P.LONGVL;
		const double Fz0 = L.Fz0;
		Out.My = std::max(L.R0 * Fz0 * P.LMY
			* (P.QSY1 + P.QSY2 * Out.Fx / Fz0 + P.QSY3 * std::abs(Vr) + P.QSY4 * Vr * Vr * Vr * Vr
				+ (P.QSY5 + P.QSY6 * L.Fz / Fz0) * Gamma * Gamma)
			* std::pow(L.Fz / Fz0, P.QSY7) * std::pow(Pressure / P.NOMPRES, P.QSY8), 0.0);

		// Aligning moment (4.E31-4.E49 pure terms, 4.E71-4.E78 combined).
		const double SgnVx = Sgn(In.Vx);
		const double CosAlpha = std::cos(Alpha);
		const double G = L.GammaS;
		const double KyaP = Y.Kya + SignedEps(Y.Kya);
		const double SHt = P.QHZ1 + P.QHZ2 * L.Dfz + (P.QHZ3 + P.QHZ4 * L.Dfz) * G;
		const double SHf = Y.SHy + Y.SVy / KyaP;
		const double AlphaT = AlphaS + SHt;
		const double AlphaR = AlphaS + SHf;
		const double KRatio2 = (X.Kxk / KyaP) * (X.Kxk / KyaP) * Kappa * Kappa;
		const double AlphaTeq = std::sqrt(AlphaT * AlphaT + KRatio2) * Sgn(AlphaT);
		const double AlphaReq = std::sqrt(AlphaR * AlphaR + KRatio2) * Sgn(AlphaR);

		const double Bt = (P.QBZ1 + P.QBZ2 * L.Dfz + P.QBZ3 * L.Dfz * L.Dfz) * (1.0 + P.QBZ4 * G + P.QBZ5 * std::abs(G)) * P.LKY / L.LmuyS;
		const double Ct = P.QCZ1;
		const double Dt0 = L.Fz * (L.R0 / L.Fz0) * (P.QDZ1 + P.QDZ2 * L.Dfz) * (1.0 - P.PPZ1 * L.Dpi) * P.LTR * SgnVx;
		const double Dt = Dt0 * (1.0 + P.QDZ3 * std::abs(G) + P.QDZ4 * G * G);
		const double Et = std::min((P.QEZ1 + P.QEZ2 * L.Dfz + P.QEZ3 * L.Dfz * L.Dfz)
			* (1.0 + (P.QEZ4 + P.QEZ5 * G) * (2.0 / Pi) * std::atan(Bt * Ct * AlphaT)), 1.0);
		const double Br = P.QBZ9 * P.LKY / L.LmuyS + P.QBZ10 * Y.By * Y.Cy;
		const double Dr = L.Fz * L.R0 * ((P.QDZ6 + P.QDZ7 * L.Dfz) * P.LRES
			+ ((P.QDZ8 + P.QDZ9 * L.Dfz) * (1.0 + P.PPZ2 * L.Dpi) + (P.QDZ10 + P.QDZ11 * L.Dfz) * std::abs(G)) * G * P.LKZC)
			* L.LmuyS * SgnVx * CosAlpha;

		Out.Trail = MagicCos(Bt, Ct, Et, AlphaTeq) * Dt * CosAlpha;
		const double Mzr = Dr * std::cos(std::atan(Br * AlphaReq));
		// Fy' is the combined lateral force at zero camber, without the kappa-induced part (4.E74).
		const FLateral Y0 = PureLateral(P, L, 0.0, AlphaS);
		const double FyPrime = WeightFyKappa(P, L, 0.0, Kappa, AlphaS) * Y0.Fy0;
		const double S = L.R0 * (P.SSZ1 + P.SSZ2 * (Out.Fy / L.Fz0) + (P.SSZ3 + P.SSZ4 * L.Dfz) * G) * P.LS;
		Out.Mz = -Out.Trail * FyPrime + Mzr + S * Out.Fx;

		if (LoadScale != 1.0)
		{
			for (double* V : { &Out.Fx, &Out.Fy, &Out.Mz, &Out.My, &Out.Fx0, &Out.Fy0, &Out.Kxk, &Out.Kya, &Out.DFxDKappa }) { *V *= LoadScale; }
		}
		return Out;
	}

	FDSMagicFormulaStiffness EvalMagicFormulaStiffness(const FDSMagicFormulaParams& P, FNewtons Fz, double Pressure)
	{
		FDSMagicFormulaStiffness Out;
		if (!(Fz > 0.0)) { return Out; }
		const double FzEval = std::clamp(Fz, std::max(P.FZMIN, 1e-3), P.FZMAX);
		const double LoadScale = Fz / FzEval;

		FLoad L;
		L.Fz = FzEval;
		L.Fz0 = P.FNOMIN * P.LFZO;
		L.Dfz = (L.Fz - L.Fz0) / L.Fz0;
		const double Pres = std::clamp(Pressure > 0.0 ? Pressure : P.INFLPRES, P.PRESMIN, P.PRESMAX);
		L.Dpi = (Pres - P.NOMPRES) / P.NOMPRES;
		L.GammaS = 0.0;
		L.R0 = P.UNLOADED_RADIUS;
		L.LmuxS = P.LMUX;
		L.LmuyS = P.LMUY;
		L.LmuxP = Amu * L.LmuxS / (1.0 + (Amu - 1.0) * L.LmuxS);
		L.LmuyP = Amu * L.LmuyS / (1.0 + (Amu - 1.0) * L.LmuyS);
		L.Offset = 0.0;

		const FLongitudinal X = LongCoefficients(P, L);
		const FLateral Y = PureLateral(P, L, 0.0, 0.0);
		Out.Kxk = std::abs(X.Kxk) * LoadScale;
		Out.Kya = std::abs(Y.Kya) * LoadScale;
		Out.MuX = X.MuX;
		Out.MuY = Y.MuY;

		// Carcass stiffness (MF 6.1 [STRUCTURAL], as in MFeval): load and pressure dependent; the relaxation
		// lengths follow from it, sigma = K / C.
		Out.Cx = P.LONGITUDINAL_STIFFNESS * (1.0 + P.PCFX1 * L.Dfz + P.PCFX2 * L.Dfz * L.Dfz) * (1.0 + P.PCFX3 * L.Dpi);
		Out.Cy = P.LATERAL_STIFFNESS * (1.0 + P.PCFY1 * L.Dfz + P.PCFY2 * L.Dfz * L.Dfz) * (1.0 + P.PCFY3 * L.Dpi);
		if (Out.Cx > 0.0) { Out.SigmaX = Out.Kxk / Out.Cx; }
		if (Out.Cy > 0.0) { Out.SigmaY = Out.Kya / Out.Cy; }
		return Out;
	}

	FDSTyreForces EvalMagicFormulaTyre(const FDSMagicFormulaParams& P, double Vx, double Vy,
		FRadPerSec Omega, FMetres Radius, FNewtons Fz, double LowSpeedBlend)
	{
		FDSTyreForces Out;
		const double Denom = std::max(std::abs(Vx), LowSpeedBlend);
		Out.SlipRatio = (Omega * Radius - Vx) / Denom;
		Out.SlipAngle = std::atan2(Vy, Denom);
		if (!(Fz > 0.0)) { return Out; }

		// Sim y is right, ISO-W y is left: a slide to the right is a negative ISO slip angle, and the forces and
		// moments about z change sign.
		FDSMagicFormulaInput In;
		In.Fz = Fz;
		In.Kappa = Out.SlipRatio;
		In.Alpha = -Out.SlipAngle;
		In.Vx = Vx;
		const FDSMagicFormulaOutput M = EvalMagicFormula(P, In);
		Out.Fx = M.Fx;
		Out.Fy = -M.Fy;
		Out.Mz = -M.Mz;
		Out.RollingTorque = M.My;
		Out.DFxDOmega = std::max(M.DFxDKappa, 0.0) * Radius / Denom;
		return Out;
	}
}
