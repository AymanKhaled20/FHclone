#include "Sim/Tyre/DSTyreTransient.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	namespace
	{
		constexpr double StandardGravity = 9.80665;

		// Scale factor that brings (Fx, Fy) inside the friction ellipse of semi-axes (Rx, Ry); 1 when already inside.
		double EllipseScale(double Fx, double Fy, double Rx, double Ry)
		{
			const double Ex = Fx / std::max(Rx, 1e-9);
			const double Ey = Fy / std::max(Ry, 1e-9);
			const double E = std::sqrt(Ex * Ex + Ey * Ey);
			return E > 1.0 ? 1.0 / E : 1.0;
		}
	}

	FDSTyreTransientLoad MakeTransientLoad(const FDSMagicFormulaParams& P, const FDSTyreTransientParams& TP, FNewtons Fz)
	{
		FDSTyreTransientLoad L;
		L.Fz = Fz;
		if (!(Fz > 0.0)) { return L; }
		L.K = EvalMagicFormulaStiffness(P, Fz);
		L.K.SigmaX = std::max(L.K.SigmaX, TP.MinRelaxationLength);
		L.K.SigmaY = std::max(L.K.SigmaY, TP.MinRelaxationLength);
		const double PatchMass = Fz / StandardGravity;
		L.DampingX = 2.0 * TP.BristleDampingRatio * std::sqrt(std::max(L.K.Cx, 0.0) * PatchMass);
		L.DampingY = 2.0 * TP.BristleDampingRatio * std::sqrt(std::max(L.K.Cy, 0.0) * PatchMass);
		return L;
	}

	FDSTyreTransientResult EvalTransientTyre(const FDSMagicFormulaParams& P, const FDSTyreTransientParams& TP,
		const FDSTyreTransientLoad& L, const FDSTyreTransientState& S, double Vx, double Vy, FRadPerSec Omega, FMetres Radius,
		FSeconds Dt, double LowSpeedBlend)
	{
		FDSTyreTransientResult R;
		FDSTyreForces& Out = R.Forces;
		const double SpeedAbs = std::abs(Vx);
		const double Denom = std::max(SpeedAbs, LowSpeedBlend);
		Out.SlipRatio = (Omega * Radius - Vx) / Denom;
		if (!(L.Fz > 0.0) || !(Dt > 0.0))
		{
			// Airborne: the patch springs back to the rim.
			Out.RollingTorque = 0.0;
			return R;
		}
		const FDSMagicFormulaStiffness& K = L.K;

		// Implicit relaxation step of dz/dt = -Vs - (|Vx| / sigma) z.
		const double Ax = 1.0 + Dt * SpeedAbs / K.SigmaX;
		const double Ay = 1.0 + Dt * SpeedAbs / K.SigmaY;
		double Zx = (S.Zx + Dt * (Omega * Radius - Vx)) / Ax;
		double Zy = (S.Zy - Dt * Vy) / Ay;

		// Keep the state inside the slips the Magic Formula is fitted for (alpha' in ISO-W is atan(zy / sigmay)).
		Zx = Clamp(Zx, K.SigmaX * P.KPUMIN, K.SigmaX * P.KPUMAX);
		Zy = Clamp(Zy, K.SigmaY * std::tan(P.ALPMIN), K.SigmaY * std::tan(P.ALPMAX));

		// Bristle share of the force. Its spring part never exceeds the friction ellipse: beyond it the patch
		// slides and the deflection stops growing, so it recovers at once when the slip reverses.
		const double W = SmoothStep(TP.BlendSpeedLow, TP.BlendSpeedHigh, SpeedAbs);
		const double Share = 1.0 - W;
		const double LimX = K.MuX * L.Fz;
		const double LimY = K.MuY * L.Fz;
		bool bSliding = false;
		double BristleFx = 0.0, BristleFy = 0.0;
		if (Share > 0.0)
		{
			const double ZScale = EllipseScale(Share * K.Cx * Zx, Share * K.Cy * Zy, LimX, LimY);
			if (ZScale < 1.0)
			{
				Zx *= ZScale;
				Zy *= ZScale;
				bSliding = true;
			}
			BristleFx = K.Cx * Zx + L.DampingX * (Zx - S.Zx) / Dt;
			BristleFy = K.Cy * Zy + L.DampingY * (Zy - S.Zy) / Dt;
			const double FScale = EllipseScale(BristleFx, BristleFy, LimX, LimY);
			if (FScale < 1.0)
			{
				BristleFx *= FScale;
				BristleFy *= FScale;
				bSliding = true;
			}
		}
		R.Next = { Zx, Zy };

		// Magic Formula on the relaxed lateral slip. Sim y is right, ISO-W y is left: forces and moments about z flip.
		const double AlphaIso = std::atan(Zy / K.SigmaY);
		FDSMagicFormulaInput In;
		In.Fz = L.Fz;
		In.Kappa = Out.SlipRatio;
		In.Alpha = AlphaIso;
		In.Vx = Vx;
		const FDSMagicFormulaOutput M = EvalMagicFormula(P, In);

		Out.SlipAngle = -AlphaIso;
		Out.Fx = W * M.Fx + Share * BristleFx;
		Out.Fy = W * -M.Fy + Share * BristleFy;
		Out.Mz = W * -M.Mz;
		Out.RollingTorque = M.My;

		// d Fx / d Omega for the implicit wheel spin: the Magic Formula through the slip ratio, the bristle through
		// its deflection (dZx/dOmega = Dt R / Ax). A sliding bristle has no slope.
		const double MFSlope = std::max(M.DFxDKappa, 0.0) * Radius / Denom;
		const double BristleSlope = bSliding ? 0.0 : (K.Cx * Dt + L.DampingX) * Radius / Ax;
		Out.DFxDOmega = W * MFSlope + Share * BristleSlope;
		return R;
	}
}
