#include "Sim/Powertrain/DSDifferential.h"

#include <cmath>
#include <limits>

namespace DS
{
	bool MakeDifferentialParams(const std::string& Type, FNewtonMetres Preload, double PowerLock, double CoastLock, FDSDifferentialParams& Out)
	{
		if (Type.empty() || Type == "open") { Out = MakeOpenDifferential(); return true; }
		if (Type == "locked") { Out = MakeLockedDifferential(); return true; }
		if (Type == "clutch_pack" || Type == "torsen")
		{
			Out = MakeClutchPackDifferential(Preload, PowerLock, CoastLock);
			if (Type == "torsen") { Out.Type = EDSDifferentialType::Torsen; }
			return true;
		}
		return false;
	}

	const char* CheckDifferentialParams(const FDSDifferentialParams& P)
	{
		if (!(P.TorqueSplit >= 0.0 && P.TorqueSplit <= 1.0)) { return "the torque split must be between 0 and 1"; }
		if (!(P.Preload >= 0.0 && P.ViscousRate >= 0.0 && P.ControlledLock >= 0.0)) { return "preload, viscous rate and commanded lock cannot be negative"; }
		if (!(P.ViscousExponent > 0.0 && P.ViscousExponent <= 2.0)) { return "the viscous exponent must be above 0 and at most 2"; }
		// A locking value of 1 already sends the whole input torque to one side.
		if (!(P.PowerLock >= 0.0 && P.PowerLock <= 1.0 && P.CoastLock >= 0.0 && P.CoastLock <= 1.0)) { return "locking values must be between 0 and 1"; }
		if ((P.Type == EDSDifferentialType::ClutchPack || P.Type == EDSDifferentialType::Torsen) && IsOpenDifferential(P))
		{
			return "a limited-slip differential needs a preload or locking values";
		}
		return "";
	}

	const char* DifferentialTypeName(EDSDifferentialType Type)
	{
		switch (Type)
		{
		case EDSDifferentialType::Locked: return "locked";
		case EDSDifferentialType::ClutchPack: return "clutch pack";
		case EDSDifferentialType::Torsen: return "Torsen";
		case EDSDifferentialType::Viscous: return "viscous";
		case EDSDifferentialType::Electronic: return "electronic";
		default: return "open";
		}
	}

	FDSDifferentialResult SolveDifferential(const FDSDifferentialParams& P, FNewtonMetres InputTorque, bool bPower,
		const FDSAxleResponse& A, const FDSAxleResponse& B)
	{
		const double OpenA = P.TorqueSplit * InputTorque;
		const double OpenB = (1.0 - P.TorqueSplit) * InputTorque;
		// X moves torque from A to B. The speed difference after the substep: A minus B = DeltaOpen - G X.
		const double DeltaOpen = (A.Omega0 + A.Gain * OpenA) - (B.Omega0 + B.Gain * OpenB);
		const double G = A.Gain + B.Gain;
		const double Cap = P.Type == EDSDifferentialType::Locked ? std::numeric_limits<double>::infinity()
			: 0.5 * DifferentialLockCapacity(P, InputTorque, bPower);
		const double Viscous = P.Type == EDSDifferentialType::Open ? 0.0 : 0.5 * std::max(P.ViscousRate, 0.0);

		FDSDifferentialResult R;
		double X = 0.0;
		if (G > 1e-12)
		{
			const double Stick = DeltaOpen / G;
			if (std::abs(Stick) <= Cap)
			{
				X = Stick;
				R.bLocked = Cap > 0.0;
			}
			else
			{
				// Slipping: the friction at its capacity, plus the viscous part at the speed difference D that is left:
				// D + G Viscous D^n = Free.
				const double Free = std::abs(DeltaOpen) - G * Cap;
				const double N = P.ViscousExponent;
				double D = Free;
				if (Viscous > 0.0 && N == 1.0) { D = Free / (1.0 + G * Viscous); }
				else if (Viscous > 0.0)
				{
					// The left side rises with D from 0 to past Free: bisect.
					double Lo = 0.0, Hi = Free;
					for (int i = 0; i < 48; ++i)
					{
						const double Mid = 0.5 * (Lo + Hi);
						(Mid + G * Viscous * std::pow(Mid, N) > Free ? Hi : Lo) = Mid;
					}
					D = 0.5 * (Lo + Hi);
				}
				X = Sign(Stick) * (Cap + (Viscous > 0.0 ? Viscous * std::pow(D, N) : 0.0));
			}
		}
		else
		{
			// Neither output answers to torque (both held by their brakes): nothing to move.
			R.bLocked = DeltaOpen == 0.0 && Cap > 0.0;
		}
		R.TorqueA = OpenA - X;
		R.TorqueB = OpenB + X;
		R.LockTorque = 2.0 * X;
		return R;
	}
}
