#pragma once

// Per-corner suspension (Phase 5.1): wheel-rate spring, 4-way damper, progressive bump stop, anti-roll bar, and
// the wheel's own mass between the suspension and the tyre. Equations: Docs/Physics/12-chassis.md.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleParams.h"
#include "Sim/Tyre/DSTyreVertical.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	// Velocity in m/s, + compressing. Below the knee each direction has its slow rate; above it, its fast rate on
	// the speed past the knee (digressive when fast < slow).
	inline FNewtons DamperForce(const FDSSuspensionParams& P, double Velocity)
	{
		const bool bBump = Velocity >= 0.0;
		const double Slow = bBump ? P.BumpSlow : P.ReboundSlow, Fast = bBump ? P.BumpFast : P.ReboundFast;
		const double V = std::abs(Velocity);
		const double F = V <= P.DamperKnee ? Slow * V : Slow * P.DamperKnee + Fast * (V - P.DamperKnee);
		return bBump ? F : -F;
	}

	// Compression in metres from full extension.
	inline FNewtons BumpStopForce(const FDSSuspensionParams& P, FMetres Compression)
	{
		const double X = Compression - P.MaxCompression;
		return X > 0.0 ? P.BumpStopRate * X + P.BumpStopCubic * X * X * X : 0.0;
	}

	// Spring, bump stop and damper: the force pushing the wheel away from the body. The anti-roll bar is apart.
	inline FNewtons SuspensionForce(const FDSSuspensionParams& P, FMetres Compression, double Velocity)
	{
		return P.SpringRate * Compression + BumpStopForce(P, Compression) + DamperForce(P, Velocity);
	}

	// Ride frequency of a corner, Hz: the sprung mass on the spring and the tyre in series.
	inline double RideFrequency(const FDSSuspensionParams& P, double TyreStiffness, FKilograms SprungCornerMass)
	{
		const double Ride = P.SpringRate * TyreStiffness / (P.SpringRate + TyreStiffness);
		return std::sqrt(Ride / SprungCornerMass) / (2.0 * 3.14159265358979323846);
	}

	struct FDSCornerVerticalInputs
	{
		FMetres Compression = 0.0;       // last step's; 0 = full extension
		double CompressionVelocity = 0.0; // last step's, + compressing: picks the damper's region
		FMetres OtherCompression = 0.0;  // the other wheel on the axle, last step's (the anti-roll bar)
		bool bHasGround = false;
		double RoadInput = 0.0;          // deflection the tyre would have at full extension
		double RoadRate = 0.0;
		double Nz = 1.0;                 // contact normal . suspension axis
		FMetres TyreDeflection = 0.0;    // last step's: picks the linear region of a tyre that may be on its rim
		double HubVelocity = 0.0;        // the wheel's speed along the suspension axis, world frame, last step's
		double MountVelocity = 0.0;      // the body's speed at the hardpoint along the axis, now
		double Gravity = 0.0;            // gravity's pull on the wheel down the axis, m/s^2
	};

	struct FDSCornerVertical
	{
		FMetres Compression = 0.0;
		FMetres TyreDeflection = 0.0;
		FNewtons TyreLoad = 0.0;
		FNewtons SuspensionForce = 0.0;  // on the wheel, away from the body: spring, stop, damper and bar
		double HubVelocity = 0.0;
	};

	// The corner's vertical step. The wheel (mass m) sits between the suspension and the tyre; along the axis
	//   m * du/dt = Nz * Ft(d, d') - Fs(c, c') - m * g,   u = mount velocity + c',   d = RoadInput - Nz * c,
	// solved for the new compression c with one implicit Euler step, the spring, damper and tyre linear about
	// their current region, which is stable at any Dt. The anti-roll bar's pull from the other wheel uses that
	// wheel's last compression; its own half is implicit, which keeps the coupling stable. With m = 0 this is the
	// massless wheel of Phases 2-4: the suspension force equals the tyre load's component along the axis.
	inline FDSCornerVertical SolveCornerVertical(const FDSSuspensionParams& S, const FDSTyreVerticalParams& T,
		const FDSCornerVerticalInputs& In, FSeconds Dt)
	{
		const double C0 = In.Compression;
		// Spring and bar, plus the bump stop linear about C0, so it engages without a kink in time.
		double Ks = S.SpringRate + S.AntiRollRate;
		double F0 = -S.AntiRollRate * In.OtherCompression;
		if (C0 > S.MaxCompression)
		{
			const double X = C0 - S.MaxCompression;
			const double Kb = S.BumpStopRate + 3.0 * S.BumpStopCubic * X * X;
			Ks += Kb;
			F0 += BumpStopForce(S, C0) - Kb * C0;
		}
		// The damper, linear in the region last step's velocity is in.
		const bool bBump = In.CompressionVelocity >= 0.0;
		const double Slow = bBump ? S.BumpSlow : S.ReboundSlow, Fast = bBump ? S.BumpFast : S.ReboundFast;
		const bool bFast = std::abs(In.CompressionVelocity) > S.DamperKnee;
		const double Ds = (bFast ? Fast : Slow) / Dt;
		if (bFast) { F0 += (bBump ? 1.0 : -1.0) * S.DamperKnee * (Slow - Fast); }
		// The wheel's inertia and weight.
		const double M = S.UnsprungMass / (Dt * Dt);
		const double Inertial = S.UnsprungMass * ((In.MountVelocity - In.HubVelocity) / Dt + In.Gravity);

		FDSCornerVertical Out;
		const auto Finish = [&](FMetres C, FNewtons Load)
		{
			Out.Compression = C;
			Out.TyreDeflection = In.RoadInput - In.Nz * C;
			Out.TyreLoad = Load;
			Out.HubVelocity = (C - C0) / Dt + In.MountVelocity;
			// From the wheel's momentum: exact whichever region or stop the step ended in.
			Out.SuspensionForce = In.Nz * Load - S.UnsprungMass * ((Out.HubVelocity - In.HubVelocity) / Dt + In.Gravity);
			return Out;
		};
		if (In.bHasGround)
		{
			const double Nz = In.Nz;
			const double Cz = T.Damping * Nz * Nz / Dt;
			const bool bOnRim = T.RimDeflection > 0.0 && In.TyreDeflection > T.RimDeflection;
			const double Kt = T.Stiffness + (bOnRim ? T.RimStiffness : 0.0);
			const double Ft0 = bOnRim ? -T.RimStiffness * T.RimDeflection : 0.0;
			const double C = (Nz * (Kt * In.RoadInput + Ft0 + T.Damping * In.RoadRate) + (Ds + Cz + M) * C0 - F0 - Inertial)
				/ (Ks + Ds + Kt * Nz * Nz + Cz + M);
			const double Cn = std::max(C, 0.0);
			const double Load = EvalTyreVerticalForce(T, In.RoadInput - Nz * Cn, In.RoadRate - Nz * (Cn - C0) / Dt);
			if (Load > 0.0) { return Finish(Cn, Load); }
		}
		// Off the ground: the spring extends the wheel against its damper and its inertia, down to full extension.
		return Finish(std::max(((Ds + M) * C0 - F0 - Inertial) / (Ks + Ds + M), 0.0), 0.0);
	}

	// The corner over one physics step Dt in NumSubsteps solves: the wheel's own mode (wheel hop, ~14 Hz) needs the
	// 2 kHz rate, where implicit Euler's numerical damping is 2 % of critical (9 % at 500 Hz). The road input moves
	// at its rate through the step; the body's speed and the other wheel's compression hold. The loads are the
	// step's means, so the body takes the impulse the wheel did; the states are the step's last.
	inline FDSCornerVertical StepCornerVertical(const FDSSuspensionParams& S, const FDSTyreVerticalParams& T,
		const FDSCornerVerticalInputs& In, FSeconds Dt, int NumSubsteps)
	{
		if (NumSubsteps <= 1 || S.UnsprungMass <= 0.0) { return SolveCornerVertical(S, T, In, Dt); }
		const double H = Dt / NumSubsteps;
		FDSCornerVerticalInputs Sub = In;
		Sub.RoadInput = In.RoadInput - In.RoadRate * Dt; // where the road was at the start of the step
		FDSCornerVertical Out;
		double Load = 0.0, Force = 0.0;
		for (int k = 0; k < NumSubsteps; ++k)
		{
			Sub.RoadInput += In.RoadRate * H;
			Out = SolveCornerVertical(S, T, Sub, H);
			Load += Out.TyreLoad / NumSubsteps;
			Force += Out.SuspensionForce / NumSubsteps;
			Sub.CompressionVelocity = (Out.Compression - Sub.Compression) / H;
			Sub.Compression = Out.Compression;
			Sub.TyreDeflection = Out.TyreDeflection;
			Sub.HubVelocity = Out.HubVelocity;
		}
		Out.TyreLoad = Load;
		Out.SuspensionForce = Force;
		return Out;
	}
}
