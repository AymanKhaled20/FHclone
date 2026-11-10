#pragma once

// Differential (Phase 4.5): splits a shaft's torque over two outputs and limits how far their speeds may differ.
// Docs/Physics/09-differential.md. Pure C++.
//
// An axle differential's outputs are the left (A) and right (B) wheels; a centre differential's are the front (A)
// and rear (B) axles. Open, the outputs get TorqueSplit and 1 - TorqueSplit of the input torque and turn freely
// against each other; the input shaft turns at the same weighted mean of their speeds. A limited-slip differential
// adds a friction torque between the outputs that opposes their speed difference, up to a lock capacity:
//
//   clutch pack   capacity = Preload + Lock x |input torque|, Lock different driving and coasting (the ramps)
//   Torsen        the same form, Lock = (TBR - 1) / (TBR + 1) from the torque bias ratio, almost no preload
//   viscous       no capacity: the torque grows with the speed difference, rate x difference^exponent
//   electronic    a clutch pack whose capacity a controller commands (PTV Plus; the controller is Phase 7's)
//   locked        unlimited capacity (a spool, or a locked centre differential)
//
// A centre differential with TorqueSplit 0 is an on-demand coupling: the input shaft is rigid with the rear axle and
// the lock is the clutch that brings the front axle in.
//
// The friction is solved implicitly each substep, as the clutch is: the torque that would leave both outputs at the
// same speed is found from their responses; inside the capacity the differential is locked, beyond it it slips at
// the capacity. So it does not chatter at 2 kHz.

#include "Sim/DSMath.h"
#include "Sim/Powertrain/DSClutch.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace DS
{
	enum class EDSDifferentialType : int { Open, Locked, ClutchPack, Torsen, Viscous, Electronic };

	struct FDSDifferentialParams
	{
		EDSDifferentialType Type = EDSDifferentialType::Open;
		double TorqueSplit = 0.5;      // share of the input torque output A gets when open (0.5: an axle differential)
		// The lock capacity is the largest difference between the two outputs' torques beyond the open split.
		FNewtonMetres Preload = 0.0;   // capacity with no input torque
		double PowerLock = 0.0;        // capacity per N*m of input torque, driving (the "locking value": 0.22 is 22 %)
		double CoastLock = 0.0;        // and on the overrun
		double ViscousRate = 0.0;      // N*m of torque difference per (rad/s)^ViscousExponent of speed difference
		double ViscousExponent = 1.0;  // below 1 the fluid thins as it shears
		FNewtonMetres ControlledLock = 0.0; // capacity an electronic lock adds on command
	};

	inline FDSDifferentialParams MakeOpenDifferential(double TorqueSplit = 0.5)
	{
		FDSDifferentialParams P;
		P.TorqueSplit = TorqueSplit;
		return P;
	}

	inline FDSDifferentialParams MakeLockedDifferential(double TorqueSplit = 0.5)
	{
		FDSDifferentialParams P;
		P.Type = EDSDifferentialType::Locked;
		P.TorqueSplit = TorqueSplit;
		return P;
	}

	// Salisbury (clutch-pack) differential from its locking values.
	inline FDSDifferentialParams MakeClutchPackDifferential(FNewtonMetres Preload, double PowerLock, double CoastLock)
	{
		FDSDifferentialParams P;
		P.Type = EDSDifferentialType::ClutchPack;
		P.Preload = Preload;
		P.PowerLock = PowerLock;
		P.CoastLock = CoastLock;
		return P;
	}

	// The locking value a ramp angle gives. The cross pin carries the input torque into the pressure rings at
	// RampRadius; a ramp at Angle to the axle's axis turns that tangential force into a clamp force 1 / tan(Angle)
	// as large, which presses FacesPerSide friction faces of mean radius ClutchRadius on each side.
	inline double RampLockValue(FRadians Angle, int FacesPerSide, double Friction, FMetres ClutchRadius, FMetres RampRadius)
	{
		return Friction * FacesPerSide * ClutchRadius / (RampRadius * std::tan(Angle));
	}

	// Helical-gear (Torsen) differential from its torque bias ratios: the slower output can carry up to TBR times
	// the faster one's torque, so with one wheel in the air it sends nothing to either.
	inline FDSDifferentialParams MakeTorsenDifferential(double PowerBiasRatio, double CoastBiasRatio, FNewtonMetres Preload = 0.0)
	{
		FDSDifferentialParams P;
		P.Type = EDSDifferentialType::Torsen;
		P.Preload = Preload;
		P.PowerLock = (PowerBiasRatio - 1.0) / (PowerBiasRatio + 1.0);
		P.CoastLock = (CoastBiasRatio - 1.0) / (CoastBiasRatio + 1.0);
		return P;
	}

	inline FDSDifferentialParams MakeViscousDifferential(double ViscousRate, double ViscousExponent = 1.0, double TorqueSplit = 0.5)
	{
		FDSDifferentialParams P;
		P.Type = EDSDifferentialType::Viscous;
		P.ViscousRate = ViscousRate;
		P.ViscousExponent = ViscousExponent;
		P.TorqueSplit = TorqueSplit;
		return P;
	}

	// An electronically controlled lock: open until its controller commands a capacity (ControlledLock).
	inline FDSDifferentialParams MakeElectronicDifferential(FNewtonMetres ControlledLock = 0.0, double TorqueSplit = 0.5)
	{
		FDSDifferentialParams P;
		P.Type = EDSDifferentialType::Electronic;
		P.ControlledLock = ControlledLock;
		P.TorqueSplit = TorqueSplit;
		return P;
	}

	// From the reference data (Data/Vehicles/schema.json, transmission.differential): "open" (or nothing), "locked",
	// "clutch_pack" or "torsen", the last two with their preload and locking values. False for any other type.
	DRIVESIMPHYSICS_API bool MakeDifferentialParams(const std::string& Type, FNewtonMetres Preload, double PowerLock, double CoastLock,
		FDSDifferentialParams& Out);

	// Empty when the data is usable, else what is wrong.
	DRIVESIMPHYSICS_API const char* CheckDifferentialParams(const FDSDifferentialParams& P);
	DRIVESIMPHYSICS_API const char* DifferentialTypeName(EDSDifferentialType Type);

	// Nothing acts between the outputs: the torque is split and that is all.
	inline bool IsOpenDifferential(const FDSDifferentialParams& P)
	{
		return P.Type == EDSDifferentialType::Open
			|| (P.Type != EDSDifferentialType::Locked && P.Preload <= 0.0 && P.PowerLock <= 0.0 && P.CoastLock <= 0.0 && P.ViscousRate <= 0.0
				&& P.ControlledLock <= 0.0);
	}

	// Largest friction torque difference the differential holds at this input torque. bPower: the input torque
	// pushes the car forward. The ramps only know the torque's direction, so driving in reverse loads the coast
	// ramps, as engine braking does.
	inline FNewtonMetres DifferentialLockCapacity(const FDSDifferentialParams& P, FNewtonMetres InputTorque, bool bPower)
	{
		if (P.Type == EDSDifferentialType::Open) { return 0.0; }
		return std::max(P.Preload, 0.0) + std::max(P.ControlledLock, 0.0) + std::max(bPower ? P.PowerLock : P.CoastLock, 0.0) * std::abs(InputTorque);
	}

	struct FDSDifferentialResult
	{
		FNewtonMetres TorqueA = 0.0;
		FNewtonMetres TorqueB = 0.0;
		FNewtonMetres LockTorque = 0.0; // torque difference the lock adds, + moves torque from A to B (A is faster)
		bool bLocked = false;           // the lock's friction holds the outputs at one speed
	};

	// One substep, with each output's speed afterwards linear in its own torque (Omega0 + Gain x torque).
	DRIVESIMPHYSICS_API FDSDifferentialResult SolveDifferential(const FDSDifferentialParams& P, FNewtonMetres InputTorque, bool bPower,
		const FDSAxleResponse& A, const FDSAxleResponse& B);

	// The same against the real outputs: AfterA(T) and AfterB(T) give each output's speed after the substep for a
	// torque T (a half-shaft's inner end, its wheel's integrator behind it, or an axle through its own
	// differential). Their responses have
	// kinks (a brake holding a wheel, a tyre saturating), so the solve is linearised twice: at the open split, then
	// at its own answer. Each trial torque goes the way the lock moves that output's torque (away from the faster
	// output, towards the slower), so a wheel at the edge of its brake's hold is measured on the side it will be on.
	template <typename FAfterA, typename FAfterB>
	FDSDifferentialResult SolveDifferentialNode(const FDSDifferentialParams& P, FNewtonMetres InputTorque, bool bPower, FAfterA&& AfterA, FAfterB&& AfterB)
	{
		FDSDifferentialResult R;
		R.TorqueA = P.TorqueSplit * InputTorque;
		R.TorqueB = (1.0 - P.TorqueSplit) * InputTorque;
		if (IsOpenDifferential(P)) { return R; }
		for (int Pass = 0; Pass < 2; ++Pass)
		{
			const double A0 = AfterA(R.TorqueA);
			const double B0 = AfterB(R.TorqueB);
			// The lock moves torque towards B when A is the faster: first by the speeds, then by the first answer.
			const bool bTowardsB = Pass == 0 ? A0 >= B0 : R.LockTorque >= 0.0;
			const double Probe = bTowardsB ? 50.0 : -50.0; // N*m
			FDSAxleResponse A, B;
			A.Gain = std::max((AfterA(R.TorqueA - Probe) - A0) / -Probe, 0.0);
			B.Gain = std::max((AfterB(R.TorqueB + Probe) - B0) / Probe, 0.0);
			A.Omega0 = A0 - A.Gain * R.TorqueA;
			B.Omega0 = B0 - B.Gain * R.TorqueB;
			R = SolveDifferential(P, InputTorque, bPower, A, B);
		}
		return R;
	}

	// The input shaft's speed from its outputs'.
	inline FRadPerSec DifferentialInputSpeed(const FDSDifferentialParams& P, FRadPerSec OmegaA, FRadPerSec OmegaB)
	{
		return P.TorqueSplit * OmegaA + (1.0 - P.TorqueSplit) * OmegaB;
	}
}
