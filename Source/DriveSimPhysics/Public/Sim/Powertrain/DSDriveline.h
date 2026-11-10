#pragma once

// Driveline (Phase 4.6): what sits between the gearbox and the wheels. Docs/Physics/10-driveline.md. Pure C++.
//
//   gearbox output after the final drive (inertia I)  ->  centre differential, when both axles are driven
//     ->  axle differential  ->  half-shaft (torsional spring and damper)  ->  wheel
//
// Half-shaft, implicit: T = k (theta + h dw) + c dw, with dw the speed of the shaft's differential end over its
// wheel's after the substep and theta the wind-up before it. So for a shaft torque T that end turns at
//     w_end = w_wheel(T) + (T - k theta) / (k h + c):
// the wheel's own response with the shaft's give added. The differentials are solved against that
// (DSDifferential.h) exactly as against the wheels themselves. With k = 0 the shafts are rigid.
//
// Output inertia: I (w' - w) / h = T_gearbox - T_differential. It is folded into the differential input's
// linearised response, so the clutch coupling (DSClutch.h) sees the whole driveline as one response.
//
// Every part is solved for the speeds at the substep's end, so the chain is one backward-Euler step of the
// coupled system: stable at any stiffness, at the cost of a little numerical damping (about 2 % of critical at
// 12 Hz and 2 kHz).

#include "Sim/DSMath.h"
#include "Sim/DSVehicleLayout.h"
#include "Sim/Powertrain/DSClutch.h"
#include "Sim/Powertrain/DSDifferential.h"
#include "Sim/Subsystems/DSWheelIntegrator.h"

namespace DS
{
	struct FDSDrivelineParams
	{
		double ShaftStiffness = 0.0;  // N*m/rad, each half-shaft with its joints; 0: rigid shafts
		double ShaftDamping = 0.0;    // N*m*s/rad
		// kg*m^2 at the axle's speed: crown wheel, differential and the shafts' inner joints. The gearbox's shafts
		// add theirs through the engaged gear (DSPowertrain.h, ReflectedGearboxInertia).
		double OutputInertia = 0.0;
	};

	// Estimate: the crown wheel, the differential and the inner joints of a transaxle, kg*m^2.
	inline constexpr double TypicalOutputInertia = 0.05;

	// Empty when usable; otherwise the problem.
	inline const char* CheckDrivelineParams(const FDSDrivelineParams& P)
	{
		if (!(P.ShaftStiffness >= 0.0 && P.ShaftDamping >= 0.0 && P.OutputInertia >= 0.0)) { return "half-shaft stiffness, damping and the output inertia cannot be negative"; }
		// A shaft that only damps would wind up without limit under a steady torque.
		if (P.ShaftDamping > 0.0 && !(P.ShaftStiffness > 0.0)) { return "half-shaft damping needs a stiffness"; }
		return "";
	}

	inline bool HasCompliantShafts(const FDSDrivelineParams& P) { return P.ShaftStiffness > 0.0; }

	struct FDSDrivelineState
	{
		FRadPerSec Omega = 0.0;               // the gearbox's output after the final drive: the differential's input
		FRadians ShaftTwist[NumWheels] = {};  // each half-shaft's wind-up, + drives its wheel forward
		FNewtonMetres InputTorque = 0.0;      // into the differential on the last substep; the next is linearised there
	};

	// What one substep's solve gives each driven wheel and how each differential ended up.
	struct FDSDrivelineResult
	{
		FNewtonMetres Wheel[NumWheels] = {};      // half-shaft torque on each driven wheel
		FDSWheelSpinResult Result[NumWheels];     // each driven wheel after the substep at that torque
		FRadians Twist[NumWheels] = {};           // each half-shaft's wind-up after it
		FNewtonMetres Lock[NumDifferentials] = {};
		bool bLocked[NumDifferentials] = {};
	};

	// One substep of the differentials, half-shafts and driven wheels. Spin(i, T) is wheel i after the substep with
	// its half-shaft carrying T (FDSWheelSpinResult): tyre and brake included.
	template <typename FSpin>
	class TDSDrivelineSubstep
	{
	public:
		// Diffs: NumDifferentials of them. bAxleDriven: front, rear.
		TDSDrivelineSubstep(const FDSDrivelineParams& InParams, const FDSDifferentialParams* InDiffs, const bool* InAxleDriven,
			const FDSDrivelineState& InState, FSeconds InH, const FSpin& InSpin)
			: P(InParams), Diffs(InDiffs), bAxleDriven(InAxleDriven), S(InState), H(InH), Spin(InSpin)
			, Rate(HasCompliantShafts(InParams) ? InParams.ShaftStiffness * InH + InParams.ShaftDamping : 0.0)
		{
		}

		// The differential input's speed after the substep for a torque T into it. Out, if given, receives the
		// wheels' torques and what the differentials did.
		FRadPerSec InputAfter(FNewtonMetres T, FDSDrivelineResult* Out) const
		{
			if (!(bAxleDriven[0] && bAxleDriven[1])) { return AxleAfter(bAxleDriven[0] ? 0 : 1, T, Out); }
			const FDSDifferentialParams& Centre = Diffs[DiffCentre];
			const FDSDifferentialResult C = SolveDifferentialNode(Centre, T, T >= 0.0,
				[&](FNewtonMetres Ta) { return AxleAfter(0, Ta, nullptr); }, [&](FNewtonMetres Ta) { return AxleAfter(1, Ta, nullptr); });
			if (Out)
			{
				Out->Lock[DiffCentre] = C.LockTorque;
				Out->bLocked[DiffCentre] = C.bLocked;
			}
			const FRadPerSec Front = AxleAfter(0, C.TorqueA, Out);
			return DifferentialInputSpeed(Centre, Front, AxleAfter(1, C.TorqueB, Out));
		}

		// The same response, linearised about the last substep's torque. A limited-slip differential's lock depends
		// on the torque through it, so the trials sit at the working torque and a little beyond it: near zero they
		// would find it slipping when at the working torque it is locked.
		FDSAxleResponse LineariseInput() const
		{
			const double Last = S.InputTorque;
			const double Probe = Last < 0.0 ? -100.0 : 100.0; // N*m
			const double AtLast = InputAfter(Last, nullptr);
			FDSAxleResponse R;
			R.Gain = (InputAfter(Last + Probe, nullptr) - AtLast) / Probe;
			R.Omega0 = AtLast - R.Gain * Last;
			return R;
		}

	private:
		// How much faster than its wheel the differential end of wheel i's shaft turns, with the shaft carrying T.
		double EndLead(int i, FNewtonMetres T) const { return Rate > 0.0 ? (T - P.ShaftStiffness * S.ShaftTwist[i]) / Rate : 0.0; }

		// An axle's differential: its input speed after the substep for a torque T into it.
		FRadPerSec AxleAfter(int a, FNewtonMetres T, FDSDrivelineResult* Out) const
		{
			const int L = 2 * a, R = L + 1;
			const FDSDifferentialResult D = SolveDifferentialNode(Diffs[a], T, T >= 0.0,
				[&](FNewtonMetres Tw) { return Spin(L, Tw).Omega + EndLead(L, Tw); }, [&](FNewtonMetres Tw) { return Spin(R, Tw).Omega + EndLead(R, Tw); });
			const FDSWheelSpinResult Left = Spin(L, D.TorqueA), Right = Spin(R, D.TorqueB);
			const double LeadL = EndLead(L, D.TorqueA), LeadR = EndLead(R, D.TorqueB);
			if (Out)
			{
				Out->Wheel[L] = D.TorqueA;
				Out->Wheel[R] = D.TorqueB;
				Out->Result[L] = Left;
				Out->Result[R] = Right;
				Out->Twist[L] = S.ShaftTwist[L] + H * LeadL;
				Out->Twist[R] = S.ShaftTwist[R] + H * LeadR;
				Out->Lock[a] = D.LockTorque;
				Out->bLocked[a] = D.bLocked;
			}
			return DifferentialInputSpeed(Diffs[a], Left.Omega + LeadL, Right.Omega + LeadR);
		}

		const FDSDrivelineParams& P;
		const FDSDifferentialParams* Diffs;
		const bool* bAxleDriven;
		const FDSDrivelineState& S;
		FSeconds H;
		const FSpin& Spin;
		double Rate; // N*m per rad/s across a shaft within the substep: k h + c; 0 with rigid shafts
	};

	// The output shaft's inertia, in front of the differential. R: the differential input's response; Omega: the
	// shaft's speed before the substep. Returns the response the gearbox sees.
	inline FDSAxleResponse AddOutputInertia(const FDSAxleResponse& R, double Inertia, FRadPerSec Omega, FSeconds H)
	{
		const double X = Inertia * R.Gain / H;
		FDSAxleResponse Out;
		Out.Gain = R.Gain / (1.0 + X);
		Out.Omega0 = (R.Omega0 + X * Omega) / (1.0 + X);
		return Out;
	}

	// And the torque that goes on into the differential when the gearbox puts T on the shaft: the rest spins the shaft up.
	inline FNewtonMetres TorquePastOutputInertia(const FDSAxleResponse& R, double Inertia, FRadPerSec Omega, FSeconds H, FNewtonMetres T)
	{
		return (T - Inertia * (R.Omega0 - Omega) / H) / (1.0 + Inertia * R.Gain / H);
	}

	namespace DrivelineDetail
	{
		// The solve for a torque into the differential, with S advanced to the substep's end.
		template <typename FSpin>
		FDSDrivelineResult Advance(const TDSDrivelineSubstep<FSpin>& Solve, const bool* bAxleDriven, FDSDrivelineState& S, FNewtonMetres InputTorque)
		{
			FDSDrivelineResult Out;
			S.InputTorque = InputTorque;
			S.Omega = Solve.InputAfter(InputTorque, &Out);
			for (int i = 0; i < NumWheels; ++i)
			{
				if (bAxleDriven[i / 2]) { S.ShaftTwist[i] = Out.Twist[i]; }
			}
			return Out;
		}
	}

	// One substep of the whole driveline, S advanced to its end. GearboxInertia: what the gearbox adds to
	// P.OutputInertia on the output shaft. GearboxTorque(Response) returns the torque the gearbox puts on that
	// shaft, given how the shaft's speed after the substep answers to it: the clutch coupling solves against that.
	template <typename FSpin, typename FGearboxTorque>
	FDSDrivelineResult StepDriveline(const FDSDrivelineParams& P, const FDSDifferentialParams* Diffs, const bool* bAxleDriven, double GearboxInertia,
		FDSDrivelineState& S, FSeconds H, const FSpin& Spin, FGearboxTorque&& GearboxTorque)
	{
		const TDSDrivelineSubstep<FSpin> Solve(P, Diffs, bAxleDriven, S, H, Spin);
		const double Inertia = P.OutputInertia + GearboxInertia;
		const FRadPerSec Before = S.Omega;
		const FDSAxleResponse Input = Solve.LineariseInput();
		const FNewtonMetres Torque = GearboxTorque(AddOutputInertia(Input, Inertia, Before, H));
		// What the shaft's own inertia does not take goes on into the differential.
		return DrivelineDetail::Advance(Solve, bAxleDriven, S, TorquePastOutputInertia(Input, Inertia, Before, H, Torque));
	}

	// The same with the torque on the output shaft given (a drive with no clutch to solve). With no inertia on the
	// shaft the torque goes straight into the differential and nothing needs linearising.
	template <typename FSpin>
	FDSDrivelineResult StepDrivelineAtTorque(const FDSDrivelineParams& P, const FDSDifferentialParams* Diffs, const bool* bAxleDriven,
		FDSDrivelineState& S, FSeconds H, const FSpin& Spin, FNewtonMetres Torque)
	{
		if (P.OutputInertia > 0.0) { return StepDriveline(P, Diffs, bAxleDriven, 0.0, S, H, Spin, [Torque](const FDSAxleResponse&) { return Torque; }); }
		return DrivelineDetail::Advance(TDSDrivelineSubstep<FSpin>(P, Diffs, bAxleDriven, S, H, Spin), bAxleDriven, S, Torque);
	}
}
