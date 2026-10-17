#include "Sim/DSVehicleModel.h"

#include "Sim/Subsystems/DSPlaceholderDrive.h"
#include "Sim/Subsystems/DSPlaceholderSuspension.h"
#include "Sim/Subsystems/DSPlaceholderTyre.h"
#include "Sim/Subsystems/DSWheelIntegrator.h"
#include "Sim/Tyre/DSMagicFormula.h"
#include "Sim/Tyre/DSTyreTransient.h"

namespace DS
{
	namespace
	{
		constexpr double TwoPi = 6.28318530717958647692;

		// Per-wheel values fixed for the duration of one step (the chassis does not move during the substeps).
		struct FWheelFrame
		{
			FVec3d Forward; // wheel heading projected on the road plane
			FVec3d Right;
			double Vx = 0.0;
			double Vy = 0.0;
		};

		const FDSMagicFormulaParams& AxleTyre(const FDSVehicleParams& P, int Wheel) { return P.TyreMF[Wheel < 2 ? 0 : 1]; }

		bool UsesTransientTyre(const FDSVehicleParams& P, int Wheel)
		{
			return P.TyreModel == EDSTyreModel::MagicFormula && HasTransientData(AxleTyre(P, Wheel));
		}

		// Tyre forces at spin rate Omega. Next receives the transient state after Dt (unchanged without one).
		FDSTyreForces EvalTyre(const FDSVehicleParams& P, int Wheel, const FWheelFrame& F, const FDSTyreTransientLoad& Load,
			const FDSWheelState& W, FRadPerSec Omega, FSeconds Dt, FDSTyreTransientState& Next)
		{
			Next = { W.PatchDeflectionX, W.PatchDeflectionY };
			if (UsesTransientTyre(P, Wheel))
			{
				const FDSTyreTransientResult R = EvalTransientTyre(AxleTyre(P, Wheel), P.TyreTransient, Load, Next, F.Vx, F.Vy, Omega,
					W.RollingRadius, Dt, P.Tyre.LowSpeedBlend);
				Next = R.Next;
				return R.Forces;
			}
			if (P.TyreModel == EDSTyreModel::MagicFormula)
			{
				return EvalMagicFormulaTyre(AxleTyre(P, Wheel), F.Vx, F.Vy, Omega, W.RollingRadius, W.Fz, P.Tyre.LowSpeedBlend);
			}
			return EvalPlaceholderTyre(P.Tyre, F.Vx, F.Vy, Omega, W.RollingRadius, W.Fz);
		}
	}

	FDSVehicleModel::FDSVehicleModel(const FDSVehicleParams& InParams)
		: Params(InParams)
	{
		Reset();
	}

	void FDSVehicleModel::Reset()
	{
		State = FDSVehicleState();
		bHasPrevVelocity = false;
		for (int i = 0; i < NumWheels; ++i)
		{
			ContactModels[i].Reset();
			PrevRoadInput[i] = 0.0;
			bHasRoadInput[i] = false;
		}
		State.FuelMassKg = Params.Fuel.TankLitres * Params.Fuel.DensityKgPerLitre;
	}

	void FDSVehicleModel::Step(FSeconds Dt, const FDSVehicleInputs& Inputs, const IDSContactProvider& Contact, FDSForceAccumulator& Out)
	{
		Out.Reset();
		if (Dt <= 0.0) { return; }

		const FDSChassisState& Chassis = State.Chassis;
		State.Inputs = Inputs;
		State.ChassisAcceleration = bHasPrevVelocity ? (Chassis.LinearVelocity - PrevVelocity) / Dt : FVec3d();
		PrevVelocity = Chassis.LinearVelocity;
		bHasPrevVelocity = true;
		const FVec3d Up = Chassis.Rotation.Rotate({ 0.0, 0.0, 1.0 });
		const FVec3d BodyForward = Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 });
		const FDSSuspensionParams& Susp = Params.Suspension;

		// 2. Steering -> wheel steer angles.
		const double Steer = Clamp(Inputs.Steer, -1.0, 1.0) * Params.Steering.MaxWheelAngle;
		for (int i = 0; i < NumWheels; ++i)
		{
			State.Wheels[i].SteerAngle = Params.Wheels[i].bSteered ? Steer : 0.0;
		}

		// 3. Contact patch per wheel and 4. corner vertical solve -> tyre load.
		for (int i = 0; i < NumWheels; ++i)
		{
			const FDSWheelParams& WP = Params.Wheels[i];
			FDSWheelState& W = State.Wheels[i];
			const FVec3d Hub = Chassis.BodyToWorld(WP.Hardpoint) - Up * (Susp.RestLength - W.Compression);
			const FVec3d Heading = FQuatd::FromAxisAngle(Up, W.SteerAngle).Rotate(BodyForward);
			const FDSContactPatch Patch = ContactModels[i].Evaluate(Params.Contact, Contact, Hub, Up, Heading, WP.Radius, WP.Width, State.SimTime);
			const double Nz = Patch.bHasGround ? std::max(Dot(Patch.Normal, Up), 0.1) : 1.0;

			// Deflection the tyre would have at full extension: the road input to the corner.
			const double RoadInput = Patch.Deflection + W.Compression * Nz;
			const double RoadRate = Patch.bHasGround && bHasRoadInput[i] ? (RoadInput - PrevRoadInput[i]) / Dt : 0.0;
			PrevRoadInput[i] = RoadInput;
			bHasRoadInput[i] = Patch.bHasGround;

			const FDSCornerVertical V = SolveCornerVertical(Susp, Params.TyreVertical, W.Compression, Patch.bHasGround, RoadInput, RoadRate, Nz, Dt);
			const FVec3d NewHub = Hub + Up * (V.Compression - W.Compression);
			W.CompressionVelocity = (V.Compression - W.Compression) / Dt;
			W.Compression = V.Compression;
			W.TyreDeflection = Patch.bHasGround ? V.TyreDeflection : 0.0;
			W.Fz = V.TyreLoad;
			W.bContact = V.TyreLoad > 0.0;
			W.ContactNormal = Patch.bHasGround ? Patch.Normal : Up;
			W.ContactPoint = NewHub - W.ContactNormal * LoadedRadius(WP.Radius, W.TyreDeflection);
			W.SurfaceId = Patch.SurfaceId;
			W.ContactRayHits = Patch.NumRayHits;
			W.bContactFallback = Patch.bSphereFallback;
			W.RollingRadius = EffectiveRollingRadius(Params.TyreVertical, WP.Radius, W.TyreDeflection);
		}

		// 5. Aero: drag only until Phase 6.
		const FVec3d V = Chassis.LinearVelocity;
		State.AeroForce = V * (-0.5 * Params.Aero.AirDensity * Params.Aero.DragArea * V.Length());

		// 6. Powertrain torque -> driven wheels.
		int NumDriven = 0;
		double DrivenOmega = 0.0;
		for (int i = 0; i < NumWheels; ++i)
		{
			if (Params.Wheels[i].bDriven) { ++NumDriven; DrivenOmega += State.Wheels[i].Omega; }
		}
		const double AxleTorque = NumDriven > 0 ? EvalPlaceholderDriveTorque(Params.Drive, Inputs, DrivenOmega / NumDriven) : 0.0;

		// 7. Brake torque requests (Phase 7 aids will modulate these per wheel).
		FWheelFrame Frames[NumWheels];
		for (int i = 0; i < NumWheels; ++i)
		{
			const FDSWheelParams& WP = Params.Wheels[i];
			FDSWheelState& W = State.Wheels[i];
			W.DriveTorque = WP.bDriven ? AxleTorque / NumDriven : 0.0;
			W.BrakeTorque = EvalPlaceholderBrakeTorque(Params.Brakes, WP, i < 2, Inputs);

			const FVec3d Heading = FQuatd::FromAxisAngle(Up, W.SteerAngle).Rotate(BodyForward);
			FWheelFrame& F = Frames[i];
			F.Forward = (Heading - W.ContactNormal * Dot(Heading, W.ContactNormal)).Normalized();
			F.Right = Cross(W.ContactNormal, F.Forward);
			const FVec3d Vp = Chassis.PointVelocity(W.ContactPoint);
			F.Vx = Dot(Vp, F.Forward);
			F.Vy = Dot(Vp, F.Right);
		}

		// 8. Substeps: tyre slip -> tyre forces -> implicit wheel spin. Forces are averaged over the step.
		const double SubDt = Dt / NumSubsteps;
		FDSTyreTransientLoad TyreLoads[NumWheels];
		for (int i = 0; i < NumWheels; ++i)
		{
			if (UsesTransientTyre(Params, i)) { TyreLoads[i] = MakeTransientLoad(AxleTyre(Params, i), Params.TyreTransient, State.Wheels[i].Fz); }
		}
		double SumFx[NumWheels] = {};
		double SumFy[NumWheels] = {};
		double SumMz[NumWheels] = {};
		for (int Sub = 0; Sub < NumSubsteps; ++Sub)
		{
			for (int i = 0; i < NumWheels; ++i)
			{
				const FDSWheelParams& WP = Params.Wheels[i];
				FDSWheelState& W = State.Wheels[i];
				const FWheelFrame& F = Frames[i];

				const double Arm = LoadedRadius(WP.Radius, W.TyreDeflection);
				FDSTyreTransientState Next;
				const FDSTyreForces T0 = EvalTyre(Params, i, F, TyreLoads[i], W, W.Omega, SubDt, Next);
				const double RollingTorque = T0.RollingTorque >= 0.0 ? T0.RollingTorque : Params.Tyre.RollingResistance * W.Fz * Arm;
				const FDSWheelSpinResult Spin = IntegrateWheelSpin(W.Omega, WP.Inertia, SubDt, W.DriveTorque,
					Arm * T0.Fx, Arm * T0.DFxDOmega, W.BrakeTorque + RollingTorque);
				W.Omega = Spin.Omega;
				W.bLocked = Spin.bLocked;

				const FDSTyreForces T1 = EvalTyre(Params, i, F, TyreLoads[i], W, W.Omega, SubDt, Next);
				W.PatchDeflectionX = Next.Zx;
				W.PatchDeflectionY = Next.Zy;
				SumFx[i] += T1.Fx;
				SumFy[i] += T1.Fy;
				SumMz[i] += T1.Mz;
				W.SlipRatio = T1.SlipRatio;
				W.SlipAngle = T1.SlipAngle;

				W.SpinAngle = std::fmod(W.SpinAngle + W.Omega * SubDt, TwoPi);
				if (W.SpinAngle < 0.0) { W.SpinAngle += TwoPi; }
			}
		}

		// 9. Sum forces at the contact points plus aero, and 10. write the accumulator.
		for (int i = 0; i < NumWheels; ++i)
		{
			FDSWheelState& W = State.Wheels[i];
			W.Fx = SumFx[i] / NumSubsteps;
			W.Fy = SumFy[i] / NumSubsteps;
			// Mz is recorded for steering feel (Phase 5) and force feedback (Phase 9); it is not applied to the chassis.
			W.Mz = SumMz[i] / NumSubsteps;
			if (!W.bContact) { continue; }
			const FWheelFrame& F = Frames[i];
			Out.AddForceAtPoint(W.ContactNormal * W.Fz + F.Forward * W.Fx + F.Right * W.Fy, W.ContactPoint);
		}
		Out.AddForceAtPoint(State.AeroForce, Chassis.CoGPosition);

		++State.StepIndex;
		State.SimTime += Dt;
	}
}
