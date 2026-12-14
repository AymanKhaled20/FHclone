#include "Sim/DSVehicleModel.h"

#include "Sim/DSUnits.h"
#include "Sim/Powertrain/DSPowertrain.h"
#include "Sim/Subsystems/DSPlaceholderDrive.h"
#include "Sim/Chassis/DSAero.h"
#include "Sim/Chassis/DSBrakes.h"
#include "Sim/Chassis/DSBrakeModulator.h"
#include "Sim/Aids/DSABS.h"
#include "Sim/Aids/DSTCS.h"
#include "Sim/Aids/DSEstimator.h"
#include "Sim/Chassis/DSSuspension.h"
#include "Sim/Subsystems/DSPlaceholderTyre.h"
#include "Sim/Subsystems/DSWheelIntegrator.h"
#include "Sim/Tyre/DSMagicFormula.h"
#include "Sim/Tyre/DSTyreThermal.h"
#include "Sim/Tyre/DSTyreTransient.h"
#include "Sim/Tyre/DSTyreWear.h"

#include <algorithm>
#include <cmath>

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

		bool UsesTyreThermal(const FDSVehicleParams& P) { return P.TyreModel == EDSTyreModel::MagicFormula; }

		// Deflection at which a flat tyre puts its rim on the road.
		FMetres RimDeflection(const FDSVehicleParams& P, int Wheel)
		{
			const FDSMagicFormulaParams& A = AxleTyre(P, Wheel);
			return std::max(A.UNLOADED_RADIUS - A.RIM_RADIUS - P.RunFlat.RimCushion, 0.01);
		}

		// The axle's tyre as this wheel has it now: inflated to its gas pressure, its friction scaled by temperature,
		// wear and rim contact, its vertical stiffness by the pressure (MF 6.1 PFZ1).
		struct FWheelTyre
		{
			FDSMagicFormulaParams MF;
			FDSTyreVerticalParams Vertical;
			double RollingScale = 1.0; // rolling resistance below the fit's PRESMIN
			double SurfaceRolling = 0.0; // rolling resistance coefficient the surface adds (gravel, grass, sand)
		};

		void MakeWheelTyre(const FDSVehicleParams& P, int Wheel, const FDSWheelState& W, FWheelTyre& T)
		{
			T.Vertical = P.TyreVertical;
			if (!UsesTyreThermal(P)) { return; }
			const FDSMagicFormulaParams& A = AxleTyre(P, Wheel);
			T.MF = A;
			const double Pressure = W.TyrePressure;
			T.MF.INFLPRES = std::max(Pressure, 1.0); // the MF holds it inside [PRESMIN, PRESMAX]
			T.MF.LMUX *= W.TyreGrip;
			T.MF.LMUY *= W.TyreGrip;
			// The data's vertical stiffness is at the set pressure.
			const double Dpi = (Pressure - A.NOMPRES) / A.NOMPRES;
			const double DpiSet = (A.INFLPRES - A.NOMPRES) / A.NOMPRES;
			T.Vertical.Stiffness *= std::max(1.0 + A.PFZ1 * Dpi, 0.05) / std::max(1.0 + A.PFZ1 * DpiSet, 0.05);
			T.Vertical.RimDeflection = RimDeflection(P, Wheel);
			T.Vertical.RimStiffness = P.RunFlat.RimStiffness;
			// My ~ (p / p0)^QSY8, carried on below the fit's range, where a deflating tyre's losses keep rising.
			if (Pressure < A.PRESMIN && A.PRESMIN > 0.0)
			{
				T.RollingScale = std::pow(std::max(Pressure, 0.1 * A.PRESMIN) / A.PRESMIN, A.QSY8);
			}
		}

		// The surface under the patch scales the tyre: friction (wet and aquaplaning included), slip stiffness on loose
		// ground and rolling resistance (Tyre/DSSurface.h).
		void ApplySurface(const FDSVehicleParams& P, const FDSSurface& Surface, FDSWheelState& W, double Speed, FWheelTyre& T)
		{
			FDSSurfaceTyre Tyre;
			Tyre.GaugePressure = W.TyrePressure;
			Tyre.TreadDepth = W.TreadDepth;
			Tyre.TreadWetFactor = TreadWetGrip(P.TyreWear, W.TreadDepth);
			Tyre.Speed = Speed;
			const FDSSurfaceGrip G = EvaluateSurfaceGrip(Surface, { W.Wetness, W.WaterDepth }, Tyre, P.Aquaplane);
			W.SurfaceGrip = G.MuY;
			W.RoadShare = G.RoadShare;
			T.MF.LMUX *= G.MuX;
			T.MF.LMUY *= G.MuY;
			T.MF.LKX *= G.SlipStiffness;
			T.MF.LKY *= G.SlipStiffness;
			T.SurfaceRolling = G.RollingResistance;
		}

		// The .tir data is a right-side tyre (TYRESIDE = RIGHT): its small offsets (PHY, PVY, QHZ...) pull it one way.
		// A left wheel runs the mirror image, so the car's two sides cancel as a real car's do.
		bool IsLeftWheel(int Wheel) { return Wheel == FL || Wheel == RL; }

		// Tyre forces at spin rate Omega. Next receives the transient state after Dt (unchanged without one).
		FDSTyreForces EvalTyre(const FDSVehicleParams& P, int Wheel, const FWheelTyre& Tyre, const FWheelFrame& F,
			const FDSTyreTransientLoad& Load, const FDSWheelState& W, FRadPerSec Omega, FSeconds Dt, FDSTyreTransientState& Next)
		{
			Next = { W.PatchDeflectionX, W.PatchDeflectionY };
			if (P.TyreModel != EDSTyreModel::MagicFormula)
			{
				return EvalPlaceholderTyre(P.Tyre, F.Vx, F.Vy, Omega, W.RollingRadius, W.Fz);
			}
			// Evaluate a left wheel in its mirrored frame: lateral inputs and outputs change sign.
			const double Side = IsLeftWheel(Wheel) ? -1.0 : 1.0;
			const double Vy = Side * F.Vy;
			FDSTyreForces Out;
			if (UsesTransientTyre(P, Wheel))
			{
				const FDSTyreTransientState Mirrored = { Next.Zx, Side * Next.Zy };
				const FDSTyreTransientResult R = EvalTransientTyre(Tyre.MF, P.TyreTransient, Load, Mirrored, F.Vx, Vy, Omega,
					W.RollingRadius, Dt, P.Tyre.LowSpeedBlend);
				Next = { R.Next.Zx, Side * R.Next.Zy };
				Out = R.Forces;
			}
			else
			{
				Out = EvalMagicFormulaTyre(Tyre.MF, F.Vx, Vy, Omega, W.RollingRadius, W.Fz, P.Tyre.LowSpeedBlend);
			}
			Out.Fy *= Side;
			Out.Mz *= Side;
			Out.SlipAngle *= Side;
			if (Out.RollingTorque < 0.0) { Out.RollingTorque = P.Tyre.RollingResistance * W.Fz * W.RollingRadius; }
			Out.RollingTorque = Out.RollingTorque * Tyre.RollingScale + Tyre.SurfaceRolling * W.Fz * W.RollingRadius;
			return Out;
		}
	}

	FDSVehicleModel::FDSVehicleModel(const FDSVehicleParams& InParams)
		: Params(InParams)
	{
		for (int a = 0; a < 2; ++a) { TyreGeometry[a] = MakeTyreGeometry(Params.TyreMF[a]); }
		// The wheel-speed sensors' calibration: each tyre's rolling radius under the car's static load.
		const double FrontX = Params.Wheels[FL].Hardpoint.X, RearX = Params.Wheels[RL].Hardpoint.X;
		const double FrontShare = FrontX > RearX ? Clamp((Params.Chassis.CoGOffset.X - RearX) / (FrontX - RearX), 0.0, 1.0) : 0.5;
		for (int i = 0; i < NumWheels; ++i)
		{
			const double Fz = 0.5 * Params.Chassis.Mass * Units::StandardGravity * (i < 2 ? FrontShare : 1.0 - FrontShare);
			const double Stiffness = std::max(Params.TyreVertical.Stiffness, 1.0);
			SensorRadius[i] = EffectiveRollingRadius(Params.TyreVertical, Params.Wheels[i].Radius, Fz / Stiffness);
		}
		Reset();
	}

	void FDSVehicleModel::Reset()
	{
		State = FDSVehicleState();
		bHasPrevVelocity = false;
		BrakeRequests.Clear();
		for (int i = 0; i < NumWheels; ++i)
		{
			ContactModels[i].Reset();
			PrevRoadInput[i] = 0.0;
			bHasRoadInput[i] = false;
		}
		if (Params.HasEngine()) { State.Powertrain = MakeRunningPowertrain(Params.Engine); }
		State.Fuel = MakeFuelState(Params.Fuel, Params.Fuel.TankLitres);
		State.FuelMassKg = FuelMassKg(Params.Fuel, State.Fuel);
		if (UsesTyreThermal(Params))
		{
			for (int i = 0; i < NumWheels; ++i)
			{
				FDSWheelState& W = State.Wheels[i];
				W.TyreThermal = MakeColdTyre(Params.TyreThermal, GetTyreGeometry(i), AxleTyre(Params, i).INFLPRES);
				W.TreadDepth = Params.TyreWear.NewTreadDepth;
				UpdateTyreDerived(i);
			}
		}
	}

	void FDSVehicleModel::ApplyFuelEdit(const FDSFuelEdit& Edit)
	{
		if (Edit.SetLitres >= 0.0) { State.Fuel.Litres = std::clamp(Edit.SetLitres, 0.0, Params.Fuel.TankLitres); }
		Refuel(Params.Fuel, State.Fuel, Edit.AddLitres);
		State.FuelMassKg = FuelMassKg(Params.Fuel, State.Fuel);
	}

	void FDSVehicleModel::ApplyDrivelineEdit(const FDSDrivelineParams& Driveline)
	{
		Params.Driveline = Driveline;
		// Left as it was, the wind-up would make the torque jump with the stiffness, or start from nothing after
		// rigid shafts. (Rigid shafts hold none.)
		for (int i = 0; i < NumWheels; ++i)
		{
			State.Driveline.ShaftTwist[i] = HasCompliantShafts(Driveline) ? State.Wheels[i].DriveTorque / Driveline.ShaftStiffness : 0.0;
		}
	}

	void FDSVehicleModel::ApplyTyreEdit(const FDSTyreEdit& Edit)
	{
		if (Edit.Wheel < 0 || Edit.Wheel >= NumWheels || !UsesTyreThermal(Params)) { return; }
		FDSWheelState& W = State.Wheels[Edit.Wheel];
		if (Edit.bSetDamage) { W.TyreDamage = Edit.Damage; }
		if (Edit.bSetThermal) { W.TyreThermal = Edit.Thermal; }
		if (Edit.TreadDepth >= 0.0) { W.TreadDepth = std::min(Edit.TreadDepth, Params.TyreWear.NewTreadDepth); }
		UpdateTyreDerived(Edit.Wheel);
	}

	void FDSVehicleModel::UpdateTyreDerived(int Wheel)
	{
		FDSWheelState& W = State.Wheels[Wheel];
		W.TyrePressure = TyreGaugePressure(GetTyreGeometry(Wheel), W.TyreThermal);
		const FMetres Rim = RimDeflection(Params, Wheel);
		const FMetres Deflection = W.bContact ? W.TyreDeflection : 0.0;
		W.bOnRim = Deflection > Rim;
		const double OnRim = SmoothStep(Rim - Params.RunFlat.RimBlend, Rim + Params.RunFlat.RimBlend, Deflection);
		W.TyreGrip = TyreTemperatureGrip(Params.TyreThermal, W.TyreThermal) * TreadDryGrip(Params.TyreWear, W.TreadDepth)
			* Lerp(1.0, Params.RunFlat.RimGrip, OnRim);
	}

	void FDSVehicleModel::Step(FSeconds Dt, const FDSVehicleInputs& Inputs, const IDSContactProvider& Contact, FDSForceAccumulator& Out)
	{
		Out.Reset();
		if (Dt <= 0.0) { return; }

		const FDSChassisState& Chassis = State.Chassis;
		State.Inputs = Inputs;
		// A teleport (the body far from where the last step's speed could take it) is not an acceleration: it would
		// kick the fuel's point mass and the starvation timers.
		if (bHasPrevVelocity && (Chassis.Position - PrevPosition).Length() > 1.0 + 2.0 * PrevVelocity.Length() * Dt) { bHasPrevVelocity = false; }
		State.ChassisAcceleration = bHasPrevVelocity ? (Chassis.LinearVelocity - PrevVelocity) / Dt : FVec3d();
		const bool bFreshStep = !bHasPrevVelocity; // the wheels' own speeds start from the body's
		PrevVelocity = Chassis.LinearVelocity;
		PrevPosition = Chassis.Position;
		bHasPrevVelocity = true;
		const FVec3d Up = Chassis.Rotation.Rotate({ 0.0, 0.0, 1.0 });
		const FVec3d BodyForward = Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 });

		// The aids' ECU samples its sensors: the wheels as the last step left them, the accelerometers' specific force.
		{
			const FVec3d BodyRight = Chassis.Rotation.Rotate({ 0.0, 1.0, 0.0 });
			const FVec3d SpecificForce = State.ChassisAcceleration + FVec3d{ 0.0, 0.0, Units::StandardGravity };
			FDSSensorReadings S;
			for (int i = 0; i < NumWheels; ++i)
			{
				S.WheelSpeed[i] = State.Wheels[i].Omega * SensorRadius[i];
				S.bDriven[i] = Params.Wheels[i].bDriven;
			}
			S.LongAccel = Dot(SpecificForce, BodyForward);
			S.LatAccel = Dot(SpecificForce, BodyRight);
			S.YawRate = Dot(Chassis.AngularVelocity, Up);
			S.Steer = Inputs.Steer;
			S.Brake = Inputs.Brake;
			S.Throttle = Inputs.Throttle;
			// ABS and traction control decide on each ECU sample and hold their channels and the engine's cap between
			// them. Brake intervention needs the hydraulic brakes; the engine cut needs an engine.
			const bool bHydraulic = HasHydraulicBrakes(Params.Brakes);
			if (StepEstimator(Params.Estimator, S, Dt, State.Estimate))
			{
				if (bHydraulic)
				{
					double Pressure[NumWheels];
					for (int i = 0; i < NumWheels; ++i) { Pressure[i] = State.Wheels[i].BrakePressure; }
					UpdateABS(Params.ABS, Params.Estimator, State.Estimate, Inputs.bABS, Inputs.Brake, Pressure,
						DemandedLinePressure(Params.Brakes, Inputs.Brake), State.ABS);
				}
				const double Track[2] = { std::abs(Params.Wheels[FR].Hardpoint.Y - Params.Wheels[FL].Hardpoint.Y),
					std::abs(Params.Wheels[RR].Hardpoint.Y - Params.Wheels[RL].Hardpoint.Y) };
				UpdateTCS(Params.TCS, Params.Estimator, State.Estimate, static_cast<EDSTCSMode>(std::min<int>(Inputs.TCSMode, 2)),
					S.bDriven, Track, Inputs.Brake, State.TCS);
				if (!bHydraulic) { for (double& Pr : State.TCS.EDLPressure) { Pr = 0.0; } }
			}
			RequestABS(State.ABS, BrakeRequests);
			RequestTCS(State.TCS, BrakeRequests);
		}

		// The tyres as their temperature, pressure and wear left them after the last step.
		FWheelTyre Tyres[NumWheels];
		for (int i = 0; i < NumWheels; ++i) { MakeWheelTyre(Params, i, State.Wheels[i], Tyres[i]); }

		// 2. Steering -> wheel steer angles.
		const double Steer = Clamp(Inputs.Steer, -1.0, 1.0) * Params.Steering.MaxWheelAngle;
		for (int i = 0; i < NumWheels; ++i)
		{
			State.Wheels[i].SteerAngle = Params.Wheels[i].bSteered ? Steer : 0.0;
		}

		// 3. Contact patch per wheel and 4. corner vertical solve -> tyre load. Each anti-roll bar pulls on a wheel
		// by the other wheel's last compression, so both sides see the same step.
		double LastCompression[NumWheels];
		for (int i = 0; i < NumWheels; ++i) { LastCompression[i] = State.Wheels[i].Compression; }
		double CornerNz[NumWheels];
		for (int i = 0; i < NumWheels; ++i)
		{
			const FDSWheelParams& WP = Params.Wheels[i];
			const FDSSuspensionParams& Susp = Params.Suspension[i / 2];
			FDSWheelState& W = State.Wheels[i];
			const FVec3d Mount = Chassis.BodyToWorld(WP.Hardpoint);
			const FVec3d Hub = Mount - Up * (Susp.RestLength - W.Compression);
			const FVec3d Heading = FQuatd::FromAxisAngle(Up, W.SteerAngle).Rotate(BodyForward);
			const FDSContactPatch Patch = ContactModels[i].Evaluate(Params.Contact, Contact, Hub, Up, Heading, WP.Radius, WP.Width, State.SimTime);
			const double Nz = Patch.bHasGround ? std::max(Dot(Patch.Normal, Up), 0.1) : 1.0;

			// Deflection the tyre would have at full extension: the road input to the corner.
			// The surface texture (gravel, cobbles, grass) on top of the mesh: the patch rides over it.
			const double Texture = Patch.bHasGround ? SurfaceRoughness(SurfaceAt(Patch.SurfaceId), Patch.Point.X, Patch.Point.Y) * Nz : 0.0;
			const double RoadInput = Patch.Deflection + Texture + W.Compression * Nz;
			const double RoadRate = Patch.bHasGround && bHasRoadInput[i] ? (RoadInput - PrevRoadInput[i]) / Dt : 0.0;
			PrevRoadInput[i] = RoadInput;
			bHasRoadInput[i] = Patch.bHasGround;

			FDSCornerVerticalInputs In;
			In.Compression = W.Compression;
			In.CompressionVelocity = W.CompressionVelocity;
			In.OtherCompression = LastCompression[i ^ 1];
			In.bHasGround = Patch.bHasGround;
			In.RoadInput = RoadInput;
			In.RoadRate = RoadRate;
			In.Nz = Nz;
			In.TyreDeflection = W.TyreDeflection;
			In.MountVelocity = Dot(Chassis.PointVelocity(Mount), Up);
			// After a teleport or on the first step the wheel takes the body's speed.
			In.HubVelocity = bFreshStep ? In.MountVelocity + W.CompressionVelocity : W.HubVelocity;
			In.Gravity = Units::StandardGravity * Up.Z;
			const FDSCornerVertical V = StepCornerVertical(Susp, Tyres[i].Vertical, In, Dt, NumSubsteps);
			CornerNz[i] = Nz;
			const FVec3d NewHub = Hub + Up * (V.Compression - W.Compression);
			W.CompressionVelocity = (V.Compression - W.Compression) / Dt;
			W.Compression = V.Compression;
			W.HubVelocity = V.HubVelocity;
			W.SuspensionForce = V.SuspensionForce;
			W.TyreDeflection = Patch.bHasGround ? V.TyreDeflection : 0.0;
			W.Fz = V.TyreLoad;
			W.bContact = V.TyreLoad > 0.0;
			W.ContactNormal = Patch.bHasGround ? Patch.Normal : Up;
			W.ContactPoint = NewHub - W.ContactNormal * LoadedRadius(WP.Radius, W.TyreDeflection);
			W.SurfaceId = Patch.SurfaceId;
			W.Wetness = Patch.bHasGround ? Patch.Wetness : 0.0;
			W.WaterDepth = Patch.bHasGround ? Patch.WaterDepth : 0.0;
			W.ContactRayHits = Patch.NumRayHits;
			W.bContactFallback = Patch.bSphereFallback;
			W.RollingRadius = EffectiveRollingRadius(Params.TyreVertical, WP.Radius, W.TyreDeflection);
		}

		// 5. Aero (still air until 6.2): drag against the velocity, lift per axle on the flow along the car, the
		// spoiler's stage from the forward speed.
		const FVec3d V = Chassis.LinearVelocity;
		const double ForwardSpeed = Dot(V, BodyForward);
		State.SpoilerStage = StepSpoilerStage(Params.Aero, State.SpoilerStage, ForwardSpeed);
		const FDSAeroForces Aero = EvalAero(Params.Aero, State.SpoilerStage, V.Length(), ForwardSpeed);
		State.AeroForce = V.Length() > 1e-6 ? V * (-Aero.Drag / V.Length()) : FVec3d();
		State.AeroLift[0] = Aero.Lift[0];
		State.AeroLift[1] = Aero.Lift[1];

		// 6. Powertrain torque -> driven wheels, through the output shaft, the differentials (one per driven axle,
		// and the centre one between them when both are driven) and the half-shafts (DSDriveline.h).
		const FDSDifferentialParams* Diffs = Params.Differential;
		const bool bAxleDriven[2] = { Params.IsAxleDriven(0), Params.IsAxleDriven(1) };
		const int NumDriven = 2 * ((bAxleDriven[0] ? 1 : 0) + (bAxleDriven[1] ? 1 : 0));
		// The shaft the gearbox drives (after the final drive). Rigid half-shafts tie its speed to the wheels';
		// compliant ones leave it a speed of its own, with the shafts wound up between the two.
		FDSDrivelineState& Shafts = State.Driveline;
		if (!HasCompliantShafts(Params.Driveline))
		{
			auto AxleSpeed = [&](int a) { return DifferentialInputSpeed(Diffs[a], State.Wheels[2 * a].Omega, State.Wheels[2 * a + 1].Omega); };
			if (bAxleDriven[0] && bAxleDriven[1]) { Shafts.Omega = DifferentialInputSpeed(Diffs[DiffCentre], AxleSpeed(0), AxleSpeed(1)); }
			else { Shafts.Omega = NumDriven > 0 ? AxleSpeed(bAxleDriven[0] ? 0 : 1) : 0.0; }
			for (FRadians& Twist : Shafts.ShaftTwist) { Twist = 0.0; }
		}
		// The engine and gearbox (DSPowertrain.h): the gearbox's decisions and the engine's torque for this step; the
		// clutches couple it to the driven wheels in the substeps. Cars without an engine use the placeholder drive.
		const bool bPowertrain = Params.HasEngine() && NumDriven > 0;
		const FDSPowertrainParamsRef PT = { &Params.Engine, &Params.Turbo, &Params.Gearbox };
		FDSPowertrainStep PTStep;
		double AxleTorque = 0.0;
		State.FuelFlow = 0.0;
		if (bPowertrain)
		{
			const FVec3d BodyRight = Chassis.Rotation.Rotate({ 0.0, 1.0, 0.0 });
			PTStep = BeginPowertrainStep(PT, State.Powertrain, Inputs, Shafts.Omega, Dot(Chassis.LinearVelocity, BodyForward),
				Dot(State.ChassisAcceleration, BodyRight), State.FuelSupply, Dt, State.TCS.TorqueLimit);
			State.FuelFlow = PTStep.Engine.FuelFlow;
		}
		else if (NumDriven > 0) { AxleTorque = EvalPlaceholderDriveTorque(Params.Drive, Inputs, Shafts.Omega); }
		// What turns with that shaft besides the crown wheel and differential: the gearbox's shafts through their gears.
		const double GearboxInertia = bPowertrain ? ReflectedGearboxInertia(PT, PTStep) : 0.0;

		// 7. Brake torque requests (Phase 7 aids will modulate these per wheel).
		FWheelFrame Frames[NumWheels];
		for (int i = 0; i < NumWheels; ++i)
		{
			const FDSWheelParams& WP = Params.Wheels[i];
			FDSWheelState& W = State.Wheels[i];
			W.DriveTorque = 0.0; // the substeps' driveline solve sets the driven wheels'
			if (HasHydraulicBrakes(Params.Brakes))
			{
				// The pedal sets the master cylinder's pressure and the modulator's channel the caliper's, the
				// winning aid's valves or the driver's open inlet; the caliper turns it into torque at the pads'
				// friction for the disc's temperature. The handbrake is apart.
				const EDSBrakeClient Client = BrakeRequests.Winner(i);
				const FDSBrakeRequest Request = BrakeRequests.Get(i, Client);
				W.BrakePressure = StepModulatorChannel(Params.Brakes, W.BrakePressure, DemandedLinePressure(Params.Brakes, Inputs.Brake), Request, Dt);
				W.BrakeClient = Client;
				W.BrakeValve = Request.Valve;
				W.BrakeTorque = CaliperTorque(Params.Brakes, i / 2, W.BrakePressure, W.DiscTemperature);
				if (WP.bHandbrake) { W.BrakeTorque += Clamp(Inputs.Handbrake, 0.0, 1.0) * Params.Brakes.HandbrakeTorque * 0.5; }
			}
			else { W.BrakeTorque = EvalPlaceholderBrakeTorque(Params.Brakes, WP, i < 2, Inputs); }
			BrakeRequests.Clear(i);
			// The park pawl locks the driven axle.
			if (PTStep.bParkLock && bAxleDriven[i / 2]) { W.BrakeTorque += Params.Gearbox.ParkLockTorque / NumDriven; }

			const FVec3d Heading = FQuatd::FromAxisAngle(Up, W.SteerAngle).Rotate(BodyForward);
			FWheelFrame& F = Frames[i];
			F.Forward = (Heading - W.ContactNormal * Dot(Heading, W.ContactNormal)).Normalized();
			F.Right = Cross(W.ContactNormal, F.Forward);
			const FVec3d Vp = Chassis.PointVelocity(W.ContactPoint);
			F.Vx = Dot(Vp, F.Forward);
			F.Vy = Dot(Vp, F.Right);
			if (UsesTyreThermal(Params)) { ApplySurface(Params, SurfaceAt(W.SurfaceId), W, std::abs(F.Vx), Tyres[i]); }
		}

		// 8. Substeps: tyre slip -> tyre forces -> implicit wheel spin. Forces are averaged over the step.
		const double SubDt = Dt / NumSubsteps;
		FDSTyreTransientLoad TyreLoads[NumWheels];
		for (int i = 0; i < NumWheels; ++i)
		{
			if (UsesTransientTyre(Params, i)) { TyreLoads[i] = MakeTransientLoad(Tyres[i].MF, Params.TyreTransient, State.Wheels[i].Fz); }
		}
		double SumFx[NumWheels] = {};
		double SumFy[NumWheels] = {};
		double SumMz[NumWheels] = {};
		double SumSlipPower[NumWheels] = {};
		double SumRollingPower[NumWheels] = {};
		FDSDrivelineResult Driveline;
		for (int Sub = 0; Sub < NumSubsteps; ++Sub)
		{
			// Tyre torques at the substep's start, then the wheels' spin for a drive torque.
			FDSTyreForces T0[NumWheels];
			double Arm[NumWheels];
			double Resist[NumWheels];
			for (int i = 0; i < NumWheels; ++i)
			{
				FDSWheelState& W = State.Wheels[i];
				FDSTyreTransientState Next;
				Arm[i] = LoadedRadius(Params.Wheels[i].Radius, W.TyreDeflection);
				T0[i] = EvalTyre(Params, i, Tyres[i], Frames[i], TyreLoads[i], W, W.Omega, SubDt, Next);
				Resist[i] = W.BrakeTorque + (T0[i].RollingTorque >= 0.0 ? T0[i].RollingTorque : Params.Tyre.RollingResistance * W.Fz * Arm[i]);
			}
			auto Spin = [&](int i, FNewtonMetres Drive)
			{
				return IntegrateWheelSpin(State.Wheels[i].Omega, Params.Wheels[i].Inertia, SubDt, Drive, Arm[i] * T0[i].Fx, Arm[i] * T0[i].DFxDOmega, Resist[i]);
			};
			// The differentials and half-shafts against the wheels, tyres and brakes included (DSDriveline.h). The
			// clutches see them, with the output shaft's inertia in front, as one response to the gearbox's torque.
			const FRadPerSec OutputBefore = Shafts.Omega;
			Driveline = FDSDrivelineResult();
			if (bPowertrain)
			{
				Driveline = StepDriveline(Params.Driveline, Diffs, bAxleDriven, GearboxInertia, Shafts, SubDt, Spin, [&](const FDSAxleResponse& Output)
				{
					AxleTorque = SolvePowertrainSubstep(PT, PTStep, State.Powertrain, OutputBefore, Output, SubDt);
					return AxleTorque;
				});
			}
			else if (NumDriven > 0) { Driveline = StepDrivelineAtTorque(Params.Driveline, Diffs, bAxleDriven, Shafts, SubDt, Spin, AxleTorque); }
			for (int i = 0; i < NumWheels; ++i)
			{
				FDSWheelState& W = State.Wheels[i];
				const bool bDriven = bAxleDriven[i / 2];
				if (bDriven) { W.DriveTorque = Driveline.Wheel[i]; }
				const FDSWheelSpinResult Result = bDriven ? Driveline.Result[i] : Spin(i, 0.0);
				W.Omega = Result.Omega;
				W.bLocked = Result.bLocked;
			}
			if (bPowertrain) { FinishPowertrainSubstep(PT, PTStep, State.Powertrain, OutputBefore, Shafts.Omega, SubDt); }

			for (int i = 0; i < NumWheels; ++i)
			{
				FDSWheelState& W = State.Wheels[i];
				const FWheelFrame& F = Frames[i];
				FDSTyreTransientState Next;
				const FDSTyreForces T1 = EvalTyre(Params, i, Tyres[i], F, TyreLoads[i], W, W.Omega, SubDt, Next);
				W.PatchDeflectionX = Next.Zx;
				W.PatchDeflectionY = Next.Zy;
				SumFx[i] += T1.Fx;
				SumFy[i] += T1.Fy;
				SumMz[i] += T1.Mz;
				SumSlipPower[i] += std::abs(T1.Fx * (F.Vx - W.Omega * W.RollingRadius)) + std::abs(T1.Fy * F.Vy);
				SumRollingPower[i] += std::max(T1.RollingTorque, 0.0) * std::abs(W.Omega);
				W.SlipRatio = T1.SlipRatio;
				W.SlipAngle = T1.SlipAngle;

				W.SpinAngle = std::fmod(W.SpinAngle + W.Omega * SubDt, TwoPi);
				if (W.SpinAngle < 0.0) { W.SpinAngle += TwoPi; }
			}
		}

		if (bPowertrain) { EndPowertrainStep(PT, PTStep, State.Powertrain, Dt); }
		for (int d = 0; d < NumDifferentials; ++d)
		{
			State.DiffLockTorque[d] = Driveline.Lock[d];
			State.bDiffLocked[d] = Driveline.bLocked[d];
		}

		// 9. Sum forces at the contact points plus aero, and 10. write the accumulator.
		for (int i = 0; i < NumWheels; ++i)
		{
			FDSWheelState& W = State.Wheels[i];
			W.Fx = SumFx[i] / NumSubsteps;
			W.Fy = SumFy[i] / NumSubsteps;
			// Mz is recorded for steering feel (Phase 5) and force feedback (Phase 9); it is not applied to the chassis.
			W.Mz = SumMz[i] / NumSubsteps;
			// Along the suspension axis the body takes the suspension's push, plus the wheel's weight, which the
			// chassis mass carries (it includes the wheels); across the axis the links pass on the tyre's load. With
			// a massless wheel in contact the axis part is the tyre load's, and the sum is the tyre's normal force.
			const double WheelWeight = Params.Suspension[i / 2].UnsprungMass * Units::StandardGravity * Up.Z;
			if (!W.bContact)
			{
				if (WheelWeight != 0.0) { Out.AddForceAtPoint(Up * (W.SuspensionForce + WheelWeight), W.ContactPoint); }
				continue;
			}
			const FWheelFrame& F = Frames[i];
			const FVec3d Normal = W.ContactNormal * W.Fz + Up * (W.SuspensionForce + WheelWeight - CornerNz[i] * W.Fz);
			Out.AddForceAtPoint(Normal + F.Forward * W.Fx + F.Right * W.Fy, W.ContactPoint);
		}
		Out.AddForceAtPoint(State.AeroForce, Chassis.CoGPosition + Up * Params.Aero.CentreHeight);
		for (int a = 0; a < 2; ++a)
		{
			if (State.AeroLift[a] == 0.0) { continue; }
			const FVec3d AxleCentre = Chassis.BodyToWorld((Params.Wheels[2 * a].Hardpoint + Params.Wheels[2 * a + 1].Hardpoint) * 0.5);
			Out.AddForceAtPoint(Up * State.AeroLift[a], AxleCentre);
		}

		// Fuel: drain the tank, find the next step's supply, and carry the fuel the chassis mass leaves out at the
		// tank. A point mass m on the body needs m (a_point - g) to move with it, so it pushes back on the body with
		// m (g - a_point); a_point is the CoG's acceleration plus the centripetal term (angular acceleration ignored).
		{
			const FVec3d WorldUp = { 0.0, 0.0, 1.0 };
			const FVec3d Accel = State.ChassisAcceleration;
			const FVec3d Horizontal = Accel - WorldUp * Dot(Accel, WorldUp);
			const FVec3d Ground = Chassis.LinearVelocity - WorldUp * Dot(Chassis.LinearVelocity, WorldUp);
			State.FuelSupply = StepFuel(Params.Fuel, State.Fuel, State.FuelFlow, Horizontal.Length(), Ground.Length() * Dt, Dt, State.StepIndex);
			State.FuelMassKg = FuelMassKg(Params.Fuel, State.Fuel);
			const double M = FuelPointMass(Params.Fuel, State.Fuel);
			const FVec3d R = Chassis.Rotation.Rotate(Params.Fuel.TankPosition - Params.Chassis.CoGOffset);
			const FVec3d& Omega = Chassis.AngularVelocity;
			const FVec3d ATank = Accel + Cross(Omega, Cross(Omega, R));
			Out.AddForceAtPoint((WorldUp * -Units::StandardGravity - ATank) * M, Chassis.CoGPosition + R);
		}

		// 11. The discs heat by the brakes' friction power (the pads against the spinning disc; none on a locked
		// wheel, whose energy goes into the tyre) and cool in the air; then the tyres' temperatures, pressure and
		// wear from this step's work, for the next step's grip.
		if (HasHydraulicBrakes(Params.Brakes))
		{
			const double Speed = Chassis.LinearVelocity.Length();
			for (int i = 0; i < NumWheels; ++i)
			{
				FDSWheelState& W = State.Wheels[i];
				const double Caliper = CaliperTorque(Params.Brakes, i / 2, W.BrakePressure, W.DiscTemperature);
				W.DiscTemperature = StepDiscTemperature(Params.Brakes, i / 2, W.DiscTemperature, Caliper * std::abs(W.Omega), Speed,
					Params.TyreThermal.AirTemperature, Dt);
			}
		}
		if (UsesTyreThermal(Params))
		{
			for (int i = 0; i < NumWheels; ++i)
			{
				FDSWheelState& W = State.Wheels[i];
				W.SlipPower = SumSlipPower[i] / NumSubsteps;
				FDSTyreThermalInput In;
				In.SlipPower = W.SlipPower;
				In.RollingPower = SumRollingPower[i] / NumSubsteps;
				In.Speed = std::hypot(Frames[i].Vx, Frames[i].Vy);
				In.Fz = W.bContact ? W.Fz : 0.0;
				In.LeakArea = W.TyreDamage.LeakArea;
				In.Wetness = W.Wetness;
				if (Params.TyreThermal.bSimulateHeat)
				{
					W.TyreThermal = StepTyreThermal(Params.TyreThermal, GetTyreGeometry(i), AxleTyre(Params, i), W.TyreThermal, In, Dt);
				}
				W.TreadDepth = StepTreadWear(Params.TyreWear, W.TreadDepth, W.SlipPower, Dt);
				UpdateTyreDerived(i);
			}
		}

		++State.StepIndex;
		State.SimTime += Dt;
	}
}
