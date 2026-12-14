#pragma once

// Dynamic state of a vehicle. The chassis part is read from Chaos at the start of every step;
// everything else is owned and integrated by FDSVehicleModel. Pure C++.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleInputs.h"
#include "Sim/DSVehicleParams.h"
#include "Sim/Aids/DSABS.h"
#include "Sim/Aids/DSTCS.h"
#include "Sim/Chassis/DSBrakeModulator.h"
#include "Sim/Powertrain/DSPowertrain.h"

#include <cstdint>

namespace DS
{
	struct FDSChassisState
	{
		FVec3d Position;        // body origin, world, m
		FQuatd Rotation;
		FVec3d CoGPosition;     // world, m
		FVec3d LinearVelocity;  // world, m/s (of the CoG)
		FVec3d AngularVelocity; // world, rad/s

		FVec3d BodyToWorld(const FVec3d& Local) const { return Position + Rotation.Rotate(Local); }
		FVec3d PointVelocity(const FVec3d& WorldPoint) const
		{
			return LinearVelocity + Cross(AngularVelocity, WorldPoint - CoGPosition);
		}
	};

	struct FDSWheelState
	{
		FRadPerSec Omega = 0.0;     // spin rate, + rolls forward
		FRadians SpinAngle = 0.0;   // visual only, wrapped to [0, 2pi)
		FRadians SteerAngle = 0.0;
		bool bLocked = false;       // brake friction clamped spin to zero this step

		bool bContact = false;
		FVec3d ContactPoint;
		FVec3d ContactNormal = { 0.0, 0.0, 1.0 };
		int SurfaceId = 0;          // index into the surface table (Tyre/DSSurface.h)
		double Wetness = 0.0;       // at the patch: 0 dry to 1 soaked
		FMetres WaterDepth = 0.0;   // standing water at the patch
		double SurfaceGrip = 1.0;   // the surface's lateral friction multiplier this step, wet and aquaplaning included
		double RoadShare = 1.0;     // share of the load the road carries: below 1 the tyre is aquaplaning

		FMetres Compression = 0.0;  // 0 = full extension
		double CompressionVelocity = 0.0;
		double HubVelocity = 0.0;     // the wheel along the suspension axis, world frame (Sim/Chassis/DSSuspension.h)
		FNewtons SuspensionForce = 0.0; // spring, bump stop, damper and anti-roll bar, pushing the wheel from the body
		FMetres TyreDeflection = 0.0; // radial, along the contact normal; < 0 is a gap under the tyre
		FMetres RollingRadius = 0.0;  // effective rolling radius this step
		int ContactRayHits = 0;
		bool bContactFallback = false; // the sphere sweep found the ground instead of the ray grid
		FNewtons Fz = 0.0;
		FNewtons Fx = 0.0;          // along the wheel heading, in the road plane
		FNewtons Fy = 0.0;          // to the wheel's right, in the road plane
		double SlipRatio = 0.0;
		FRadians SlipAngle = 0.0;
		FNewtonMetres Mz = 0.0;    // tyre aligning moment about the contact normal, + turns the wheel right
		FMetres PatchDeflectionX = 0.0; // transient tyre state (DSTyreTransient.h): contact patch vs rim, forward
		FMetres PatchDeflectionY = 0.0; // and to the right
		FDSTyreThermalState TyreThermal; // temperatures and gas (DSTyreThermal.h); Magic Formula tyres only
		double TyrePressure = 0.0;      // gauge, Pa
		FMetres TreadDepth = 0.0;
		double TyreGrip = 1.0;          // friction multiplier this step: temperature x wear x rim
		double SlipPower = 0.0;         // W, frictional power in the patch
		bool bOnRim = false;            // flat tyre bottomed out: the rim is on the road
		FDSTyreDamage TyreDamage;
		FNewtonMetres DriveTorque = 0.0;
		FNewtonMetres BrakeTorque = 0.0;
		double BrakePressure = 0.0;              // line pressure at the caliper, Pa (Sim/Chassis/DSBrakes.h)
		double DiscTemperature = 273.15 + 20.0;  // K
		EDSBrakeClient BrakeClient = EDSBrakeClient::Driver; // who held the modulator's channel this step
		EDSBrakeValve BrakeValve = EDSBrakeValve::Apply;
	};

	struct FDSVehicleState
	{
		std::int64_t StepIndex = 0;
		FSeconds SimTime = 0.0;
		FDSChassisState Chassis;
		FVec3d ChassisAcceleration; // world, m/s^2, CoG velocity change over the previous step
		FDSWheelState Wheels[NumWheels];
		FDSVehicleInputs Inputs;    // the inputs this step used
		FVec3d AeroForce;           // drag, world, at the centre of pressure
		FNewtons AeroLift[2] = {};  // per axle, + up (Sim/Chassis/DSAero.h)
		int SpoilerStage = 0;       // 0 retracted, 1 eco, 2 performance
		double FuelMassKg = 0.0;
		FDSFuelState Fuel;
		FDSFuelSupply FuelSupply;   // what the tank gives the engine next step
		double FuelFlow = 0.0;      // kg/s drawn this step
		FDSPowertrainState Powertrain; // engine, turbo, clutches and gearbox
		// Each differential's last substep (EDifferential): the torque difference its lock adds, + towards the right
		// wheel (the rear axle for the centre one), and whether it held its outputs at one speed.
		FNewtonMetres DiffLockTorque[NumDifferentials] = {};
		bool bDiffLocked[NumDifferentials] = {};
		FDSDrivelineState Driveline;   // the output shaft's speed and the half-shafts' wind-up
		FDSEstimate Estimate;          // what the aids' ECU believes (Aids/DSEstimator.h)
		FDSABSState ABS;
		FDSTCSState TCS;
	};
}
