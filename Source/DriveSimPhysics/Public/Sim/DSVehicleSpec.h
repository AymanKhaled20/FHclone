#pragma once

// Bridge from cited reference data to the sim's parameters.
// FDSVehicleSpec holds the SI values derived from Data/Vehicles/<car>.json (see Tools/Analysis/validate_vehicle.py,
// sim_params()); MakeVehicleParams() turns them into FDSVehicleParams on top of the placeholder subsystems.
// CheckVehicleParams() is the sanity gate every parameter set passes before the sim uses it.

#include "Sim/DSVehicleParams.h"

#include <string>
#include <vector>

namespace DS
{
	struct FDSVehicleSpec
	{
		FKilograms Mass = 0.0;
		FVec3d InertiaDiag;                       // kg*m^2 about the CoG (roll, pitch, yaw)
		FMetres Wheelbase = 0.0;
		FMetres TrackFront = 0.0;
		FMetres TrackRear = 0.0;
		FMetres CoGX = 0.0;                       // from mid-wheelbase, +forward
		FMetres CoGHeight = 0.0;                  // above the ground at static ride height
		FMetres TyreRadiusFront = 0.0, TyreRadiusRear = 0.0;
		FMetres TyreWidthFront = 0.0, TyreWidthRear = 0.0;
		FNewtonMetres MaxWheelTorque = 0.0;       // driven axle, placeholder drive
		double MaxWheelPower = 0.0;               // W at the wheels
		FRadians MaxSteerAngle = 0.0;
		double DragArea = 0.0;                    // Cd*A, m^2
		double RollingResistance = 0.0;           // Crr
		double FuelTankLitres = 0.0;
		std::vector<double> EngineCurveRpm, EngineCurveNm; // full-load brake torque
		double EngineDisplacement = 0.0;          // m^3
		double EngineMaxRpm = 0.0;
		std::vector<double> BoostCurveRpm, BoostCurveBar; // steady full-load boost, gauge; empty: naturally aspirated
		std::vector<double> GearRatios;
		double ReverseRatio = 0.0;
		double FinalDrive = 0.0;
		double DrivelineEfficiency = 0.0;
		// The driven axle's differential (DSDifferential.h, MakeDifferentialParams): its type, and for the
		// limited-slip ones the preload and the locking values driving and on the overrun.
		std::string DifferentialType;
		FNewtonMetres DifferentialPreload = 0.0;
		double DifferentialLockPower = 0.0;
		double DifferentialLockCoast = 0.0;
		// Each half-shaft with its joints (DSDriveline.h): N*m/rad and N*m*s/rad. No stiffness: rigid shafts.
		double HalfShaftStiffness = 0.0;
		double HalfShaftDamping = 0.0;
		// Suspension per axle, front then rear (Sim/Chassis/DSSuspension.h), rates at the wheel. A zero wheel rate
		// keeps the box car's. The fast damping rates are the slow ones times DamperHighSpeedRatio; the bump stop
		// is progressive, its rate doubling BumpStopProgression into it.
		double WheelRate[2] = { 0.0, 0.0 };       // N/m
		FKilograms UnsprungMass[2] = { 0.0, 0.0 }; // per corner
		double DamperBump[2] = { 0.0, 0.0 };      // N*s/m below the knee
		double DamperRebound[2] = { 0.0, 0.0 };
		double DamperHighSpeedRatio = 1.0;
		double DamperKnee = 0.1;                  // m/s
		FMetres BumpStopGap[2] = { 0.0, 0.0 };    // from full extension
		double BumpStopRate = 0.0;                // N/m
		FMetres BumpStopProgression = 0.0;        // m; 0: a linear stop
		double AntiRollRate[2] = { 0.0, 0.0 };    // N/m at each wheel
		// Hydraulic brakes per axle (Sim/Chassis/DSBrakes.h). No piston area keeps the placeholder brakes.
		double BrakePistonArea[2] = { 0.0, 0.0 }; // m^2, one side of the caliper
		FMetres BrakeRadius[2] = { 0.0, 0.0 };    // effective
		FKilograms BrakeDiscMass[2] = { 0.0, 0.0 };
		double BrakeCoolingArea = 0.0;            // m^2 per disc
		double BrakePadMu = 0.0;
		double BrakeMaxPressure = 0.0;            // Pa at full pedal
		// Aero (Sim/Chassis/DSAero.h): no lift area keeps drag alone at the CoG.
		double LiftArea[2] = { 0.0, 0.0 };        // Cl*A per axle, m^2, + up
		FMetres AeroCentreHeight = 0.0;           // the drag's height above the CoG
		double SpoilerSpeed[2] = { 0.0, 0.0 };    // m/s: eco, performance; 0: no active spoiler
		double SpoilerLiftAreaRear[2] = { 0.0, 0.0 }; // change of rear Cl*A in eco, performance
		double SpoilerDragArea[2] = { 0.0, 0.0 };     // change of Cd*A in eco, performance
		std::string TyreTirFront, TyreTirRear;  // .tir file text; both set selects the Magic Formula tyre
	};

	// Fraction of the static weight on the front axle implied by the CoG position.
	DRIVESIMPHYSICS_API double FrontAxleShare(const FDSVehicleParams& P);

	// The suspension at static sag: height of the ground below the body origin (negative, body frame).
	DRIVESIMPHYSICS_API double StaticGroundZ(const FDSVehicleParams& P);

	// Real geometry, mass and resistances from the spec; everything the spec does not cover keeps the
	// box-car placeholder values (brakes, and the suspension when the spec has none) until its own phase replaces it. With .tir text for both
	// axles the tyres are Magic Formula; otherwise the placeholder linear tyre.
	DRIVESIMPHYSICS_API FDSVehicleParams MakeVehicleParams(const FDSVehicleSpec& Spec);

	// Empty when the parameters are physically consistent; otherwise one message per problem.
	DRIVESIMPHYSICS_API std::vector<std::string> CheckVehicleParams(const FDSVehicleParams& P);
}
