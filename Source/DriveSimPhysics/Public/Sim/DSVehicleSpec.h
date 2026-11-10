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
		std::string TyreTirFront, TyreTirRear;  // .tir file text; both set selects the Magic Formula tyre
	};

	// Fraction of the static weight on the front axle implied by the CoG position.
	DRIVESIMPHYSICS_API double FrontAxleShare(const FDSVehicleParams& P);

	// Placeholder suspension at static sag: height of the ground below the body origin (negative, body frame).
	DRIVESIMPHYSICS_API double StaticGroundZ(const FDSVehicleParams& P);

	// Real geometry, mass and resistances from the spec; everything the spec does not cover keeps the
	// box-car placeholder values (suspension, brakes) until its own phase replaces it. With .tir text for both
	// axles the tyres are Magic Formula; otherwise the placeholder linear tyre.
	DRIVESIMPHYSICS_API FDSVehicleParams MakeVehicleParams(const FDSVehicleSpec& Spec);

	// Empty when the parameters are physically consistent; otherwise one message per problem.
	DRIVESIMPHYSICS_API std::vector<std::string> CheckVehicleParams(const FDSVehicleParams& P);
}
