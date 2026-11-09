#pragma once

// Static definition of a vehicle: plain data, SI units, no behaviour.
// Body frame follows Unreal: +X forward, +Y right, +Z up, origin at the chassis body origin.
// Phase 2 defaults describe a box-shaped stand-in for the 911 (992) Carrera; Phase 2.3 fills
// the real, cited values from Data/Vehicles/*.json.

#include "Sim/DSMath.h"
#include "Sim/Powertrain/DSDifferential.h"
#include "Sim/Powertrain/DSEngine.h"
#include "Sim/Powertrain/DSGearbox.h"
#include "Sim/Powertrain/DSTurbo.h"
#include "Sim/Powertrain/DSFuel.h"
#include "Sim/Tyre/DSContactModel.h"
#include "Sim/Tyre/DSSurface.h"
#include "Sim/Tyre/DSTyreParams.h"
#include "Sim/Tyre/DSTyreThermal.h"
#include "Sim/Tyre/DSTyreTransient.h"
#include "Sim/Tyre/DSTyreWear.h"
#include "Sim/Tyre/DSTyreVertical.h"

#include <string>

namespace DS
{
	inline constexpr int NumWheels = 4;
	enum EWheel : int { FL = 0, FR = 1, RL = 2, RR = 3 };
	// The axle differentials share their axle's index (wheels 2a and 2a + 1); the centre one joins two driven axles.
	enum EDifferential : int { DiffFront = 0, DiffRear = 1, DiffCentre = 2, NumDifferentials = 3 };

	struct FDSChassisParams
	{
		FKilograms Mass = 1505.0;
		FVec3d InertiaDiag = { 520.0, 2350.0, 2600.0 }; // kg*m^2 about the CoG (roll, pitch, yaw)
		FVec3d CoGOffset = { -0.15, 0.0, -0.10 };       // CoG relative to the body origin
		FVec3d CollisionHalfExtent = { 2.25, 0.925, 0.45 };
	};

	struct FDSWheelParams
	{
		FVec3d Hardpoint;              // suspension top mount, body frame
		FMetres Radius = 0.33;
		FMetres Width = 0.25;
		double Inertia = 1.2;          // kg*m^2, wheel + tyre + disc
		bool bSteered = false;
		bool bDriven = false;
		bool bHandbrake = false;
		double BrakeShare = 0.5;       // fraction of the axle's brake torque this wheel gets
	};

	// Linear tyre: the debug model, and the box car's. LowSpeedBlend also holds the Magic Formula's slip denominators.
	struct FDSTyreParams
	{
		double LongStiffness = 1.0e5;  // N per unit slip ratio
		double LatStiffness = 1.0e5;   // N per rad of slip angle
		double Mu = 1.0;
		double RollingResistance = 0.012; // Crr (placeholder model only: the Magic Formula has its own My)
		double LowSpeedBlend = 2.0;    // m/s: slip denominators never drop below this
	};

	// Placeholder linear spring-damper (replaced in Phase 5).
	struct FDSSuspensionParams
	{
		double SpringRate = 35000.0;   // N/m
		double Damping = 3000.0;       // N*s/m
		FMetres RestLength = 0.25;     // hardpoint to wheel centre at full extension
		FMetres MaxCompression = 0.20;
		double BumpStopRate = 400000.0; // N/m beyond MaxCompression
	};

	// Placeholder drive for cars without an engine: constant torque, power-limited.
	struct FDSDriveParams
	{
		FNewtonMetres MaxWheelTorque = 2400.0; // total at the driven axle
		double MaxPower = 283000.0;            // W at the wheels
		double ReverseTorqueScale = 0.4;
	};

	struct FDSBrakeParams
	{
		FNewtonMetres MaxTorqueFront = 4200.0; // per axle
		FNewtonMetres MaxTorqueRear = 2300.0;
		FNewtonMetres HandbrakeTorque = 8000.0; // both rear wheels: ~2x what a rear tyre can react, so a pull locks them
	};

	struct FDSSteeringParams
	{
		FRadians MaxWheelAngle = 0.61; // ~35 deg at full lock
	};

	struct FDSAeroParams
	{
		double DragArea = 0.62;     // Cd*A, m^2
		double AirDensity = 1.225;  // kg/m^3
	};

	enum class EDSTyreModel : int { Placeholder, MagicFormula };

	struct FDSVehicleParams
	{
		FDSChassisParams Chassis;
		FDSWheelParams Wheels[NumWheels];
		FDSTyreParams Tyre;
		EDSTyreModel TyreModel = EDSTyreModel::Placeholder;
		FDSMagicFormulaParams TyreMF[2];  // front, rear axle
		FDSTyreTransientParams TyreTransient; // relaxation and low-speed model, when the .tir has carcass stiffness
		FDSTyreThermalParams TyreThermal; // temperature and pressure (Magic Formula tyres only)
		FDSTyreWearParams TyreWear;
		FDSRunFlatParams RunFlat;
		FDSAquaplaneParams Aquaplane;
		std::string TyreError;            // why the .tir text did not load; CheckVehicleParams reports it
		FDSTyreVerticalParams TyreVertical;
		FDSContactParams Contact;
		FDSSuspensionParams Suspension;
		FDSDriveParams Drive;
		FDSBrakeParams Brakes;
		FDSSteeringParams Steering;
		FDSAeroParams Aero;
		FDSFuelParams Fuel;
		// The engine, turbo and gearbox (empty curve: none, and the placeholder drive pushes the car).
		FDSEngineParams Engine;
		FDSTurboParams Turbo;          // empty boost curve: naturally aspirated
		FDSGearboxParams Gearbox;
		// Front axle, rear axle, centre (DSDifferential.h). The centre one only matters with both axles driven; its
		// output A is the front axle.
		FDSDifferentialParams Differential[NumDifferentials];
		std::string DifferentialError;    // a differential type the data named but the sim does not know
		// Drive reaches an axle's wheels through its differential, so both get it. (CheckVehicleParams reports an
		// axle with only one wheel marked.)
		bool IsAxleDriven(int Axle) const { return Wheels[2 * Axle].bDriven || Wheels[2 * Axle + 1].bDriven; }
		// The axle differential a single readout or command means: the rear one on a car that drives its rear wheels.
		int MainDifferential() const { return IsAxleDriven(DiffRear) ? DiffRear : DiffFront; }
		bool HasEngine() const { return !Engine.CurveSpeed.empty() && !Gearbox.GearRatios.empty(); }

		// Box-car stand-in: 2.45 m wheelbase, 1.59/1.56 m track, rear drive.
		static FDSVehicleParams MakeBoxCar()
		{
			FDSVehicleParams P;
			const double HalfWb = 1.225, HalfTrackF = 0.795, HalfTrackR = 0.78, Z = -0.20;
			P.Wheels[FL].Hardpoint = { HalfWb, -HalfTrackF, Z };
			P.Wheels[FR].Hardpoint = { HalfWb, HalfTrackF, Z };
			P.Wheels[RL].Hardpoint = { -HalfWb, -HalfTrackR, Z };
			P.Wheels[RR].Hardpoint = { -HalfWb, HalfTrackR, Z };
			for (int i = 0; i < NumWheels; ++i)
			{
				const bool bFront = i < 2;
				P.Wheels[i].bSteered = bFront;
				P.Wheels[i].bDriven = !bFront;
				P.Wheels[i].bHandbrake = !bFront;
				P.Wheels[i].Radius = bFront ? 0.334 : 0.352;
				P.Wheels[i].Width = bFront ? 0.245 : 0.305;
			}
			return P;
		}
	};
}
