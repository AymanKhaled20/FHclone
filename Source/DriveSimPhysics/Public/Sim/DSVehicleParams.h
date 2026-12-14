#pragma once

// Static definition of a vehicle: plain data, SI units, no behaviour.
// Body frame follows Unreal: +X forward, +Y right, +Z up, origin at the chassis body origin.
// Phase 2 defaults describe a box-shaped stand-in for the 911 (992) Carrera; Phase 2.3 fills
// the real, cited values from Data/Vehicles/*.json.

#include "Sim/DSMath.h"
#include "Sim/DSVehicleLayout.h"
#include "Sim/Aids/DSABSParams.h"
#include "Sim/Aids/DSTCSParams.h"
#include "Sim/Aids/DSEstimator.h"
#include "Sim/Powertrain/DSDifferential.h"
#include "Sim/Powertrain/DSDriveline.h"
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

#include <vector>

#include <string>

namespace DS
{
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

	// One axle's suspension (Sim/Chassis/DSSuspension.h). Rates are at the wheel: a spring's own rate times its
	// motion ratio squared. The defaults are the box car's: linear, one damping rate, no bar, a massless wheel.
	struct FDSSuspensionParams
	{
		double SpringRate = 35000.0;    // N/m, the wheel rate
		double BumpSlow = 3000.0;       // N*s/m compressing below the knee
		double BumpFast = 3000.0;       // N*s/m of the speed above it
		double ReboundSlow = 3000.0;    // N*s/m extending below the knee
		double ReboundFast = 3000.0;
		double DamperKnee = 0.1;        // m/s
		FMetres RestLength = 0.25;      // hardpoint to wheel centre at full extension
		FMetres MaxCompression = 0.20;  // the bump stop's gap, from full extension
		double BumpStopRate = 400000.0; // N/m beyond the gap
		double BumpStopCubic = 0.0;     // N/m^3: a progressive stop, F = rate * x + cubic * x^3
		double AntiRollRate = 0.0;      // N/m at each wheel: F = rate * (this wheel's compression - the other's)
		FKilograms UnsprungMass = 0.0;  // per corner: wheel, tyre, hub, brake and half the links; 0 is a massless wheel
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
		// The placeholder's pedal-proportional torque, for cars without caliper data (the box car).
		FNewtonMetres MaxTorqueFront = 4200.0; // per axle
		FNewtonMetres MaxTorqueRear = 2300.0;
		FNewtonMetres HandbrakeTorque = 8000.0; // both rear wheels: ~2x what a rear tyre can react, so a pull locks them

		// Hydraulic brakes per axle, front then rear (Sim/Chassis/DSBrakes.h); no piston area: the placeholder.
		double PistonArea[2] = { 0.0, 0.0 };       // m^2: the pistons on one side of the caliper
		FMetres EffectiveRadius[2] = { 0.0, 0.0 }; // where the pads' friction acts on the disc
		FKilograms DiscMass[2] = { 0.0, 0.0 };
		double CoolingArea[2] = { 0.0, 0.0 };      // m^2: both faces and the vanes
		double MaxLinePressure = 0.0;              // Pa at full pedal, the booster's gain included
		double PadMu = 0.4;                        // pad friction in its operating window
		FSeconds PressureLag = 0.03;               // the line pressure's first-order rise (through the modulator's inlet)
		// The modulator (Sim/Chassis/DSBrakeModulator.h): the outlet valve's fall and the return pump's build.
		FSeconds DumpLag = 0.012;
		double BoostRate = 150e5;                  // Pa/s
		double MaxBoostPressure = 100e5;           // Pa: the pump's relief valve
		// A road pad's friction against disc temperature, as a share of PadMu: lower cold, flat in its window, fading
		// above it (typical of road-car organic and low-metallic pads).
		std::vector<double> PadCurveC = { 20.0, 150.0, 500.0, 600.0, 700.0, 850.0 };
		std::vector<double> PadCurveShare = { 0.9, 1.0, 1.0, 0.85, 0.68, 0.5 };
		double DiscHeatCapacity = 460.0;   // J/(kg K), grey cast iron
		double DiscHeatShare = 0.9;        // of the friction heat into the disc; the rest into the pad
		double ConvectionStill = 10.0;     // W/(m^2 K): h = still + speed * v^0.8 (v in m/s)
		double ConvectionSpeed = 6.0;
		double Emissivity = 0.55;          // a used iron disc
	};

	struct FDSSteeringParams
	{
		FRadians MaxWheelAngle = 0.61; // ~35 deg at full lock
	};

	// Sim/Chassis/DSAero.h. The defaults (the box car's) are drag alone, at the CoG.
	struct FDSAeroParams
	{
		double DragArea = 0.62;     // Cd*A, m^2
		double AirDensity = 1.225;  // kg/m^3
		double LiftArea[2] = { 0.0, 0.0 };   // Cl*A per axle, m^2, + up
		FMetres CentreHeight = 0.0;          // the drag's line of action above the CoG
		// The active rear spoiler: deploy speeds of eco and performance (m/s; 0: none), and per stage (retracted, eco,
		// performance) the change of rear lift area and of drag area.
		double SpoilerSpeed[2] = { 0.0, 0.0 };
		double SpoilerHysteresis = 20.0 / 3.6; // m/s below a deploy speed before it steps back
		double SpoilerLiftAreaRear[3] = { 0.0, 0.0, 0.0 };
		double SpoilerDragArea[3] = { 0.0, 0.0, 0.0 };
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
		FDSSuspensionParams Suspension[2]; // front, rear axle
		FDSDriveParams Drive;
		FDSBrakeParams Brakes;
		FDSSteeringParams Steering;
		FDSAeroParams Aero;
		FDSFuelParams Fuel;
		FDSEstimatorParams Estimator;   // the aids' ECU (Aids/DSEstimator.h)
		FDSABSParams ABS;
		FDSTCSParams TCS;
		// The engine, turbo and gearbox (empty curve: none, and the placeholder drive pushes the car).
		FDSEngineParams Engine;
		FDSTurboParams Turbo;          // empty boost curve: naturally aspirated
		FDSGearboxParams Gearbox;
		// Front axle, rear axle, centre (DSDifferential.h). The centre one only matters with both axles driven; its
		// output A is the front axle.
		FDSDifferentialParams Differential[NumDifferentials];
		std::string DifferentialError;    // a differential type the data named but the sim does not know
		// The output shaft's inertia and the half-shafts (DSDriveline.h). The default is rigid shafts and no inertia.
		FDSDrivelineParams Driveline;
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
