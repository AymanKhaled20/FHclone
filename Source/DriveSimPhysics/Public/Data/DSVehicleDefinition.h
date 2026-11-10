#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Sim/DSVehicleSpec.h"
#include "DSVehicleDefinition.generated.h"

// A real car's cited reference data, reduced to the SI values the sim uses.
// Written by Tools/Editor/scripts/import_vehicle_json.py from Data/Vehicles/<car>.json; do not hand-edit,
// re-run the importer instead. Property names match validate_vehicle.sim_params() keys.
UCLASS(BlueprintType)
class DRIVESIMPHYSICS_API UDSVehicleDefinition : public UDataAsset
{
	GENERATED_BODY()

public:
	DS::FDSVehicleSpec ToSpec() const;
	DS::FDSVehicleParams BuildParams() const { return DS::MakeVehicleParams(ToSpec()); }

	UPROPERTY(EditAnywhere, Category = "Source")
	FString DisplayName;

	// Repo-relative path of the JSON this asset was imported from.
	UPROPERTY(EditAnywhere, Category = "Source")
	FString SourceFile;

	UPROPERTY(EditAnywhere, Category = "Chassis", meta = (ToolTip = "kg"))
	double MassKg = 0.0;

	UPROPERTY(EditAnywhere, Category = "Chassis", meta = (ToolTip = "kg*m^2 about the CoG"))
	double InertiaRoll = 0.0;

	UPROPERTY(EditAnywhere, Category = "Chassis", meta = (ToolTip = "kg*m^2 about the CoG"))
	double InertiaPitch = 0.0;

	UPROPERTY(EditAnywhere, Category = "Chassis", meta = (ToolTip = "kg*m^2 about the CoG"))
	double InertiaYaw = 0.0;

	UPROPERTY(EditAnywhere, Category = "Chassis", meta = (ToolTip = "m, From mid-wheelbase, +forward"))
	double CogX = 0.0;

	UPROPERTY(EditAnywhere, Category = "Chassis", meta = (ToolTip = "m, Above the ground at static ride height"))
	double CogHeight = 0.0;

	UPROPERTY(EditAnywhere, Category = "Geometry", meta = (ToolTip = "m"))
	double Wheelbase = 0.0;

	UPROPERTY(EditAnywhere, Category = "Geometry", meta = (ToolTip = "m"))
	double TrackFront = 0.0;

	UPROPERTY(EditAnywhere, Category = "Geometry", meta = (ToolTip = "m"))
	double TrackRear = 0.0;

	UPROPERTY(EditAnywhere, Category = "Wheels", meta = (ToolTip = "m"))
	double TyreRadiusFront = 0.0;

	UPROPERTY(EditAnywhere, Category = "Wheels", meta = (ToolTip = "m"))
	double TyreRadiusRear = 0.0;

	UPROPERTY(EditAnywhere, Category = "Wheels", meta = (ToolTip = "m"))
	double TyreWidthFront = 0.0;

	UPROPERTY(EditAnywhere, Category = "Wheels", meta = (ToolTip = "m"))
	double TyreWidthRear = 0.0;

	UPROPERTY(EditAnywhere, Category = "Drive", meta = (ToolTip = "N*m at the driven axle"))
	double MaxWheelTorque = 0.0;

	UPROPERTY(EditAnywhere, Category = "Drive", meta = (ToolTip = "W at the wheels"))
	double MaxWheelPower = 0.0;

	UPROPERTY(EditAnywhere, Category = "Steering", meta = (ToolTip = "rad, mean road-wheel angle at full lock"))
	double MaxSteerAngle = 0.0;

	UPROPERTY(EditAnywhere, Category = "Resistance", meta = (ToolTip = "Cd*A, m^2"))
	double DragArea = 0.0;

	UPROPERTY(EditAnywhere, Category = "Resistance", meta = (ToolTip = "Crr"))
	double RollingResistance = 0.0;

	UPROPERTY(EditAnywhere, Category = "Fuel")
	double FuelTankLitres = 0.0;

	UPROPERTY(EditAnywhere, Category = "Engine", meta = (ToolTip = "rpm of the full-load torque curve points"))
	TArray<double> EngineCurveRpm;

	UPROPERTY(EditAnywhere, Category = "Engine", meta = (ToolTip = "N*m, full-load brake torque at each point"))
	TArray<double> EngineCurveNm;

	UPROPERTY(EditAnywhere, Category = "Engine", meta = (ToolTip = "m^3"))
	double EngineDisplacement = 0.0;

	UPROPERTY(EditAnywhere, Category = "Engine", meta = (ToolTip = "rpm, the redline"))
	double EngineMaxRpm = 0.0;

	UPROPERTY(EditAnywhere, Category = "Engine", meta = (ToolTip = "rpm of each point of the steady full-load boost curve; empty: naturally aspirated"))
	TArray<double> BoostCurveRpm;

	UPROPERTY(EditAnywhere, Category = "Engine", meta = (ToolTip = "bar gauge, steady full-load boost at each point"))
	TArray<double> BoostCurveBar;

	UPROPERTY(EditAnywhere, Category = "Transmission", meta = (ToolTip = "1st first"))
	TArray<double> GearRatios;

	UPROPERTY(EditAnywhere, Category = "Transmission")
	double ReverseRatio = 0.0;

	UPROPERTY(EditAnywhere, Category = "Transmission")
	double FinalDrive = 0.0;

	UPROPERTY(EditAnywhere, Category = "Transmission", meta = (ToolTip = "crank to wheels"))
	double DrivelineEfficiency = 0.0;

	UPROPERTY(EditAnywhere, Category = "Transmission", meta = (ToolTip = "The driven axle's: open, locked, clutch_pack or torsen"))
	FString DifferentialType;

	UPROPERTY(EditAnywhere, Category = "Transmission", meta = (ToolTip = "N*m of torque difference the differential holds with no input torque"))
	double DifferentialPreload = 0.0;

	UPROPERTY(EditAnywhere, Category = "Transmission", meta = (ToolTip = "Locking value driving: torque difference per N*m of input torque"))
	double DifferentialLockPower = 0.0;

	UPROPERTY(EditAnywhere, Category = "Transmission", meta = (ToolTip = "Locking value on the overrun"))
	double DifferentialLockCoast = 0.0;

	UPROPERTY(EditAnywhere, Category = "Transmission", meta = (ToolTip = "N*m/rad, each half-shaft with its joints; 0: rigid shafts"))
	double HalfShaftStiffness = 0.0;

	UPROPERTY(EditAnywhere, Category = "Transmission", meta = (ToolTip = "N*m*s/rad, each half-shaft"))
	double HalfShaftDamping = 0.0;

	// Magic Formula tyres: the .tir text is stored in the asset so it cooks into a packaged build.
	UPROPERTY(EditAnywhere, Category = "Tyres", meta = (ToolTip = "Repo-relative .tir path the text came from"))
	FString TyreFileFront;

	UPROPERTY(EditAnywhere, Category = "Tyres", meta = (ToolTip = "Repo-relative .tir path the text came from"))
	FString TyreFileRear;

	UPROPERTY(EditAnywhere, Category = "Tyres", meta = (MultiLine = true))
	FString TyreTirFront;

	UPROPERTY(EditAnywhere, Category = "Tyres", meta = (MultiLine = true))
	FString TyreTirRear;
};
