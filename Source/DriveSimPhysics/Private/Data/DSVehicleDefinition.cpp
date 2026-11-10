#include "Data/DSVehicleDefinition.h"

DS::FDSVehicleSpec UDSVehicleDefinition::ToSpec() const
{
	DS::FDSVehicleSpec S;
	S.Mass = MassKg;
	S.InertiaDiag = { InertiaRoll, InertiaPitch, InertiaYaw };
	S.Wheelbase = Wheelbase;
	S.TrackFront = TrackFront;
	S.TrackRear = TrackRear;
	S.CoGX = CogX;
	S.CoGHeight = CogHeight;
	S.TyreRadiusFront = TyreRadiusFront;
	S.TyreRadiusRear = TyreRadiusRear;
	S.TyreWidthFront = TyreWidthFront;
	S.TyreWidthRear = TyreWidthRear;
	S.MaxWheelTorque = MaxWheelTorque;
	S.MaxWheelPower = MaxWheelPower;
	S.MaxSteerAngle = MaxSteerAngle;
	S.DragArea = DragArea;
	S.RollingResistance = RollingResistance;
	S.FuelTankLitres = FuelTankLitres;
	S.EngineCurveRpm.assign(EngineCurveRpm.GetData(), EngineCurveRpm.GetData() + EngineCurveRpm.Num());
	S.EngineCurveNm.assign(EngineCurveNm.GetData(), EngineCurveNm.GetData() + EngineCurveNm.Num());
	S.EngineDisplacement = EngineDisplacement;
	S.EngineMaxRpm = EngineMaxRpm;
	S.BoostCurveRpm.assign(BoostCurveRpm.GetData(), BoostCurveRpm.GetData() + BoostCurveRpm.Num());
	S.BoostCurveBar.assign(BoostCurveBar.GetData(), BoostCurveBar.GetData() + BoostCurveBar.Num());
	S.GearRatios.assign(GearRatios.GetData(), GearRatios.GetData() + GearRatios.Num());
	S.ReverseRatio = ReverseRatio;
	S.FinalDrive = FinalDrive;
	S.DrivelineEfficiency = DrivelineEfficiency;
	S.DifferentialType = TCHAR_TO_UTF8(*DifferentialType);
	S.DifferentialPreload = DifferentialPreload;
	S.DifferentialLockPower = DifferentialLockPower;
	S.DifferentialLockCoast = DifferentialLockCoast;
	S.HalfShaftStiffness = HalfShaftStiffness;
	S.HalfShaftDamping = HalfShaftDamping;
	S.TyreTirFront = TCHAR_TO_UTF8(*TyreTirFront);
	S.TyreTirRear = TCHAR_TO_UTF8(*TyreTirRear);
	return S;
}
