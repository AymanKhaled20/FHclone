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
	S.TyreTirFront = TCHAR_TO_UTF8(*TyreTirFront);
	S.TyreTirRear = TCHAR_TO_UTF8(*TyreTirRear);
	return S;
}
