#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "Components/DSVehicleSimComponent.h"
#include "Data/DSVehicleDefinition.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Sim/DSVehicleSpec.h"
#include "Vehicle/DSVehiclePawn.h"

#include <utility>

using DS::Test::NearlyEqual;

namespace
{
	const TCHAR* HeroCarPath = TEXT("/Game/DriveSim/Vehicles/DA_Porsche911Carrera992_2.DA_Porsche911Carrera992_2");

	FString Join(const std::vector<std::string>& Lines)
	{
		FString Out;
		for (const std::string& L : Lines) { Out += FString::Printf(TEXT("%hs; "), L.c_str()); }
		return Out;
	}

	bool Flags(const DS::FDSVehicleParams& P, const char* Fragment)
	{
		for (const std::string& L : DS::CheckVehicleParams(P))
		{
			if (L.find(Fragment) != std::string::npos) { return true; }
		}
		return false;
	}

	DS::FDSVehicleSpec ExampleSpec()
	{
		DS::FDSVehicleSpec S;
		S.Mass = 1400.0;
		S.InertiaDiag = { 450.0, 2000.0, 2200.0 };
		S.Wheelbase = 2.6;
		S.TrackFront = 1.55;
		S.TrackRear = 1.53;
		S.CoGX = 0.13; // 55 % front
		S.CoGHeight = 0.50;
		S.TyreRadiusFront = S.TyreRadiusRear = 0.32;
		S.TyreWidthFront = S.TyreWidthRear = 0.225;
		S.MaxWheelTorque = 4000.0;
		S.MaxWheelPower = 150000.0;
		S.MaxSteerAngle = 0.6;
		S.DragArea = 0.65;
		S.RollingResistance = 0.011;
		S.FuelTankLitres = 50.0;
		return S;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSParamsCheckTest, "DriveSim.Unit.Phys.ParamsCheck",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSParamsCheckTest::RunTest(const FString& Parameters)
{
	const DS::FDSVehicleParams Box = DS::FDSVehicleParams::MakeBoxCar();
	const std::vector<std::string> BoxProblems = DS::CheckVehicleParams(Box);
	TestTrue(*FString::Printf(TEXT("box car passes (%s)"), *Join(BoxProblems)), BoxProblems.empty());

	{ DS::FDSVehicleParams P = Box; P.Chassis.Mass = 0.0; TestTrue(TEXT("zero mass flagged"), Flags(P, "mass")); }
	{ DS::FDSVehicleParams P = Box; P.Chassis.InertiaDiag = { 100.0, 100.0, 1000.0 }; TestTrue(TEXT("impossible inertia flagged"), Flags(P, "triangle")); }
	{ DS::FDSVehicleParams P = Box; P.Chassis.InertiaDiag.Y = -1.0; TestTrue(TEXT("negative inertia flagged"), Flags(P, "inertia must be positive")); }
	{
		DS::FDSVehicleParams P = Box;
		std::swap(P.Wheels[DS::FL].Hardpoint, P.Wheels[DS::RL].Hardpoint);
		std::swap(P.Wheels[DS::FR].Hardpoint, P.Wheels[DS::RR].Hardpoint);
		TestTrue(TEXT("front behind rear flagged"), Flags(P, "not ahead"));
	}
	{ DS::FDSVehicleParams P = Box; P.Wheels[DS::FR].Hardpoint.Y += 0.05; TestTrue(TEXT("asymmetric axle flagged"), Flags(P, "not symmetric")); }
	{
		DS::FDSVehicleParams P = Box;
		P.Wheels[DS::FL].Hardpoint.Y *= -1.0;
		P.Wheels[DS::FR].Hardpoint.Y *= -1.0;
		TestTrue(TEXT("left/right swapped flagged"), Flags(P, "left wheel"));
	}
	{ DS::FDSVehicleParams P = Box; P.Wheels[DS::RR].Radius = 3.3; TestTrue(TEXT("radius in the wrong unit flagged"), Flags(P, "radius")); }
	{ DS::FDSVehicleParams P = Box; P.Chassis.CoGOffset.X = 1.5; TestTrue(TEXT("CoG outside the wheelbase flagged"), Flags(P, "front axle share")); }
	{ DS::FDSVehicleParams P = Box; P.Chassis.CoGOffset.Z = 2.0; TestTrue(TEXT("CoG too high flagged"), Flags(P, "CoG height")); }
	{
		DS::FDSVehicleParams P = Box;
		for (DS::FDSWheelParams& W : P.Wheels) { W.bDriven = false; }
		TestTrue(TEXT("no driven wheels flagged"), Flags(P, "no driven"));
	}
	{ DS::FDSVehicleParams P = Box; P.Aero.DragArea = 0.0; TestTrue(TEXT("zero drag flagged"), Flags(P, "drag area")); }
	{ DS::FDSVehicleParams P = Box; P.Steering.MaxWheelAngle = 35.0; TestTrue(TEXT("lock in degrees flagged"), Flags(P, "steering lock")); }

	// Spec -> params: geometry lands where the spec says, and the CoG sits at the requested height above the ground.
	const DS::FDSVehicleSpec S = ExampleSpec();
	const DS::FDSVehicleParams P = DS::MakeVehicleParams(S);
	const std::vector<std::string> Problems = DS::CheckVehicleParams(P);
	TestTrue(*FString::Printf(TEXT("spec params pass (%s)"), *Join(Problems)), Problems.empty());
	TestTrue(TEXT("wheelbase"), NearlyEqual(P.Wheels[DS::FL].Hardpoint.X - P.Wheels[DS::RL].Hardpoint.X, S.Wheelbase, 1e-12));
	TestTrue(TEXT("front track"), NearlyEqual(P.Wheels[DS::FR].Hardpoint.Y - P.Wheels[DS::FL].Hardpoint.Y, S.TrackFront, 1e-12));
	TestTrue(TEXT("rear track"), NearlyEqual(P.Wheels[DS::RR].Hardpoint.Y - P.Wheels[DS::RL].Hardpoint.Y, S.TrackRear, 1e-12));
	TestTrue(TEXT("front share from CoG x"), NearlyEqual(DS::FrontAxleShare(P), 0.55, 1e-12));
	TestTrue(TEXT("CoG height above ground"), NearlyEqual(P.Chassis.CoGOffset.Z - DS::StaticGroundZ(P), S.CoGHeight, 1e-12));
	TestEqual(TEXT("mass"), P.Chassis.Mass, S.Mass);
	TestEqual(TEXT("drag area"), P.Aero.DragArea, S.DragArea);
	TestEqual(TEXT("box suspension kept without suspension data"), P.Suspension[1].SpringRate, Box.Suspension[1].SpringRate);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSVehicleDefinitionTest, "DriveSim.Sim.VehicleDefinition",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSVehicleDefinitionTest::RunTest(const FString& Parameters)
{
	const UDSVehicleDefinition* Def = LoadObject<UDSVehicleDefinition>(nullptr, HeroCarPath);
	if (!TestNotNull(TEXT("hero car asset loads (run Tools/Editor/scripts/import_vehicle_json.py)"), Def)) { return false; }

	TestEqual(TEXT("imported from the reference JSON"), Def->SourceFile, FString(TEXT("Data/Vehicles/porsche_911_carrera_992_2.json")));
	const DS::FDSVehicleParams P = Def->BuildParams();
	const std::vector<std::string> Problems = DS::CheckVehicleParams(P);
	TestTrue(*FString::Printf(TEXT("911 params pass (%s)"), *Join(Problems)), Problems.empty());

	// Cited values (Docs/Reference/911-carrera-992-2.md).
	TestTrue(TEXT("EU kerb weight 1595 kg"), NearlyEqual(P.Chassis.Mass, 1595.0, 1e-9));
	TestTrue(TEXT("wheelbase 2450 mm"), NearlyEqual(P.Wheels[DS::FL].Hardpoint.X - P.Wheels[DS::RL].Hardpoint.X, 2.45, 1e-9));
	TestTrue(TEXT("front track 1591 mm"), NearlyEqual(P.Wheels[DS::FR].Hardpoint.Y - P.Wheels[DS::FL].Hardpoint.Y, 1.591, 1e-9));
	TestTrue(TEXT("rear track 1557 mm"), NearlyEqual(P.Wheels[DS::RR].Hardpoint.Y - P.Wheels[DS::RL].Hardpoint.Y, 1.557, 1e-9));
	TestTrue(TEXT("front axle share 36.4 %"), NearlyEqual(DS::FrontAxleShare(P), 0.364, 1e-9));
	TestTrue(TEXT("CoG height 0.46 m"), NearlyEqual(P.Chassis.CoGOffset.Z - DS::StaticGroundZ(P), 0.46, 1e-9));
	TestTrue(TEXT("235/40 ZR 19 front radius"), NearlyEqual(P.Wheels[DS::FL].Radius, 0.3353, 1e-9));
	TestTrue(TEXT("295/35 ZR 20 rear radius"), NearlyEqual(P.Wheels[DS::RL].Radius, 0.35725, 1e-9));
	TestTrue(TEXT("rear-wheel drive"), P.Wheels[DS::RL].bDriven && P.Wheels[DS::RR].bDriven && !P.Wheels[DS::FL].bDriven);

	// Magic Formula tyres from Data/Tyres; the asset's copy of the text must match the file (else re-import).
	TestTrue(*FString::Printf(TEXT("Magic Formula tyres (%hs)"), P.TyreError.c_str()), P.TyreModel == DS::EDSTyreModel::MagicFormula);
	TestTrue(TEXT("front tyre FNOMIN scaled to 235 mm"), NearlyEqual(P.TyreMF[0].FNOMIN, 6752.0 * 235.0 / 255.0, 1.0));
	TestTrue(TEXT("rear tyre radius matches the wheel"), NearlyEqual(P.TyreMF[1].UNLOADED_RADIUS, 0.35725, 1e-6));
	const FString* Texts[2] = { &Def->TyreTirFront, &Def->TyreTirRear };
	const FString* Files[2] = { &Def->TyreFileFront, &Def->TyreFileRear };
	for (int a = 0; a < 2; ++a)
	{
		FString OnDisk;
		const bool bRead = FFileHelper::LoadFileToString(OnDisk, *(FPaths::ProjectDir() / *Files[a]));
		TestTrue(*FString::Printf(TEXT("%s exists"), **Files[a]), bRead);
		OnDisk.ReplaceInline(TEXT("\r\n"), TEXT("\n"));
		FString Stored = *Texts[a];
		Stored.ReplaceInline(TEXT("\r\n"), TEXT("\n"));
		TestTrue(*FString::Printf(TEXT("asset tyre text matches %s (run import_vehicle_json.py)"), **Files[a]), bRead && Stored == OnDisk);
	}

	// The pawn picks the asset up by default.
	const ADSVehiclePawn* Pawn = GetDefault<ADSVehiclePawn>();
	TestTrue(TEXT("pawn uses the hero car by default"), Pawn->GetSim()->GetDefinition() == Def);
	TestTrue(TEXT("pawn params are the hero car's"), NearlyEqual(Pawn->GetSim()->GetParams().Chassis.Mass, 1595.0, 1e-9));
	return true;
}
