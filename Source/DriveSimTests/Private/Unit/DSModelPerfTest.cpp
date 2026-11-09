#include "Misc/AutomationTest.h"
#include "HAL/PlatformTime.h"

#include "Data/DSVehicleDefinition.h"
#include "Sim/DSContact.h"
#include "Sim/DSForceAccumulator.h"
#include "Sim/DSVehicleModel.h"

using namespace DS;

// Cost of one physics step of the hero car (tyres, thermal, engine bridge, fuel), against the 2 ms async step:
// a step that overruns makes the physics thread fall behind, and the car moves in bursts on screen.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSModelStepCostTest, "DriveSim.Unit.Perf.ModelStep",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSModelStepCostTest::RunTest(const FString&)
{
	const UDSVehicleDefinition* Def = LoadObject<UDSVehicleDefinition>(nullptr, TEXT("/Game/DriveSim/Vehicles/DA_Porsche911Carrera992_2.DA_Porsche911Carrera992_2"));
	if (!TestNotNull(TEXT("hero car definition"), Def)) { return false; }
	// Turning, so the differentials have a speed difference to work on.
	auto MeanStep = [this](const FDSVehicleParams& P, const TCHAR* Name)
	{
		FDSVehicleModel Car(P);
		const FDSFlatGround Flat(0.0);
		FDSForceAccumulator Acc;
		FDSChassisState Ch;
		Ch.Position = { 0.0, 0.0, 0.70 };
		Ch.LinearVelocity = { 30.0, 0.0, 0.0 };
		Ch.AngularVelocity = { 0.0, 0.0, 0.3 };
		FDSVehicleInputs In;
		In.Throttle = 1.0;
		In.Gear = 1;

		constexpr int Steps = 5000;
		double Worst = 0.0;
		const double Start = FPlatformTime::Seconds();
		for (int i = 0; i < Steps; ++i)
		{
			Ch.CoGPosition = Ch.Position + P.Chassis.CoGOffset;
			Car.SetChassisState(Ch);
			const double T0 = FPlatformTime::Seconds();
			Car.Step(0.002, In, Flat, Acc);
			Worst = FMath::Max(Worst, FPlatformTime::Seconds() - T0);
		}
		const double Mean = (FPlatformTime::Seconds() - Start) / Steps;
		AddInfo(FString::Printf(TEXT("%s: mean %.1f us, worst %.1f us (budget 2000 us per step)"), Name, Mean * 1e6, Worst * 1e6));
		return Mean;
	};
	const FDSVehicleParams Hero = Def->BuildParams();
	TestTrue(TEXT("a step costs under a tenth of its 2 ms budget on average"), MeanStep(Hero, TEXT("model step")) < 200e-6);

	// The differential solves: a limited-slip rear differential, then four-wheel drive through three of them.
	FDSVehicleParams Lsd = Hero;
	Lsd.Differential[DiffRear] = MakeClutchPackDifferential(60.0, 0.22, 0.27);
	TestTrue(TEXT("and with a limited-slip differential"), MeanStep(Lsd, TEXT("with a limited-slip differential")) < 200e-6);
	FDSVehicleParams Awd = Lsd;
	for (FDSWheelParams& W : Awd.Wheels) { W.bDriven = true; }
	Awd.Differential[DiffFront] = Awd.Differential[DiffCentre] = Lsd.Differential[DiffRear];
	TestTrue(TEXT("and with four-wheel drive through three of them"), MeanStep(Awd, TEXT("four-wheel drive, three limited-slip differentials")) < 200e-6);
	return true;
}
