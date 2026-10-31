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
	FDSVehicleModel Car(Def->BuildParams());
	const FDSVehicleParams& P = Car.GetParams();
	const FDSFlatGround Flat(0.0);
	FDSForceAccumulator Acc;
	FDSChassisState Ch;
	Ch.Position = { 0.0, 0.0, 0.70 };
	Ch.LinearVelocity = { 30.0, 0.0, 0.0 };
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
	AddInfo(FString::Printf(TEXT("model step: mean %.1f us, worst %.1f us (budget 2000 us per step)"), Mean * 1e6, Worst * 1e6));
	TestTrue(TEXT("a step costs under a tenth of its 2 ms budget on average"), Mean < 200e-6);
	return true;
}
