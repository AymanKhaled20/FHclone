#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "Sim/DSUnits.h"

using namespace DS::Units;

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSUnitsTest, "DriveSim.Unit.Units",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSUnitsTest::RunTest(const FString& Parameters)
{
	// Compile-time checks: the conversions are constexpr.
	static_assert(MToCm(1.0) == 100.0);
	static_assert(CmToM(250.0) == 2.5);

	TestTrue(TEXT("100 km/h = 27.78 m/s"), DS::Test::NearlyEqual(KmhToMs(100.0), 27.7778, 1e-4));
	TestTrue(TEXT("m/s round trip"), DS::Test::NearlyEqual(MsToKmh(KmhToMs(287.0)), 287.0, 1e-9));
	TestTrue(TEXT("180 deg = pi rad"), DS::Test::NearlyEqual(DegToRad(180.0), Pi, 1e-12));
	TestTrue(TEXT("rad round trip"), DS::Test::NearlyEqual(RadToDeg(DegToRad(37.5)), 37.5, 1e-12));
	TestTrue(TEXT("6500 rpm = 680.68 rad/s"), DS::Test::NearlyEqual(RpmToRadS(6500.0), 680.678, 1e-3));
	TestTrue(TEXT("rpm round trip"), DS::Test::NearlyEqual(RadSToRpm(RpmToRadS(7500.0)), 7500.0, 1e-9));
	TestTrue(TEXT("WithinPercent"), DS::Test::WithinPercent(102.0, 100.0, 2.0) && !DS::Test::WithinPercent(103.0, 100.0, 2.0));
	return true;
}
