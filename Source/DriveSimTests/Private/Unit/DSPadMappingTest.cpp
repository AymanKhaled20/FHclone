#include "Misc/AutomationTest.h"
#include "Vehicle/DSPadMapping.h"

using namespace DS::Pad;

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSPadMappingTest, "DriveSim.Unit.Input.PadMapping",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSPadMappingTest::RunTest(const FString& Parameters)
{
	const FPadTuning T;

	// Stick: dead in the deadzone, full at the outer edge, odd, monotonic, finer near the centre.
	TestEqual(TEXT("stick inside deadzone"), ShapeStick(0.08f, T), 0.0f);
	TestEqual(TEXT("stick at outer edge"), ShapeStick(0.95f, T), 1.0f);
	TestEqual(TEXT("stick past outer edge"), ShapeStick(1.0f, T), 1.0f);
	TestEqual(TEXT("stick is odd"), ShapeStick(-0.5f, T), -ShapeStick(0.5f, T));
	TestTrue(TEXT("half stick gives less than half lock"), ShapeStick(0.525f, T) < 0.5f);
	float Prev = 0.0f;
	bool bMonotonic = true;
	for (int i = 0; i <= 100; ++i)
	{
		const float V = ShapeStick(i / 100.0f, T);
		bMonotonic &= V >= Prev;
		Prev = V;
	}
	TestTrue(TEXT("stick is monotonic"), bMonotonic);

	// Triggers.
	TestEqual(TEXT("trigger rest noise ignored"), ShapeTrigger(0.03f, T), 0.0f);
	TestEqual(TEXT("trigger fully pressed"), ShapeTrigger(1.0f, T), 1.0f);
	TestTrue(TEXT("trigger half way"), FMath::IsNearlyEqual(ShapeTrigger(0.525f, T), 0.5f, 1e-5f));

	// Speed-sensitive steering.
	TestEqual(TEXT("full lock at rest"), SteerSpeedScale(0.0f, T), 1.0f);
	TestTrue(TEXT("half lock at 45 m/s"), FMath::IsNearlyEqual(SteerSpeedScale(45.0f, T), 0.5f, 1e-5f));
	TestEqual(TEXT("floored at top speed"), SteerSpeedScale(90.0f, T), T.MinSteerScale);
	return true;
}
