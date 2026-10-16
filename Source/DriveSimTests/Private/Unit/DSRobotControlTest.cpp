#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "Testing/DSRobotControl.h"

#include <cmath>

using DS::Test::NearlyEqual;
using namespace DS::Robot;

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSRobotControlTest, "DriveSim.Unit.Robot.Control",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSRobotControlTest::RunTest(const FString& Parameters)
{
	// Straight path along +X: lateral error is + to the right (+Y).
	const FPath Line({ { 0.0, 0.0 }, { 10.0, 0.0 }, { 20.0, 0.0 } }, false);
	TestTrue(TEXT("line length"), NearlyEqual(Line.Length(), 20.0, 1e-12));
	FPath::FProjection Pr = Line.Project({ 12.0, 1.5 }, 0.0, 0.0);
	TestTrue(TEXT("projection S"), NearlyEqual(Pr.S, 12.0, 1e-12));
	TestTrue(TEXT("right of path is +"), NearlyEqual(Pr.Lateral, 1.5, 1e-12));
	TestTrue(TEXT("left of path is -"), NearlyEqual(Line.Project({ 5.0, -2.0 }, 0.0, 0.0).Lateral, -2.0, 1e-12));
	TestTrue(TEXT("open path extends past its end"), NearlyEqual(Line.PointAt(25.0).X, 25.0, 1e-12));

	// Closed square: S wraps.
	const FPath Square({ { 0.0, 0.0 }, { 10.0, 0.0 }, { 10.0, 10.0 }, { 0.0, 10.0 } }, true);
	TestTrue(TEXT("closed length includes the closing edge"), NearlyEqual(Square.Length(), 40.0, 1e-12));
	TestTrue(TEXT("closed path wraps"), NearlyEqual(Square.PointAt(45.0).X, 5.0, 1e-12));
	// Traversed 0->+X->+Y: the interior (+Y side of the first edge) is to the right.
	TestTrue(TEXT("interior is right of a +X then +Y loop"), Square.Project({ 5.0, 1.0 }, 0.0, 0.0).Lateral > 0.0);

	// Pure pursuit: a target ahead and to the right steers right; straight ahead steers 0.
	TestTrue(TEXT("target right -> steer right"), PurePursuitAngle({ 0.0, 0.0 }, 0.0, { 10.0, 2.0 }, 2.45) > 0.0);
	TestTrue(TEXT("target left -> steer left"), PurePursuitAngle({ 0.0, 0.0 }, 0.0, { 10.0, -2.0 }, 2.45) < 0.0);
	TestTrue(TEXT("target ahead -> straight"), NearlyEqual(PurePursuitAngle({ 0.0, 0.0 }, 0.0, { 10.0, 0.0 }, 2.45), 0.0, 1e-12));
	// On a circle of radius R the pure-pursuit angle is the Ackermann angle atan(L / R).
	{
		const double R = 30.0, L = 2.45, Ld = 8.0;
		const double Half = std::asin(Ld / (2.0 * R)); // chord from the circle's bottom point, heading +X, turning right
		const FVec2 Target = { R * std::sin(2.0 * Half), R - R * std::cos(2.0 * Half) };
		TestTrue(TEXT("pure pursuit reproduces circle curvature"), NearlyEqual(PurePursuitAngle({ 0.0, 0.0 }, 0.0, Target, L), std::atan(L / R), 1e-9));
	}
	// Yaw: facing +Y (90 deg), a target at +X is to the left.
	TestTrue(TEXT("yaw rotates the frame"), PurePursuitAngle({ 0.0, 0.0 }, 0.5 * 3.14159265358979, { 2.0, 10.0 }, 2.45) < 0.0);

	// Steer patterns.
	FSteerPattern Step;
	Step.Type = FSteerPattern::EType::Step;
	Step.Amplitude = 0.2;
	Step.RiseTime = 0.1;
	TestTrue(TEXT("step half way up"), NearlyEqual(Step.Eval(0.05), 0.1, 1e-12));
	TestTrue(TEXT("step holds"), NearlyEqual(Step.Eval(2.0), 0.2, 1e-12));

	FSteerPattern Sine;
	Sine.Type = FSteerPattern::EType::SineDwell;
	Sine.Amplitude = 0.3;
	Sine.FreqHz = 0.7;
	Sine.Dwell = 0.5;
	const double TPeak = 0.75 / 0.7;
	TestTrue(TEXT("sine first peak"), NearlyEqual(Sine.Eval(0.25 / 0.7), 0.3, 1e-9));
	TestTrue(TEXT("dwell at the second peak"), NearlyEqual(Sine.Eval(TPeak + 0.25), -0.3, 1e-12));
	TestTrue(TEXT("continuous into the dwell"), NearlyEqual(Sine.Eval(TPeak - 1e-6), -0.3, 1e-5));
	TestTrue(TEXT("continuous out of the dwell"), NearlyEqual(Sine.Eval(TPeak + 0.5 + 1e-6), -0.3, 1e-5));
	TestTrue(TEXT("returns to zero"), NearlyEqual(Sine.Eval(1.0 / 0.7 + 0.5 + 0.1), 0.0, 1e-12));

	// PID: integral clamp limits Ki * integral.
	FPid Pid = { 0.0, 1.0, 0.0, 0.5 };
	for (int i = 0; i < 100; ++i) { Pid.Update(1.0, 0.1); }
	TestTrue(TEXT("integral clamped"), NearlyEqual(Pid.Update(0.0, 0.1), 0.5, 1e-12));

	// Anti-windup: while the output is saturated the integral holds, so it recovers at once.
	FPid Sat = { 1.0, 1.0, 0.0, 10.0, -1.0, 1.0 };
	for (int i = 0; i < 100; ++i) { Sat.Update(5.0, 0.1); }
	TestTrue(TEXT("no windup while saturated"), NearlyEqual(Sat.Integral, 0.0, 1e-12));
	TestTrue(TEXT("unsaturated output integrates"), Sat.Update(0.5, 0.1) > 0.5);

	// Runner: phase transitions and the lateral-error limit, with a fake car.
	{
		FManoeuvre M;
		M.Name = "unit";
		M.Path = FPath({ { 0.0, 0.0 }, { 1000.0, 0.0 } }, false);
		FPhase Go;
		Go.Name = "go";
		Go.Drive = FPhase::EDrive::Throttle;
		Go.DriveValue = 1.0;
		Go.UntilDistance = 50.0;
		FPhase Stop;
		Stop.Name = "stop";
		Stop.Drive = FPhase::EDrive::Brake;
		Stop.DriveValue = 1.0;
		Stop.UntilSpeedBelowKmh = 1.0;
		M.Phases = { Go, Stop };
		M.MaxLateralError = 0.5;

		FManoeuvreRunner Runner(M, 2.45, 0.53);
		FVehicleSample S;
		S.Speed = 10.0;
		DS::FDSVehicleInputs In = Runner.Step(S);
		TestTrue(TEXT("first phase drives"), In.Brake == 0.0 && Runner.PhaseIndex() == 0);
		// Progress is searched within 30 m of the last projection, so move in two steps.
		S.Time = 3.0;
		S.Position = { 25.0, 0.0 };
		In = Runner.Step(S);
		TestTrue(TEXT("still in the first phase"), Runner.PhaseIndex() == 0);
		S.Time = 6.0;
		S.Position = { 52.0, 0.0 };
		In = Runner.Step(S);
		TestTrue(TEXT("distance ends the phase"), Runner.PhaseIndex() == 1 && In.Brake == 1.0);
		S.Time = 7.0;
		S.Speed = 0.1;
		Runner.Step(S);
		TestTrue(TEXT("finishes and passes"), Runner.GetResult().bDone && Runner.GetResult().bPassed);

		FManoeuvreRunner Off(M, 2.45, 0.53);
		S = FVehicleSample();
		S.Speed = 10.0;
		Off.Step(S);
		S.Time = 1.0;
		S.Position = { 10.0, 0.8 };
		Off.Step(S);
		TestTrue(TEXT("leaving the path fails"), Off.GetResult().bDone && !Off.GetResult().bPassed);
	}
	return true;
}
