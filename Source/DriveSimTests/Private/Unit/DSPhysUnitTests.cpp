#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "Sim/DSMath.h"
#include "Sim/Subsystems/DSWheelIntegrator.h"

using DS::Test::NearlyEqual;

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSLookupTableTest, "DriveSim.Unit.Phys.LookupTables",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSLookupTableTest::RunTest(const FString& Parameters)
{
	DS::FLookupTable1D T1;
	T1.Xs = { 0.0, 1000.0, 3000.0, 7500.0 };
	T1.Ys = { 0.0, 300.0, 450.0, 380.0 };
	for (size_t i = 0; i < T1.Xs.size(); ++i)
	{
		TestEqual(*FString::Printf(TEXT("1D exact at knot %d"), static_cast<int32>(i)), T1.Eval(T1.Xs[i]), T1.Ys[i]);
	}
	TestTrue(TEXT("1D midpoint"), NearlyEqual(T1.Eval(2000.0), 375.0, 1e-12));
	TestEqual(TEXT("1D clamps below"), T1.Eval(-50.0), 0.0);
	TestEqual(TEXT("1D clamps above"), T1.Eval(9000.0), 380.0);

	DS::FLookupTable2D T2;
	T2.Xs = { 0.0, 1.0, 2.0 };
	T2.Ys = { 0.0, 10.0 };
	T2.Zs = { 1.0, 2.0, 4.0,     // y = 0
	          10.0, 20.0, 40.0 }; // y = 10
	for (size_t iy = 0; iy < T2.Ys.size(); ++iy)
	{
		for (size_t ix = 0; ix < T2.Xs.size(); ++ix)
		{
			TestEqual(TEXT("2D exact at knot"), T2.Eval(T2.Xs[ix], T2.Ys[iy]), T2.Zs[iy * T2.Xs.size() + ix]);
		}
	}
	TestTrue(TEXT("2D bilinear centre"), NearlyEqual(T2.Eval(0.5, 5.0), (1.0 + 2.0 + 10.0 + 20.0) / 4.0, 1e-12));
	TestEqual(TEXT("2D clamps low corner"), T2.Eval(-1.0, -1.0), 1.0);
	TestEqual(TEXT("2D clamps high corner"), T2.Eval(5.0, 50.0), 40.0);
	TestTrue(TEXT("2D clamps one axis"), NearlyEqual(T2.Eval(1.5, 99.0), 30.0, 1e-12));

	TestTrue(TEXT("SmoothStep ends and middle"),
		DS::SmoothStep(0.0, 1.0, -1.0) == 0.0 && DS::SmoothStep(0.0, 1.0, 2.0) == 1.0 && NearlyEqual(DS::SmoothStep(0.0, 1.0, 0.5), 0.5, 1e-12));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSWheelIntegratorTest, "DriveSim.Unit.Phys.WheelIntegrator",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSWheelIntegratorTest::RunTest(const FString& Parameters)
{
	const double I = 1.2, Dt = 0.0005;

	// Free wheel, constant torque: omega = T * t / I.
	{
		const double T = 150.0;
		double Omega = 0.0;
		const int Steps = 2000; // 1 s
		for (int i = 0; i < Steps; ++i)
		{
			Omega = DS::IntegrateWheelSpin(Omega, I, Dt, T, 0.0, 0.0, 0.0).Omega;
		}
		const double Expected = T * (Steps * Dt) / I;
		TestTrue(*FString::Printf(TEXT("free wheel omega %.6f vs %.6f within 0.1%%"), Omega, Expected),
			DS::Test::WithinPercent(Omega, Expected, 0.1));
	}

	// Brake-locked wheel: tyre torque pushes on it, brake holds it at exactly zero for 10 s.
	{
		double Omega = 0.0;
		bool bAllZero = true, bAllLocked = true;
		for (int i = 0; i < 20000; ++i)
		{
			const DS::FDSWheelSpinResult R = DS::IntegrateWheelSpin(Omega, I, Dt, 0.0, 400.0 * ((i % 2) ? 1.0 : -1.0), 5000.0, 3000.0);
			Omega = R.Omega;
			bAllZero &= (Omega == 0.0);
			bAllLocked &= R.bLocked;
		}
		TestTrue(TEXT("locked wheel stays at exactly 0 (no sign flipping)"), bAllZero);
		TestTrue(TEXT("locked flag held"), bAllLocked);
	}

	// A spinning wheel under brake decelerates monotonically, stops, and stays stopped.
	{
		double Omega = 80.0;
		bool bMonotonic = true;
		int StopStep = -1;
		for (int i = 0; i < 4000; ++i)
		{
			const double Next = DS::IntegrateWheelSpin(Omega, I, Dt, 0.0, 0.0, 0.0, 600.0).Omega;
			bMonotonic &= (Next <= Omega) && (Next >= 0.0);
			if (Next == 0.0 && StopStep < 0) { StopStep = i; }
			Omega = Next;
		}
		TestTrue(TEXT("braked wheel decelerates monotonically and never reverses"), bMonotonic);
		TestTrue(TEXT("braked wheel stops"), StopStep >= 0 && Omega == 0.0);
		// 80 rad/s * 1.2 / 600 N*m = 0.16 s = 320 steps.
		TestTrue(*FString::Printf(TEXT("stops at the analytic time (step %d vs 320)"), StopStep), FMath::Abs(StopStep - 320) <= 1);
	}

	// Implicit tyre coupling stays stable at a stiffness where explicit Euler would diverge.
	{
		const double Slope = 20000.0; // d(r*Fx)/dOmega; explicit limit is 2*I/Dt = 4800
		double Omega = 10.0;
		for (int i = 0; i < 200; ++i)
		{
			Omega = DS::IntegrateWheelSpin(Omega, I, Dt, 0.0, Slope * Omega, Slope, 0.0).Omega;
		}
		TestTrue(*FString::Printf(TEXT("stiff coupling decays to rest (%.3g)"), Omega), FMath::Abs(Omega) < 1e-6);
	}
	return true;
}
