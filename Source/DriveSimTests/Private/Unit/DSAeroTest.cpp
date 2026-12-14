#include "Misc/AutomationTest.h"

#include "Sim/Chassis/DSAero.h"

#include <cmath>

// Phase 6.1: drag, lift per axle and the active spoiler's stages (Sim/Chassis/DSAero.h). Docs/Physics/14-aero.md.

namespace
{
	using namespace DS;

	// The 911's aero (Data/Vehicles/porsche_911_carrera_992_2.json: EPA drag, estimated lift).
	FDSAeroParams Aero911()
	{
		FDSAeroParams P;
		P.DragArea = 0.670;
		P.LiftArea[0] = 0.06;
		P.LiftArea[1] = 0.09;
		P.SpoilerSpeed[0] = 90.0 / 3.6;
		P.SpoilerSpeed[1] = 170.0 / 3.6;
		P.SpoilerLiftAreaRear[1] = -0.05;
		P.SpoilerLiftAreaRear[2] = -0.12;
		P.SpoilerDragArea[2] = 0.02;
		return P;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSAeroForcesTest, "DriveSim.Unit.Aero.Forces", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSAeroForcesTest::RunTest(const FString&)
{
	const FDSAeroParams P = Aero911();
	// Drag at 100 km/h, rho 1.225: 1/2 rho Cd A v^2 by hand.
	const double V = 100.0 / 3.6;
	const FDSAeroForces At100 = EvalAero(P, 0, V, V);
	const double Hand = 0.5 * 1.225 * 0.670 * V * V;
	TestTrue(*FString::Printf(TEXT("drag at 100 km/h %.2f N, by hand %.2f N"), At100.Drag, Hand), std::abs(At100.Drag - Hand) < 1e-9);
	TestTrue(TEXT("lift per axle by hand"), std::abs(At100.Lift[0] - 0.5 * 1.225 * 0.06 * V * V) < 1e-9 && std::abs(At100.Lift[1] - 0.5 * 1.225 * 0.09 * V * V) < 1e-9);
	// Each spoiler stage: rear lift and drag change by the stage's areas; the front never.
	const double W = 200.0 / 3.6, Q = 0.5 * 1.225 * W * W;
	const FDSAeroForces Eco = EvalAero(P, 1, W, W), Perf = EvalAero(P, 2, W, W);
	TestTrue(TEXT("eco: less rear lift, the same drag"), std::abs(Eco.Lift[1] - Q * 0.04) < 1e-9 && std::abs(Eco.DragArea - 0.670) < 1e-12);
	TestTrue(*FString::Printf(TEXT("performance: rear downforce %.0f N at 200 km/h, drag +%.0f N"), -Perf.Lift[1], Perf.Drag - Eco.Drag),
		Perf.Lift[1] < 0.0 && std::abs(Perf.Drag - Eco.Drag - Q * 0.02) < 1e-9);
	TestTrue(TEXT("front lift unchanged by the spoiler"), Eco.Lift[0] == Perf.Lift[0]);
	// Lift reads only the flow along the car; drag the whole air speed.
	const FDSAeroForces Side = EvalAero(P, 0, V, 0.0);
	TestTrue(TEXT("pure side flow: drag, no lift"), Side.Drag > 0.0 && Side.Lift[0] == 0.0 && Side.Lift[1] == 0.0);
	// The box car's defaults: drag alone.
	const FDSAeroForces Box = EvalAero(FDSAeroParams(), 2, V, V);
	TestTrue(TEXT("no lift data, no spoiler: drag alone"), Box.Lift[0] == 0.0 && Box.Lift[1] == 0.0 && !HasActiveSpoiler(FDSAeroParams()));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSAeroSpoilerTest, "DriveSim.Unit.Aero.Spoiler", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSAeroSpoilerTest::RunTest(const FString&)
{
	const FDSAeroParams P = Aero911();
	// Accelerating 0 -> 250 km/h a km/h at a time, then back down: where each change happens.
	int Stage = 0;
	double Up[3] = { -1, -1, -1 }, Down[3] = { -1, -1, -1 };
	for (int K = 0; K <= 250; ++K)
	{
		const int Next = StepSpoilerStage(P, Stage, K / 3.6);
		if (Next != Stage) { Up[Next] = K; }
		Stage = Next;
	}
	for (int K = 250; K >= 0; --K)
	{
		const int Next = StepSpoilerStage(P, Stage, K / 3.6);
		if (Next != Stage) { Down[Next] = K; }
		Stage = Next;
	}
	AddInfo(FString::Printf(TEXT("up: eco at %.0f, performance at %.0f km/h; down: eco at %.0f, retracted at %.0f km/h"), Up[1], Up[2], Down[1], Down[0]));
	TestTrue(TEXT("eco deploys at 90 km/h +-2"), std::abs(Up[1] - 90.0) <= 2.0);
	TestTrue(TEXT("performance at 170 km/h +-2"), std::abs(Up[2] - 170.0) <= 2.0);
	TestTrue(TEXT("hysteresis: back to eco only below 150, retracted only below 70"), Down[1] < 151.0 && Down[1] > 140.0 && Down[0] < 71.0 && Down[0] > 60.0);
	// Holding a speed just under a deploy speed after passing it does not flicker.
	TestEqual(TEXT("held at 85 km/h after 90: stays eco"), StepSpoilerStage(P, 1, 85.0 / 3.6), 1);
	TestEqual(TEXT("a jump straight to 200 km/h: performance at once"), StepSpoilerStage(P, 0, 200.0 / 3.6), 2);
	return true;
}
