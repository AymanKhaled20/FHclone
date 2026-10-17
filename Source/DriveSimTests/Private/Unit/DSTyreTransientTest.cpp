#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Sim/Tyre/DSTyreTransient.h"

#include <cmath>

using namespace DS;

namespace
{
	constexpr double Deg = 3.14159265358979323846 / 180.0;
	constexpr double G = 9.80665;
	constexpr double ChassisDt = 1.0 / 500.0; // the vehicle step and its four tyre substeps
	constexpr int Substeps = 4;
	constexpr double Radius = 0.33;
	constexpr double LowSpeedBlend = 2.0;

	bool LoadBaseline(FAutomationTestBase& Test, FDSMagicFormulaParams& Out)
	{
		FString Text;
		const FString Path = FPaths::ProjectDir() / TEXT("Data/Tyres/MagicFormula61_Paramerters.tir");
		if (!FFileHelper::LoadFileToString(Text, *Path)) { Test.AddError(TEXT("cannot read the baseline .tir")); return false; }
		return ParseTir(std::string(TCHAR_TO_UTF8(*Text)), Out).bOk;
	}

	// One tyre carrying a point mass Fz / g on flat ground, pushed by a constant force, with the wheel locked:
	// the parked-car case. Longitudinal (bLateral false) or lateral. Integrates like the vehicle model: tyre
	// substeps with the mass velocity frozen, then an explicit chassis step on the averaged force.
	struct FPatchRig
	{
		const FDSMagicFormulaParams& P;
		FDSTyreTransientParams TP;
		FDSTyreTransientLoad L;
		FDSTyreTransientState S;
		double Mass, X = 0.0, V = 0.0, LastForce = 0.0;
		bool bLateral;

		FPatchRig(const FDSMagicFormulaParams& InP, double Fz, bool bInLateral)
			: P(InP), L(MakeTransientLoad(InP, TP, Fz)), Mass(Fz / G), bLateral(bInLateral) {}

		void Step(double PushForce)
		{
			double Sum = 0.0;
			for (int i = 0; i < Substeps; ++i)
			{
				const double Vx = bLateral ? 0.0 : V;
				const double Vy = bLateral ? V : 0.0;
				const FDSTyreTransientResult R = EvalTransientTyre(P, TP, L, S, Vx, Vy, 0.0, Radius, ChassisDt / Substeps, LowSpeedBlend);
				S = R.Next;
				Sum += bLateral ? R.Forces.Fy : R.Forces.Fx;
			}
			LastForce = Sum / Substeps;
			V += (PushForce + LastForce) / Mass * ChassisDt;
			X += V * ChassisDt;
		}
	};
}

// Relaxation lengths and carcass stiffness against the Python model (Tools/Analysis/magic_formula.py, relaxation()).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTyreTransientStiffnessTest, "DriveSim.Unit.Tyre.Transient.Stiffness",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSTyreTransientStiffnessTest::RunTest(const FString& Parameters)
{
	FDSMagicFormulaParams P;
	if (!LoadBaseline(*this, P)) { return false; }
	TestTrue(TEXT("baseline has carcass stiffness"), HasTransientData(P));

	struct FCase { double Fz, SigmaX, SigmaY, Cx, Cy; };
	const FCase Cases[] = {
		{ 6752.0, 0.834069165612968, 0.6020914497204229, 407611.8, 235336.8 },
		{ 3000.0, 0.30882296303660917, 0.2467612424788943, 393235.8843211585, 288539.8131001102 },
		{ 8000.0, 1.0450967853669235, 0.7146315847370545, 407167.6538233509, 221175.7693784496 },
	};
	for (const FCase& C : Cases)
	{
		const FDSMagicFormulaStiffness K = EvalMagicFormulaStiffness(P, C.Fz);
		auto Near = [](double A, double B) { return std::abs(A - B) <= 1e-9 * std::abs(B); };
		TestTrue(*FString::Printf(TEXT("Fz %.0f: sigma_x %.6f vs %.6f m"), C.Fz, K.SigmaX, C.SigmaX), Near(K.SigmaX, C.SigmaX));
		TestTrue(*FString::Printf(TEXT("Fz %.0f: sigma_y %.6f vs %.6f m"), C.Fz, K.SigmaY, C.SigmaY), Near(K.SigmaY, C.SigmaY));
		TestTrue(*FString::Printf(TEXT("Fz %.0f: Cx %.1f vs %.1f N/m"), C.Fz, K.Cx, C.Cx), Near(K.Cx, C.Cx));
		TestTrue(*FString::Printf(TEXT("Fz %.0f: Cy %.1f vs %.1f N/m"), C.Fz, K.Cy, C.Cy), Near(K.Cy, C.Cy));
	}

	FDSMagicFormulaParams NoCarcass = P;
	NoCarcass.LATERAL_STIFFNESS = 0.0;
	TestFalse(TEXT("no lateral stiffness: no transient data"), HasTransientData(NoCarcass));
	return true;
}

// Step steer at 80 km/h: Fy follows a slip-angle step with time constant sigma_y / V, then matches the steady state.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTyreTransientRelaxationTest, "DriveSim.Unit.Tyre.Transient.Relaxation",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSTyreTransientRelaxationTest::RunTest(const FString& Parameters)
{
	FDSMagicFormulaParams P;
	if (!LoadBaseline(*this, P)) { return false; }
	const FDSTyreTransientParams TP;
	const double Fz = 6752.0;
	const FDSTyreTransientLoad L = MakeTransientLoad(P, TP, Fz);
	const double Vx = 80.0 / 3.6;
	const double Vy = Vx * std::tan(1.0 * Deg);
	const double Omega = Vx / Radius;
	const double Dt = ChassisDt / Substeps;

	FDSMagicFormulaInput In;
	In.Fz = Fz;
	In.Alpha = -std::atan(Vy / Vx);
	In.Vx = Vx;
	const double SteadyFy = -EvalMagicFormula(P, In).Fy;

	FDSTyreTransientState S;
	const double StartFy = EvalTransientTyre(P, TP, L, S, Vx, 0.0, Omega, Radius, Dt, LowSpeedBlend).Forces.Fy;
	double RiseTime = -1.0, LastFy = 0.0;
	for (int i = 1; i <= 2000; ++i) // 0.5 s
	{
		const FDSTyreTransientResult R = EvalTransientTyre(P, TP, L, S, Vx, Vy, Omega, Radius, Dt, LowSpeedBlend);
		S = R.Next;
		LastFy = R.Forces.Fy;
		if (RiseTime < 0.0 && (LastFy - StartFy) / (SteadyFy - StartFy) >= 1.0 - std::exp(-1.0)) { RiseTime = i * Dt; }
	}
	const double Tau = L.K.SigmaY / Vx;
	AddInfo(FString::Printf(TEXT("sigma_y %.3f m, sigma/V %.2f ms, Fy 63%% rise %.2f ms, steady Fy %.0f N"), L.K.SigmaY, Tau * 1e3, RiseTime * 1e3, SteadyFy));
	TestTrue(TEXT("Fy points away from the slide (left)"), SteadyFy < 0.0);
	TestTrue(*FString::Printf(TEXT("rise time %.2f ms within 10%% of sigma/V %.2f ms"), RiseTime * 1e3, Tau * 1e3),
		RiseTime > 0.0 && std::abs(RiseTime - Tau) <= 0.1 * Tau);
	TestTrue(*FString::Printf(TEXT("settles on the steady-state Fy (%.1f vs %.1f N)"), LastFy, SteadyFy),
		std::abs(LastFy - SteadyFy) <= 0.005 * std::abs(SteadyFy));
	return true;
}

// Parked: static friction holds a push below mu Fz with no creep or ringing, and a larger push slides at mu Fz.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTyreTransientStaticTest, "DriveSim.Unit.Tyre.Transient.StaticFriction",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSTyreTransientStaticTest::RunTest(const FString& Parameters)
{
	FDSMagicFormulaParams P;
	if (!LoadBaseline(*this, P)) { return false; }
	const double Fz = 4000.0;

	for (const bool bLateral : { false, true })
	{
		const TCHAR* Dir = bLateral ? TEXT("lateral") : TEXT("longitudinal");
		FPatchRig Rig(P, Fz, bLateral);
		const double Mu = bLateral ? Rig.L.K.MuY : Rig.L.K.MuX;
		const double Push = 0.5 * Mu * Fz;
		for (int i = 0; i < 5 * 500; ++i) { Rig.Step(Push); }
		const double X0 = Rig.X;
		double MaxV = 0.0;
		for (int i = 0; i < 60 * 500; ++i)
		{
			Rig.Step(Push);
			MaxV = FMath::Max(MaxV, std::abs(Rig.V));
		}
		const double Drift = std::abs(Rig.X - X0);
		TestTrue(*FString::Printf(TEXT("%s: holds half of mu Fz, drift %.2e m per minute < 1 cm"), Dir, Drift), Drift < 0.01);
		TestTrue(*FString::Printf(TEXT("%s: no ringing once settled (max |v| %.2e m/s)"), Dir, MaxV), MaxV < 1e-4);
		TestTrue(*FString::Printf(TEXT("%s: tyre force balances the push (%.1f vs %.1f N)"), Dir, -Rig.LastForce, Push),
			std::abs(-Rig.LastForce - Push) < 0.001 * Push);

		// 1.5 mu Fz: the patch slides; below BlendSpeedLow the friction force is mu Fz, so a = 0.5 mu g.
		FPatchRig Slide(P, Fz, bLateral);
		const double Big = 1.5 * Mu * Fz;
		for (int i = 0; i < 25; ++i) { Slide.Step(Big); } // 0.05 s
		const double V0 = Slide.V;
		for (int i = 0; i < 50; ++i) { Slide.Step(Big); } // 0.1 s more
		const double Accel = (Slide.V - V0) / (50 * ChassisDt);
		const double Expected = (Big - Mu * Fz) / Slide.Mass;
		TestTrue(*FString::Printf(TEXT("%s: slides while still below 1 m/s (v %.2f m/s)"), Dir, Slide.V), Slide.V > 0.1 && Slide.V < 1.0);
		TestTrue(*FString::Printf(TEXT("%s: sliding friction is mu Fz (a %.3f vs %.3f m/s^2)"), Dir, Accel, Expected),
			std::abs(Accel - Expected) <= 0.05 * Expected);
	}
	return true;
}

// Steady cornering force at a fixed 2 deg slip angle is continuous through the bristle-to-Magic-Formula handover.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTyreTransientHandoverTest, "DriveSim.Unit.Tyre.Transient.Handover",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSTyreTransientHandoverTest::RunTest(const FString& Parameters)
{
	FDSMagicFormulaParams P;
	if (!LoadBaseline(*this, P)) { return false; }
	const FDSTyreTransientParams TP;
	const double Fz = 6752.0;
	const FDSTyreTransientLoad L = MakeTransientLoad(P, TP, Fz);
	const double Dt = ChassisDt / Substeps;

	double Prev = 0.0, MaxJump = 0.0, MinFy = 1e9, MaxFy = -1e9;
	for (int k = 2; k <= 50; ++k)
	{
		const double Vx = 0.1 * k;
		const double Vy = Vx * std::tan(2.0 * Deg);
		FDSTyreTransientState S;
		double Fy = 0.0;
		const int Steps = static_cast<int>(10.0 * L.K.SigmaY / Vx / Dt) + 100; // ten time constants
		for (int i = 0; i < Steps; ++i)
		{
			const FDSTyreTransientResult R = EvalTransientTyre(P, TP, L, S, Vx, Vy, Vx / Radius, Radius, Dt, LowSpeedBlend);
			S = R.Next;
			Fy = R.Forces.Fy;
		}
		if (k > 2) { MaxJump = FMath::Max(MaxJump, std::abs(Fy - Prev) / std::abs(Prev)); }
		MinFy = FMath::Min(MinFy, Fy);
		MaxFy = FMath::Max(MaxFy, Fy);
		Prev = Fy;
	}
	AddInfo(FString::Printf(TEXT("steady Fy over 0.2-5 m/s: %.0f .. %.0f N, largest step between 0.1 m/s samples %.2f%%"), MinFy, MaxFy, MaxJump * 100.0));
	TestTrue(TEXT("always pushes against the slide"), MaxFy < 0.0);
	TestTrue(*FString::Printf(TEXT("no jump through the handover (%.2f%% < 3%%)"), MaxJump * 100.0), MaxJump < 0.03);
	return true;
}
