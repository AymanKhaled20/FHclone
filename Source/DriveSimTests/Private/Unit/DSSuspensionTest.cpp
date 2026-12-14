#include "Misc/AutomationTest.h"

#include "Sim/Chassis/DSSuspension.h"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <vector>

// Phase 5.1: the corner's spring, 4-way damper, bump stop, anti-roll bar and unsprung mass (Sim/Chassis/DSSuspension.h).
// Docs/Physics/12-chassis.md.

namespace
{
	using namespace DS;

	constexpr double G = 9.80665;
	constexpr double TwoPi = 6.283185307179586;

	// The 911's rear corner (Data/Vehicles/porsche_911_carrera_992_2.json).
	FDSSuspensionParams RearCorner()
	{
		FDSSuspensionParams S;
		S.SpringRate = 77000.0;
		S.BumpSlow = 3550.0;
		S.ReboundSlow = 5950.0;
		S.BumpFast = 3550.0 * 0.6;
		S.ReboundFast = 5950.0 * 0.6;
		S.DamperKnee = 0.1;
		S.MaxCompression = 0.125;
		S.BumpStopRate = 50000.0;
		S.BumpStopCubic = 50000.0 / (0.016 * 0.016);
		S.UnsprungMass = 48.0;
		return S;
	}

	// The sim's tyre (its default vertical rate, 280 kN/m).
	FDSTyreVerticalParams Tyre() { return FDSTyreVerticalParams(); }

	// A quarter car on a flat road: a sprung mass on one corner, stepped as FDSVehicleModel steps it (the corner
	// solve at the body's speed, then the body under the suspension's push and gravity).
	struct FQuarterCar
	{
		FDSSuspensionParams S;
		FDSTyreVerticalParams T;
		double Ms = 459.0;      // sprung mass
		bool bFixedBody = false; // the body held where it is: the wheel's own mode alone
		double Dt = 0.002;
		int Substeps = 4;       // as FDSVehicleModel steps it
		double R0 = 0.357;      // free tyre radius
		double Zb = 0.0, Vb = 0.0;          // the mount's height above the road, and its speed
		double C = 0.0, Cv = 0.0, U = 0.0, D = 0.0, PrevInput = 0.0;
		bool bHasPrev = false;
		FDSCornerVertical Last;

		FQuarterCar(const FDSSuspensionParams& InS, const FDSTyreVerticalParams& InT, double InMs) : S(InS), T(InT), Ms(InMs)
		{
			// At rest: the spring carries the body, the tyre the body and the wheel.
			C = Ms * G / S.SpringRate;
			D = (Ms + S.UnsprungMass) * G / T.Stiffness;
			Zb = R0 - D + S.RestLength - C;
		}

		void Step(double RoadHeight = 0.0)
		{
			FDSCornerVerticalInputs In;
			In.Compression = C;
			In.CompressionVelocity = Cv;
			In.bHasGround = true;
			In.RoadInput = R0 - (Zb - S.RestLength - RoadHeight);
			In.RoadRate = bHasPrev ? (In.RoadInput - PrevInput) / Dt : 0.0;
			PrevInput = In.RoadInput;
			bHasPrev = true;
			In.Nz = 1.0;
			In.TyreDeflection = D;
			In.HubVelocity = U;
			In.MountVelocity = Vb;
			In.Gravity = G;
			Last = StepCornerVertical(S, T, In, Dt, Substeps);
			Cv = (Last.Compression - C) / Dt;
			C = Last.Compression;
			U = Last.HubVelocity;
			D = Last.TyreDeflection;
			if (bFixedBody) { return; }
			Vb += (Last.SuspensionForce / Ms - G) * Dt;
			Zb += Vb * Dt;
		}
	};

	// Mean period of a signal from its upward zero crossings (linear interpolation), s; 0 with fewer than two.
	double Period(const std::vector<double>& X, double Dt)
	{
		std::vector<double> Ups;
		for (size_t i = 1; i < X.size(); ++i)
		{
			if (X[i - 1] < 0.0 && X[i] >= 0.0) { Ups.push_back((i - 1 + X[i - 1] / (X[i - 1] - X[i])) * Dt); }
		}
		return Ups.size() < 2 ? 0.0 : (Ups.back() - Ups.front()) / (Ups.size() - 1);
	}

	FDSSuspensionParams Undamped(FDSSuspensionParams S)
	{
		S.BumpSlow = S.BumpFast = S.ReboundSlow = S.ReboundFast = 0.0;
		return S;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSSuspensionForcesTest, "DriveSim.Unit.Suspension.Forces", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSSuspensionForcesTest::RunTest(const FString&)
{
	const FDSSuspensionParams S = RearCorner();
	// The damper: slow rates below the knee, the fast ones on the speed past it, no step at the knee.
	TestTrue(TEXT("bump below the knee"), std::abs(DamperForce(S, 0.05) - 3550.0 * 0.05) < 1e-9);
	TestTrue(TEXT("rebound below the knee"), std::abs(DamperForce(S, -0.05) + 5950.0 * 0.05) < 1e-9);
	TestTrue(TEXT("continuous at the knee"), std::abs(DamperForce(S, 0.1 + 1e-9) - DamperForce(S, 0.1 - 1e-9)) < 1e-3);
	TestTrue(TEXT("digressive above it"), std::abs(DamperForce(S, 0.3) - (355.0 + 0.6 * 3550.0 * 0.2)) < 1e-9);
	TestTrue(TEXT("rebound resists harder than bump"), -DamperForce(S, -0.2) > DamperForce(S, 0.2));
	// The bump stop: nothing before the gap, its starting rate at it, then the cube.
	TestEqual(TEXT("no bump-stop force before the gap"), BumpStopForce(S, 0.12), 0.0);
	const double X = 0.016;
	TestTrue(TEXT("rate doubled 16 mm in"), std::abs(BumpStopForce(S, S.MaxCompression + X) - 2.0 * S.BumpStopRate * X) < 1e-6);
	TestTrue(TEXT("spring + stop + damper"), std::abs(SuspensionForce(S, 0.13, 0.0) - (77000.0 * 0.13 + BumpStopForce(S, 0.13))) < 1e-9);
	// Ride frequency: the 911's rear corner on its tyre, 1.83 Hz by design.
	const double F = RideFrequency(S, FDSTyreVerticalParams().Stiffness, 459.0);
	TestTrue(*FString::Printf(TEXT("rear ride frequency %.3f Hz"), F), std::abs(F - 1.83) < 0.01);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSSuspensionMasslessTest, "DriveSim.Unit.Suspension.Massless", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSSuspensionMasslessTest::RunTest(const FString&)
{
	// With no wheel mass, one damping rate and no bar, the step is the Phases 2-4 placeholder's:
	//   c = (Nz (Kt R + Kd R') + (Ds + Cz) c0 - F0) / (Ks + Ds + Kt Nz^2 + Cz).
	const FDSSuspensionParams S; // the box car's
	const FDSTyreVerticalParams T;
	const double Dt = 0.002;
	double Worst = 0.0;
	for (int i = 0; i < 200; ++i)
	{
		FDSCornerVerticalInputs In;
		In.Compression = 0.001 * (i % 50) * 5.0;         // 0 to 0.245 m, past the bump stop
		In.CompressionVelocity = 0.01 * ((i * 7) % 41 - 20); // either way, past the knee
		In.bHasGround = true;
		In.RoadInput = In.Compression + 0.002 * (i % 13);
		In.RoadRate = 0.05 * ((i * 3) % 11 - 5);
		In.Nz = 1.0 - 0.002 * (i % 9);
		In.MountVelocity = 0.3 * ((i * 5) % 7 - 3);         // ignored with no mass
		In.HubVelocity = -0.2;
		In.Gravity = G;
		const FDSCornerVertical V = SolveCornerVertical(S, T, In, Dt);

		const double C0 = In.Compression, Nz = In.Nz;
		const bool bStop = C0 > S.MaxCompression;
		const double Ks = S.SpringRate + (bStop ? S.BumpStopRate : 0.0), F0 = bStop ? -S.BumpStopRate * S.MaxCompression : 0.0;
		const double Ds = 3000.0 / Dt, Cz = T.Damping * Nz * Nz / Dt;
		const double Old = std::max((Nz * (T.Stiffness * In.RoadInput + T.Damping * In.RoadRate) + (Ds + Cz) * C0 - F0) / (Ks + Ds + T.Stiffness * Nz * Nz + Cz), 0.0);
		if (V.TyreLoad > 0.0)
		{
			Worst = std::max(Worst, std::abs(V.Compression - Old));
			// The suspension pushes exactly as hard as the tyre's load along the axis.
			Worst = std::max(Worst, std::abs(V.SuspensionForce - Nz * V.TyreLoad) * 1e-9);
		}
	}
	TestTrue(*FString::Printf(TEXT("matches the massless step (worst %.2g m)"), Worst), Worst < 1e-12);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSSuspensionQuarterCarTest, "DriveSim.Unit.Suspension.QuarterCar", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSSuspensionQuarterCarTest::RunTest(const FString&)
{
	const FDSSuspensionParams S = RearCorner();
	const FDSTyreVerticalParams T = Tyre();

	// At rest: the tyre carries the body and the wheel, the spring only the body.
	{
		FQuarterCar Q(S, T, 459.0);
		Q.Zb += 0.03;
		for (int i = 0; i < 2500; ++i) { Q.Step(); }
		TestTrue(*FString::Printf(TEXT("tyre load %.1f N = (body + wheel) g %.1f N"), Q.Last.TyreLoad, (459.0 + 48.0) * G), std::abs(Q.Last.TyreLoad - (459.0 + 48.0) * G) < 1.0);
		TestTrue(*FString::Printf(TEXT("spring force %.1f N = body g %.1f N"), Q.Last.SuspensionForce, 459.0 * G), std::abs(Q.Last.SuspensionForce - 459.0 * G) < 1.0);
	}
	// The body's mode, undamped: the ride frequency (the wheel's mass moves it a little from the series formula).
	{
		FQuarterCar Q(Undamped(S), T, 459.0);
		Q.T.Damping = 0.0;
		Q.Zb += 0.01;
		std::vector<double> Vb;
		for (int i = 0; i < 2500; ++i) { Q.Step(); Vb.push_back(Q.Vb); }
		const double F = 1.0 / Period(Vb, Q.Dt), Expected = RideFrequency(S, T.Stiffness, 459.0);
		TestTrue(*FString::Printf(TEXT("body bounces at %.3f Hz, ride frequency %.3f Hz (within 3 %%)"), F, Expected), std::abs(F / Expected - 1.0) < 0.03);
	}
	// The wheel's own mode, the body held still: wheel hop at sqrt((Ks + Kt) / m), which only a wheel with mass has.
	// Undamped it rings; with the dampers it dies away within a few cycles.
	const double HopHz = std::sqrt((S.SpringRate + T.Stiffness) / S.UnsprungMass) / TwoPi;
	double Undamped0 = 0.0, UndampedEnd = 0.0, Damped0 = 0.0, DampedEnd = 0.0;
	for (const bool bDamped : { false, true })
	{
		FQuarterCar Q(bDamped ? S : Undamped(S), T, 459.0);
		Q.bFixedBody = true;
		Q.T.Damping = 0.0;
		Q.U = 0.3; // kick the wheel upward
		std::vector<double> Load;
		for (int i = 0; i < 500; ++i) { Q.Step(); Load.push_back(Q.Last.TyreLoad - (459.0 + S.UnsprungMass) * G); }
		double First = 0.0, End = 0.0;
		for (int i = 0; i < 50; ++i) { First = std::max(First, std::abs(Load[i])); }
		for (int i = 400; i < 500; ++i) { End = std::max(End, std::abs(Load[i])); }
		(bDamped ? Damped0 : Undamped0) = First;
		(bDamped ? DampedEnd : UndampedEnd) = End;
		if (!bDamped)
		{
			const double F = 1.0 / Period(Load, Q.Dt);
			TestTrue(*FString::Printf(TEXT("the wheel hops at %.2f Hz, sqrt((Ks + Kt) / m) gives %.2f Hz (within 5 %%)"), F, HopHz), std::abs(F / HopHz - 1.0) < 0.05);
		}
	}
	AddInfo(FString::Printf(TEXT("wheel-hop load swing: undamped %.0f N -> %.0f N after 0.8 s, damped %.0f N -> %.0f N"), Undamped0, UndampedEnd, Damped0, DampedEnd));
	// Implicit Euler at 2 kHz damps a 14 Hz mode by about 2 % of critical: a quarter is left after 0.8 s.
	TestTrue(TEXT("undamped, it keeps ringing"), UndampedEnd > 0.15 * Undamped0);
	TestTrue(TEXT("the dampers kill it"), DampedEnd < 0.01 * Damped0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSSuspensionAntiRollTest, "DriveSim.Unit.Suspension.AntiRoll", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSSuspensionAntiRollTest::RunTest(const FString&)
{
	// One axle rolled 2 degrees on a half-car: two corners, the bar between them. At rest the bar adds
	// k (c_L - c_R) to the compressed side's push and takes it from the other.
	FDSSuspensionParams S = RearCorner();
	S.AntiRollRate = 13500.0;
	const FDSTyreVerticalParams T = Tyre();
	FQuarterCar L(S, T, 459.0), R(S, T, 459.0);
	const double Lift = 0.5 * 1.557 * std::tan(2.0 * 3.14159265358979 / 180.0);
	L.C += Lift;
	R.C -= Lift;
	const auto Solve = [&](FQuarterCar& Q, double Other)
	{
		FDSCornerVerticalInputs In;
		In.Compression = Q.C;
		In.OtherCompression = Other;
		In.bHasGround = true;
		In.RoadInput = Q.C + Q.D; // the tyre as it is
		In.Nz = 1.0;
		In.TyreDeflection = Q.D;
		In.Gravity = G;
		return SolveCornerVertical(S, T, In, 0.002);
	};
	const double Diff = L.C - R.C;
	const FDSCornerVertical Lb = Solve(L, R.C), Rb = Solve(R, L.C);
	TestTrue(*FString::Printf(TEXT("the compressed side is pushed harder (%.0f N against %.0f N)"), Lb.SuspensionForce, Rb.SuspensionForce), Lb.SuspensionForce > Rb.SuspensionForce);
	const double Spring = S.SpringRate * Diff;
	const double Bar = 2.0 * S.AntiRollRate * Diff;
	AddInfo(FString::Printf(TEXT("rolled %.1f mm across: suspension forces %.0f / %.0f N; springs alone would differ by %.0f N, the bar adds up to %.0f N"),
		Diff * 1e3, Lb.SuspensionForce, Rb.SuspensionForce, Spring, Bar));
	// Stepped together they stay stable: a rolled axle with the bar settles back level and stays there.
	for (int i = 0; i < 2500; ++i)
	{
		const double Lc = L.C, Rc = R.C;
		FDSCornerVerticalInputs A, B;
		for (auto [Q, In, Other] : { std::tuple<FQuarterCar*, FDSCornerVerticalInputs*, double>{ &L, &A, Rc }, { &R, &B, Lc } })
		{
			In->Compression = Q->C;
			In->CompressionVelocity = Q->Cv;
			In->OtherCompression = Other;
			In->bHasGround = true;
			In->RoadInput = Q->R0 - (Q->Zb - S.RestLength);
			In->RoadRate = 0.0;
			In->Nz = 1.0;
			In->TyreDeflection = Q->D;
			In->HubVelocity = Q->U;
			In->MountVelocity = Q->Vb;
			In->Gravity = G;
			Q->Last = SolveCornerVertical(S, T, *In, Q->Dt);
			Q->Cv = (Q->Last.Compression - Q->C) / Q->Dt;
			Q->C = Q->Last.Compression;
			Q->U = Q->Last.HubVelocity;
			Q->D = Q->Last.TyreDeflection;
			Q->Vb += (Q->Last.SuspensionForce / Q->Ms - G) * Q->Dt;
			Q->Zb += Q->Vb * Q->Dt;
		}
	}
	TestTrue(*FString::Printf(TEXT("settles level (%.2g m apart)"), std::abs(L.C - R.C)), std::abs(L.C - R.C) < 1e-4 && std::isfinite(L.C) && std::isfinite(R.C));
	return true;
}
