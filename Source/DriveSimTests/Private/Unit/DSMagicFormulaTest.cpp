#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Sim/Tyre/DSMagicFormula.h"
#include "Sim/Tyre/DSSurface.h"

#include <cmath>

using namespace DS;

namespace
{
	constexpr double Deg = 3.14159265358979323846 / 180.0;

	bool LoadTir(FAutomationTestBase& Test, const FString& Path, FDSMagicFormulaParams& Out)
	{
		FString Text;
		if (!FFileHelper::LoadFileToString(Text, *Path))
		{
			Test.AddError(FString::Printf(TEXT("cannot read %s"), *Path));
			return false;
		}
		const FDSTirParseResult R = ParseTir(std::string(TCHAR_TO_UTF8(*Text)), Out);
		if (!R.bOk) { Test.AddError(FString::Printf(TEXT("%s: %hs"), *Path, R.Error.c_str())); }
		return R.bOk;
	}

	FDSMagicFormulaOutput Eval(const FDSMagicFormulaParams& P, double Fz, double Kappa, double AlphaDeg, double Vx = 20.0)
	{
		FDSMagicFormulaInput In;
		In.Fz = Fz;
		In.Kappa = Kappa;
		In.Alpha = AlphaDeg * Deg;
		In.Vx = Vx;
		return EvalMagicFormula(P, In);
	}

	// Peak of |F| over a sweep, and where it is.
	template <typename F>
	void Peak(double From, double To, int Steps, F&& Fn, double& OutX, double& OutPeak)
	{
		OutPeak = -1.0;
		for (int i = 0; i <= Steps; ++i)
		{
			const double X = From + (To - From) * i / Steps;
			const double V = std::abs(Fn(X));
			if (V > OutPeak) { OutPeak = V; OutX = X; }
		}
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSMagicFormulaReferenceTest, "DriveSim.Unit.Tyre.MagicFormula.Reference",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

// Every Data/Tyres/*.tir against the points the Python implementation wrote to Data/Tyres/reference/<name>.csv.
bool FDSMagicFormulaReferenceTest::RunTest(const FString& Parameters)
{
	const FString Dir = FPaths::ProjectDir() / TEXT("Data/Tyres");
	TArray<FString> Files;
	IFileManager::Get().FindFiles(Files, *(Dir / TEXT("*.tir")), true, false);
	TestTrue(TEXT("at least one .tir file"), Files.Num() > 0);

	for (const FString& File : Files)
	{
		FDSMagicFormulaParams P;
		if (!LoadTir(*this, Dir / File, P)) { continue; }
		const FString CsvPath = Dir / TEXT("reference") / (FPaths::GetBaseFilename(File) + TEXT(".csv"));
		TArray<FString> Lines;
		if (!FFileHelper::LoadFileToStringArray(Lines, *CsvPath))
		{
			AddError(FString::Printf(TEXT("%s has no reference points (run magic_formula.py --reference)"), *File));
			continue;
		}

		int NumPoints = 0, NumBad = 0;
		double WorstPct = 0.0;
		for (const FString& Line : Lines)
		{
			if (Line.IsEmpty() || Line.StartsWith(TEXT("#")) || Line.StartsWith(TEXT("Fz"))) { continue; }
			TArray<FString> Cells;
			Line.ParseIntoArray(Cells, TEXT(","));
			if (Cells.Num() != 9) { AddError(FString::Printf(TEXT("%s: bad row '%s'"), *CsvPath, *Line)); continue; }
			double V[9];
			for (int i = 0; i < 9; ++i) { V[i] = FCString::Atod(*Cells[i]); }

			FDSMagicFormulaInput In;
			In.Fz = V[0]; In.Kappa = V[1]; In.Alpha = V[2]; In.Gamma = V[3]; In.Vx = V[4];
			const FDSMagicFormulaOutput M = EvalMagicFormula(P, In);
			// 1 % of the value, with a floor so values near zero compare on an absolute scale.
			const double Got[4] = { M.Fx, M.Fy, M.Mz, M.My };
			const double Floor[4] = { 1e-3 * In.Fz, 1e-3 * In.Fz, 1e-5 * In.Fz, 1e-6 * In.Fz };
			const TCHAR* Names[4] = { TEXT("Fx"), TEXT("Fy"), TEXT("Mz"), TEXT("My") };
			for (int k = 0; k < 4; ++k)
			{
				const double Ref = V[5 + k];
				const double Err = std::abs(Got[k] - Ref);
				WorstPct = std::max(WorstPct, 100.0 * Err / std::max(std::abs(Ref), Floor[k]));
				if (Err > 0.01 * std::abs(Ref) + Floor[k])
				{
					if (++NumBad <= 10)
					{
						AddError(FString::Printf(TEXT("%s Fz %.0f kappa %.3f alpha %.2f deg gamma %.2f deg Vx %.1f: %s %.3f, reference %.3f"),
							*File, In.Fz, In.Kappa, In.Alpha / Deg, In.Gamma / Deg, In.Vx, Names[k], Got[k], Ref));
					}
				}
			}
			++NumPoints;
		}
		TestTrue(FString::Printf(TEXT("%s has reference points"), *File), NumPoints > 100);
		AddInfo(FString::Printf(TEXT("%s: %d points, worst difference %.2e %%"), *File, NumPoints, WorstPct));
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSMagicFormulaShapeTest, "DriveSim.Unit.Tyre.MagicFormula.Shape",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

// Properties of the curves that do not depend on the Python implementation.
bool FDSMagicFormulaShapeTest::RunTest(const FString& Parameters)
{
	FDSMagicFormulaParams P;
	if (!LoadTir(*this, FPaths::ProjectDir() / TEXT("Data/Tyres/MagicFormula61_Paramerters.tir"), P)) { return false; }
	const double Fz0 = P.FNOMIN;

	// Analytic identities at Fz0, zero camber, nominal pressure (Docs/Physics/04-tyres.md).
	const FDSMagicFormulaOutput Origin = Eval(P, Fz0, 0.0, 0.0);
	TestTrue(FString::Printf(TEXT("Kxk %.0f N matches PKX1 * Fz0 = %.0f"), Origin.Kxk, P.PKX1 * Fz0), std::abs(Origin.Kxk - P.PKX1 * Fz0) < 1.0);
	TestTrue(FString::Printf(TEXT("muX %.4f = PDX1"), Origin.MuX), std::abs(Origin.MuX - P.PDX1) < 1e-9);
	TestTrue(FString::Printf(TEXT("muY %.4f = PDY1"), Origin.MuY), std::abs(Origin.MuY - P.PDY1) < 1e-9);
	TestTrue(FString::Printf(TEXT("Kya %.0f N/rad is negative (ISO-W)"), Origin.Kya), Origin.Kya < 0.0);

	// Slope at the zero-force point equals the slip stiffness (B C D = K).
	{
		double K0 = -0.01, K1 = 0.01;
		for (int i = 0; i < 60; ++i)
		{
			const double Mid = 0.5 * (K0 + K1);
			(Eval(P, Fz0, Mid, 0.0).Fx > 0.0 ? K1 : K0) = Mid;
		}
		const double Slope = Eval(P, Fz0, 0.5 * (K0 + K1), 0.0).DFxDKappa;
		TestTrue(FString::Printf(TEXT("dFx/dkappa at Fx = 0 (%.0f) within 1 %% of Kxk (%.0f)"), Slope, Origin.Kxk),
			std::abs(Slope / Origin.Kxk - 1.0) < 0.01);

		double A0 = -0.01, A1 = 0.01;
		for (int i = 0; i < 60; ++i)
		{
			const double Mid = 0.5 * (A0 + A1);
			(Eval(P, Fz0, 0.0, Mid / Deg).Fy < 0.0 ? A1 : A0) = Mid;
		}
		const double A = 0.5 * (A0 + A1), H = 1e-5;
		const double SlopeY = (Eval(P, Fz0, 0.0, (A + H) / Deg).Fy - Eval(P, Fz0, 0.0, (A - H) / Deg).Fy) / (2.0 * H);
		TestTrue(FString::Printf(TEXT("dFy/dalpha at Fy = 0 (%.0f) within 1 %% of Kya (%.0f)"), SlopeY, Origin.Kya),
			std::abs(SlopeY / Origin.Kya - 1.0) < 0.01);
	}

	// Peak positions: a performance tyre peaks at kappa ~0.06-0.15 and alpha ~4-8 deg.
	double KPeak = 0.0, FxPeak = 0.0, APeak = 0.0, FyPeak = 0.0;
	Peak(0.0, 0.5, 5000, [&](double K) { return Eval(P, Fz0, K, 0.0).Fx; }, KPeak, FxPeak);
	Peak(0.0, 20.0, 2000, [&](double A) { return Eval(P, Fz0, 0.0, A).Fy; }, APeak, FyPeak);
	TestTrue(FString::Printf(TEXT("traction peak at kappa %.3f within 0.06-0.15"), KPeak), KPeak >= 0.06 && KPeak <= 0.15);
	TestTrue(FString::Printf(TEXT("cornering peak at %.2f deg within 4-8 deg"), APeak), APeak >= 4.0 && APeak <= 8.0);
	double KBrake = 0.0, FxBrake = 0.0;
	Peak(-0.5, 0.0, 5000, [&](double K) { return Eval(P, Fz0, K, 0.0).Fx; }, KBrake, FxBrake);
	TestTrue(FString::Printf(TEXT("braking peak at kappa %.3f within -0.15 to -0.06"), KBrake), KBrake >= -0.15 && KBrake <= -0.06);

	// Load sensitivity: peak mu drops as load rises.
	double Unused = 0.0, FxPeak2 = 0.0, FyPeak2 = 0.0;
	Peak(0.0, 0.5, 5000, [&](double K) { return Eval(P, 2.0 * Fz0, K, 0.0).Fx; }, Unused, FxPeak2);
	Peak(0.0, 20.0, 2000, [&](double A) { return Eval(P, 2.0 * Fz0, 0.0, A).Fy; }, Unused, FyPeak2);
	TestTrue(FString::Printf(TEXT("mu_x at 2 Fz0 (%.3f) below mu_x at Fz0 (%.3f)"), FxPeak2 / (2.0 * Fz0), FxPeak / Fz0), FxPeak2 / (2.0 * Fz0) < FxPeak / Fz0);
	TestTrue(FString::Printf(TEXT("mu_y at 2 Fz0 (%.3f) below mu_y at Fz0 (%.3f)"), FyPeak2 / (2.0 * Fz0), FyPeak / Fz0), FyPeak2 / (2.0 * Fz0) < FyPeak / Fz0);

	// Combined slip costs grip in both directions.
	const double FyPure = Eval(P, Fz0, 0.0, 5.0).Fy, FyComb = Eval(P, Fz0, 0.1, 5.0).Fy;
	TestTrue(FString::Printf(TEXT("|Fy| at kappa 0.1, 5 deg (%.0f) below pure (%.0f)"), FyComb, FyPure), std::abs(FyComb) < std::abs(FyPure));
	const double FxPure = Eval(P, Fz0, 0.1, 0.0).Fx, FxComb = Eval(P, Fz0, 0.1, 5.0).Fx;
	TestTrue(FString::Printf(TEXT("Fx at kappa 0.1, 5 deg (%.0f) below pure (%.0f)"), FxComb, FxPure), FxComb < FxPure);

	// Finite everywhere; the force flips sign with the slip (odd in sign: the measured curves are not mirror images,
	// PEX4 and PEY3 make braking/traction and left/right peaks differ); aligning moment opposes nothing odd at 90 deg.
	int NumNaN = 0, NumSign = 0;
	for (double Fz : { 0.0, 100.0, 0.5 * Fz0, Fz0, 3.0 * Fz0 })
	{
		for (double Vx : { -20.0, 0.0, 0.3, 20.0, 80.0 })
		{
			for (int ik = -50; ik <= 50; ++ik)
			{
				for (int ia = -40; ia <= 40; ++ia)
				{
					const double K = ik * 0.02, A = ia * 2.0;
					const FDSMagicFormulaOutput M = Eval(P, Fz, K, A, Vx);
					const double All[] = { M.Fx, M.Fy, M.Mz, M.My, M.DFxDKappa };
					for (double V : All) { NumNaN += std::isfinite(V) ? 0 : 1; }
					if (Fz > 0.0 && std::abs(Vx) > 1.0)
					{
						if (ia == 0 && std::abs(K) >= 0.02 && (M.Fx > 0.0) != (K > 0.0)) { ++NumSign; }
						if (ik == 0 && std::abs(A) >= 1.0 && (M.Fy < 0.0) != (A > 0.0)) { ++NumSign; }
					}
				}
			}
		}
	}
	TestEqual(TEXT("non-finite outputs over kappa +-1, alpha +-80 deg, loads 0-3 Fz0, Vx -20..80 m/s"), NumNaN, 0);
	TestEqual(TEXT("force sign follows the slip"), NumSign, 0);

	// Continuity: no jumps between neighbouring slips (largest step well below the force scale).
	double MaxJump = 0.0;
	double Prev = Eval(P, Fz0, -1.0, 3.0).Fx;
	for (int i = 1; i <= 20000; ++i)
	{
		const double Fx = Eval(P, Fz0, -1.0 + i * 1e-4, 3.0).Fx;
		MaxJump = std::max(MaxJump, std::abs(Fx - Prev));
		Prev = Fx;
	}
	TestTrue(FString::Printf(TEXT("largest Fx step over dkappa 1e-4 is %.1f N"), MaxJump), MaxJump < 0.01 * Fz0);

	// Rolling resistance in the road-tyre range, and a positive pneumatic trail at small slip.
	const double Crr = Eval(P, Fz0, 0.0, 0.0, 25.0).My / (Fz0 * P.UNLOADED_RADIUS);
	TestTrue(FString::Printf(TEXT("Crr %.4f at 90 km/h within 0.008-0.015"), Crr), Crr > 0.008 && Crr < 0.015);
	const FDSMagicFormulaOutput Small = Eval(P, Fz0, 0.0, 2.0);
	TestTrue(FString::Printf(TEXT("trail %.4f m at 2 deg is positive"), Small.Trail), Small.Trail > 0.0);
	TestTrue(FString::Printf(TEXT("Mz %.1f N*m at +2 deg is self-aligning (+)"), Small.Mz), Small.Mz > 0.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSMagicFormulaSimFrameTest, "DriveSim.Unit.Tyre.MagicFormula.SimFrame",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

// The wheel-frame wrapper: signs in the sim's y-right frame, and a tyre at rest pushing nothing.
bool FDSMagicFormulaSimFrameTest::RunTest(const FString& Parameters)
{
	FDSMagicFormulaParams P;
	if (!LoadTir(*this, FPaths::ProjectDir() / TEXT("Data/Tyres/MagicFormula61_Paramerters.tir"), P)) { return false; }
	const double Fz = P.FNOMIN, R = 0.33, Blend = 2.0;

	// Patch sliding to the right at 20 m/s: force to the left, wheel turned towards the slide.
	const FDSTyreForces Slide = EvalMagicFormulaTyre(P, 20.0, 1.0, 20.0 / R, R, Fz, Blend);
	TestTrue(FString::Printf(TEXT("slide right: Fy %.0f N is to the left"), Slide.Fy), Slide.Fy < 0.0);
	TestTrue(FString::Printf(TEXT("slide right: slip angle %.3f rad is positive"), Slide.SlipAngle), Slide.SlipAngle > 0.0);
	TestTrue(FString::Printf(TEXT("slide right: Mz %.1f N*m turns the wheel right"), Slide.Mz), Slide.Mz > 0.0);
	const FDSTyreForces SlideL = EvalMagicFormulaTyre(P, 20.0, -1.0, 20.0 / R, R, Fz, Blend);
	TestTrue(FString::Printf(TEXT("slide left: Fy %.0f N is to the right"), SlideL.Fy), SlideL.Fy > 0.0);

	// Braking and driving.
	const FDSTyreForces Brake = EvalMagicFormulaTyre(P, 20.0, 0.0, 0.9 * 20.0 / R, R, Fz, Blend);
	TestTrue(FString::Printf(TEXT("braking: Fx %.0f N is backwards"), Brake.Fx), Brake.Fx < 0.0);
	TestTrue(FString::Printf(TEXT("braking: slip ratio %.3f"), Brake.SlipRatio), std::abs(Brake.SlipRatio + 0.1) < 1e-9);
	const FDSTyreForces Drive = EvalMagicFormulaTyre(P, 20.0, 0.0, 1.03 * 20.0 / R, R, Fz, Blend);
	TestTrue(FString::Printf(TEXT("driving: Fx %.0f N is forwards"), Drive.Fx), Drive.Fx > 0.0);
	TestTrue(FString::Printf(TEXT("linear range: dFx/domega %.0f is positive"), Drive.DFxDOmega), Drive.DFxDOmega > 0.0);
	const FDSTyreForces Locked = EvalMagicFormulaTyre(P, 20.0, 0.0, 0.0, R, Fz, Blend);
	TestTrue(FString::Printf(TEXT("locked: dFx/domega %.1f is small and not negative"), Locked.DFxDOmega),
		Locked.DFxDOmega >= 0.0 && Locked.DFxDOmega < 0.05 * Drive.DFxDOmega);
	TestTrue(FString::Printf(TEXT("rolling torque %.1f N*m is positive"), Drive.RollingTorque), Drive.RollingTorque > 0.0);

	// Reversing and sliding right still pushes left.
	const FDSTyreForces Rev = EvalMagicFormulaTyre(P, -5.0, 0.5, -5.0 / R, R, Fz, Blend);
	TestTrue(FString::Printf(TEXT("reversing, slide right: Fy %.0f N is to the left"), Rev.Fy), Rev.Fy < 0.0);

	// At rest the offsets (conicity, ply steer, SVx) fade out: no creep force.
	const FDSTyreForces Rest = EvalMagicFormulaTyre(P, 0.0, 0.0, 0.0, R, Fz, Blend);
	TestTrue(FString::Printf(TEXT("at rest: |Fx| %.4f N, |Fy| %.4f N"), Rest.Fx, Rest.Fy), std::abs(Rest.Fx) < 1e-6 && std::abs(Rest.Fy) < 1e-6);

	// No load, no force.
	const FDSTyreForces Air = EvalMagicFormulaTyre(P, 20.0, 1.0, 0.0, R, 0.0, Blend);
	TestTrue(TEXT("airborne: no force"), Air.Fx == 0.0 && Air.Fy == 0.0 && Air.Mz == 0.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSMagicFormulaLooseSurfaceTest, "DriveSim.Unit.Tyre.MagicFormula.LooseSurface",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

// Phase 3.5 plan: on gravel the braking peak is lower and comes at a larger slip than on asphalt.
bool FDSMagicFormulaLooseSurfaceTest::RunTest(const FString& Parameters)
{
	FDSMagicFormulaParams Asphalt;
	if (!LoadTir(*this, FPaths::ProjectDir() / TEXT("Data/Tyres/perf_rear_295_35R20.tir"), Asphalt)) { return false; }
	FDSSurface Gravel;
	Gravel.Id = "gravel";
	Gravel.MuX = Gravel.MuY = 0.6;  // Data/Surfaces/surfaces.json
	Gravel.Sinkage = 0.35;
	const FDSSurfaceGrip G = EvaluateSurfaceGrip(Gravel, {}, {});
	FDSMagicFormulaParams Loose = Asphalt;
	Loose.LMUX *= G.MuX;
	Loose.LKX *= G.SlipStiffness;

	const double Fz = Asphalt.FNOMIN;
	double KA = 0.0, FA = 0.0, KG = 0.0, FG = 0.0;
	Peak(-0.6, 0.0, 6000, [&](double K) { return Eval(Asphalt, Fz, K, 0.0).Fx; }, KA, FA);
	Peak(-0.6, 0.0, 6000, [&](double K) { return Eval(Loose, Fz, K, 0.0).Fx; }, KG, FG);
	AddInfo(FString::Printf(TEXT("braking peak: asphalt %.0f N at kappa %.3f, gravel %.0f N at kappa %.3f"), FA, KA, FG, KG));
	TestTrue(TEXT("gravel peak is about the surface's share of asphalt's (0.6, within 5 %)"), std::abs(FG / FA - 0.6) < 0.03);
	TestTrue(TEXT("gravel peaks at a larger slip"), std::abs(KG) > 1.3 * std::abs(KA));
	return true;
}
