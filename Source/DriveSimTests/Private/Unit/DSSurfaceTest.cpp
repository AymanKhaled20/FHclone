#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Sim/Tyre/DSSurface.h"

#include <cmath>

using namespace DS;

namespace
{
	constexpr double Kmh = 1.0 / 3.6;

	bool LoadSurfaces(FAutomationTestBase& Test, FDSSurfaceTable& Out)
	{
		FString Text;
		const FString Path = FPaths::ProjectDir() / TEXT("Data/Surfaces/surfaces.json");
		if (!FFileHelper::LoadFileToString(Text, *Path)) { Test.AddError(TEXT("cannot read Data/Surfaces/surfaces.json")); return false; }
		const FDSSurfaceParseResult R = ParseSurfaces(std::string(TCHAR_TO_UTF8(*Text)), Out);
		if (!R.bOk) { Test.AddError(FString::Printf(TEXT("surfaces.json: %hs"), R.Error.c_str())); }
		return R.bOk;
	}

	FString ParseError(const char* Json)
	{
		FDSSurfaceTable T;
		const FDSSurfaceParseResult R = ParseSurfaces(Json, T);
		return R.bOk ? FString() : FString(UTF8_TO_TCHAR(R.Error.c_str()));
	}

	FDSSurface Asphalt()
	{
		FDSSurface S;
		S.Id = "asphalt";
		S.WaterDepthCapacity = 0.0008;
		return S;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSSurfaceTableTest, "DriveSim.Unit.Tyre.Surface.Table",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSSurfaceTableTest::RunTest(const FString& Parameters)
{
	FDSSurfaceTable T;
	if (!LoadSurfaces(*this, T)) { return false; }
	TestEqual(TEXT("surface count"), static_cast<int>(T.Surfaces.size()), 12);
	TestEqual(TEXT("the default (index 0) is dry asphalt"), FString(T.Surfaces[0].Id.c_str()), FString(TEXT("asphalt")));

	// The Phase 3.5 starting table: dry mu and the added rolling resistance.
	struct FRow { const char* Id; double Mu; double Crr; };
	const FRow Plan[] = {
		{ "asphalt", 1.00, 0.0 }, { "asphalt_worn", 0.90, 0.0 }, { "concrete", 0.95, 0.0 }, { "cobblestone", 0.80, 0.003 },
		{ "painted_line", 0.85, 0.0 }, { "gravel", 0.60, 0.02 }, { "dirt", 0.55, 0.015 }, { "grass", 0.40, 0.03 },
		{ "sand", 0.45, 0.08 }, { "snow", 0.25, 0.02 }, { "ice", 0.10, 0.0 },
	};
	for (const FRow& Row : Plan)
	{
		const int I = T.Find(Row.Id);
		if (!TestTrue(FString::Printf(TEXT("%hs is in the table"), Row.Id), I >= 0)) { continue; }
		const FDSSurface& S = T.Get(I);
		TestEqual(FString::Printf(TEXT("%hs mu x"), Row.Id), S.MuX, Row.Mu);
		TestEqual(FString::Printf(TEXT("%hs mu y"), Row.Id), S.MuY, Row.Mu);
		TestEqual(FString::Printf(TEXT("%hs rolling resistance"), Row.Id), S.RollingResistance, Row.Crr);
		TestTrue(FString::Printf(TEXT("%hs has a texture"), Row.Id), S.RoughnessAmplitude > 0.0 && S.RoughnessWavelength > 0.0);
	}
	TestEqual(TEXT("wet asphalt (plan: 0.65)"), T.Get(T.Find("asphalt")).MuWetY, 0.65);
	TestEqual(TEXT("wet painted lines (plan: 0.45)"), T.Get(T.Find("painted_line")).MuWetY, 0.45);
	TestEqual(TEXT("wet grass (plan: 0.25)"), T.Get(T.Find("grass")).MuWetY, 0.25);
	TestTrue(TEXT("sand sinks the most"), T.Get(T.Find("sand")).Sinkage > T.Get(T.Find("gravel")).Sinkage);
	TestEqual(TEXT("gravel particles tag"), FString(T.Get(T.Find("gravel")).Particles.c_str()), FString(TEXT("gravel_spray")));
	TestEqual(TEXT("unknown index is the default"), FString(T.Get(99).Id.c_str()), FString(TEXT("asphalt")));
	TestEqual(TEXT("negative index is the default"), FString(T.Get(-1).Id.c_str()), FString(TEXT("asphalt")));
	TestEqual(TEXT("unknown id is not found"), T.Find("lava"), -1);
	TestEqual(TEXT("an empty table still answers with dry asphalt"), FDSSurfaceTable().Get(0).MuX, 1.0);

	// Format rules.
	{
		FDSSurfaceTable Q;
		const FDSSurfaceParseResult R = ParseSurfaces(
			R"({"surfaces":[{"id":"a","muX":0.9,"muY":0.8,"muWet":0.5,"rollingResistance":0.01},{"id":"b","mu":0.7,"muWetX":0.4,"muWetY":0.3,"rollingResistance":0}]})", Q);
		TestTrue(TEXT("minimal file parses"), R.bOk);
		if (R.bOk && Q.Surfaces.size() == 2)
		{
			TestEqual(TEXT("muX/muY set separately"), Q.Surfaces[0].MuY, 0.8);
			TestEqual(TEXT("name defaults to the id"), FString(Q.Surfaces[0].Name.c_str()), FString(TEXT("a")));
			TestEqual(TEXT("unset sinkage is 0"), Q.Surfaces[0].Sinkage, 0.0);
			TestEqual(TEXT("unset roughness is 0"), Q.Surfaces[0].RoughnessAmplitude, 0.0);
			TestEqual(TEXT("muWetX/muWetY set separately"), Q.Surfaces[1].MuWetY, 0.3);
		}
	}
	TestTrue(TEXT("not JSON"), ParseError("{surfaces").Contains(TEXT("not valid JSON")));
	TestTrue(TEXT("no list"), ParseError(R"({"surfaces":[]})").Contains(TEXT("no 'surfaces'")));
	TestTrue(TEXT("missing id"), ParseError(R"({"surfaces":[{"mu":1,"muWet":0.6,"rollingResistance":0}]})").Contains(TEXT("missing 'id'")));
	TestTrue(TEXT("missing mu"), ParseError(R"({"surfaces":[{"id":"a","muWet":0.6,"rollingResistance":0}]})").Contains(TEXT("missing 'mu'")));
	TestTrue(TEXT("half a pair is missing"), ParseError(R"({"surfaces":[{"id":"a","muX":1,"muWet":0.6,"rollingResistance":0}]})").Contains(TEXT("missing 'mu'")));
	TestTrue(TEXT("missing rolling resistance"), ParseError(R"({"surfaces":[{"id":"a","mu":1,"muWet":0.6}]})").Contains(TEXT("rollingResistance")));
	TestTrue(TEXT("mu out of range"), ParseError(R"({"surfaces":[{"id":"a","mu":3,"muWet":0.6,"rollingResistance":0}]})").Contains(TEXT("outside")));
	TestTrue(TEXT("mu not a number"), ParseError(R"({"surfaces":[{"id":"a","mu":"x","muWet":0.6,"rollingResistance":0}]})").Contains(TEXT("not a number")));
	TestTrue(TEXT("sinkage out of range"), ParseError(R"({"surfaces":[{"id":"a","mu":1,"muWet":0.6,"rollingResistance":0,"sinkage":2}]})").Contains(TEXT("sinkage")));
	TestTrue(TEXT("bad roughness"), ParseError(R"({"surfaces":[{"id":"a","mu":1,"muWet":0.6,"rollingResistance":0,"roughness":{"wavelength":0}}]})").Contains(TEXT("roughness")));
	TestTrue(TEXT("duplicate id"), ParseError(R"({"surfaces":[{"id":"a","mu":1,"muWet":0.6,"rollingResistance":0},{"id":"a","mu":1,"muWet":0.6,"rollingResistance":0}]})").Contains(TEXT("duplicate")));
	{
		FDSSurfaceTable Q;
		Q.Surfaces.resize(3);
		ParseSurfaces("{", Q);
		TestEqual(TEXT("a failed parse leaves the table empty"), static_cast<int>(Q.Surfaces.size()), 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSSurfaceGripTest, "DriveSim.Unit.Tyre.Surface.Grip",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSSurfaceGripTest::RunTest(const FString& Parameters)
{
	const FDSSurface S = Asphalt();
	FDSSurfaceTyre New;
	New.Speed = 30.0;

	const FDSSurfaceGrip Dry = EvaluateSurfaceGrip(S, {}, New);
	TestEqual(TEXT("dry: mu x"), Dry.MuX, 1.0);
	TestEqual(TEXT("dry: mu y"), Dry.MuY, 1.0);
	TestEqual(TEXT("dry: road carries everything"), Dry.RoadShare, 1.0);
	TestFalse(TEXT("dry: no aquaplaning speed"), std::isfinite(Dry.AquaplaneSpeed));

	FDSSurfaceConditions Wet;
	Wet.Wetness = 1.0;
	TestEqual(TEXT("wet, new tread: the table's wet mu"), EvaluateSurfaceGrip(S, Wet, New).MuY, 0.65, 1e-12);
	FDSSurfaceConditions Damp;
	Damp.Wetness = 0.5;
	TestEqual(TEXT("half wet: halfway"), EvaluateSurfaceGrip(S, Damp, New).MuY, 0.825, 1e-12);
	FDSSurfaceTyre Worn = New;
	Worn.TreadWetFactor = 0.55;
	TestEqual(TEXT("wet, worn tread: wet mu x tread factor"), EvaluateSurfaceGrip(S, Wet, Worn).MuY, 0.65 * 0.55, 1e-12);
	TestEqual(TEXT("dry, worn tread: tread factor does nothing"), EvaluateSurfaceGrip(S, {}, Worn).MuY, 1.0);
	FDSSurfaceConditions Puddle;
	Puddle.WaterDepth = 0.0005;
	TestEqual(TEXT("standing water soaks the surface whatever the wetness"), EvaluateSurfaceGrip(S, Puddle, New).MuY, 0.65, 1e-12);

	FDSSurface Gravel = S;
	Gravel.MuX = Gravel.MuY = 0.6;
	Gravel.Sinkage = 0.35;
	Gravel.RollingResistance = 0.02;
	const FDSSurfaceGrip G = EvaluateSurfaceGrip(Gravel, {}, New);
	TestEqual(TEXT("gravel: mu"), G.MuX, 0.6);
	TestEqual(TEXT("gravel: slip curve widened by the sinkage"), G.SlipStiffness, 1.0 / (1.0 + SinkageSlipWidening * 0.35), 1e-12);
	TestEqual(TEXT("gravel: rolling resistance passes through"), G.RollingResistance, 0.02);
	TestEqual(TEXT("hard surface: slip stiffness unchanged"), Dry.SlipStiffness, 1.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSSurfaceAquaplaneTest, "DriveSim.Unit.Tyre.Surface.Aquaplane",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSSurfaceAquaplaneTest::RunTest(const FString& Parameters)
{
	const FDSAquaplaneParams A;
	const FDSSurface S = Asphalt();
	const double P = 250000.0;

	// Deep water, 250 kPa: Horne's 6.34 sqrt(250) = 100 km/h.
	FDSSurfaceConditions Deep;
	Deep.WaterDepth = 0.010;
	FDSSurfaceTyre T;
	T.GaugePressure = P;
	const double Onset = EvaluateSurfaceGrip(S, Deep, T).AquaplaneSpeed / Kmh;
	AddInfo(FString::Printf(TEXT("deep water, 250 kPa, new tread: onset %.1f km/h (Horne %.1f)"), Onset, 6.34 * std::sqrt(250.0)));
	TestEqual(TEXT("deep water onset is Horne's speed"), Onset, 6.34 * std::sqrt(250.0), 0.01);
	TestTrue(TEXT("near 100 km/h"), std::abs(Onset - 100.0) < 5.0);

	T.Speed = 80.0 * Kmh;
	TestEqual(TEXT("80 km/h on deep water: still on the road"), EvaluateSurfaceGrip(S, Deep, T).RoadShare, 1.0);
	T.Speed = 120.0 * Kmh;
	const FDSSurfaceGrip Planing = EvaluateSurfaceGrip(S, Deep, T);
	AddInfo(FString::Printf(TEXT("120 km/h on deep water: road share %.3f, mu %.3f"), Planing.RoadShare, Planing.MuY));
	TestEqual(TEXT("120 km/h on deep water: aquaplaning"), Planing.RoadShare, A.MinRoadShare, 1e-12);
	TestTrue(TEXT("a large mu drop (over 90 %)"), Planing.MuY < 0.1 * 0.65);
	T.Speed = 100.0 * Kmh;
	const double Mid = EvaluateSurfaceGrip(S, Deep, T).RoadShare;
	TestTrue(TEXT("at the onset speed: halfway through the band"), std::abs(Mid - (1.0 + A.MinRoadShare) / 2.0) < 0.05);

	// Damp road: the texture holds the water, so nothing lifts the tyre at any speed.
	FDSSurfaceConditions DampRoad;
	DampRoad.Wetness = 1.0;
	DampRoad.WaterDepth = 0.0005;
	T.Speed = 250.0 * Kmh;
	const FDSSurfaceGrip Damp = EvaluateSurfaceGrip(S, DampRoad, T);
	TestEqual(TEXT("damp road at 250 km/h: no aquaplaning"), Damp.RoadShare, 1.0);
	TestEqual(TEXT("damp road at 250 km/h: wet mu"), Damp.MuY, 0.65, 1e-12);

	// A 3 mm film: the grooves of a new tread clear most of it; a worn tread aquaplanes near Horne's speed.
	const double New3 = AquaplaneOnsetSpeed(A, P, 0.008, 0.003) / Kmh;
	const double Worn3 = AquaplaneOnsetSpeed(A, P, 0.002, 0.003) / Kmh;
	AddInfo(FString::Printf(TEXT("3 mm film: onset %.1f km/h on a new tread, %.1f km/h worn to 2 mm"), New3, Worn3));
	TestTrue(TEXT("worn tread aquaplanes earlier"), Worn3 < New3 - 10.0);
	TestTrue(TEXT("never below Horne's speed"), Worn3 >= 6.34 * std::sqrt(250.0) - 1e-9);
	TestFalse(TEXT("a film the grooves clear: none"), std::isfinite(AquaplaneOnsetSpeed(A, P, 0.008, 0.002)));
	TestEqual(TEXT("onset goes as the square root of the pressure"),
		AquaplaneOnsetSpeed(A, 400000.0, 0.008, 0.01) / AquaplaneOnsetSpeed(A, 200000.0, 0.008, 0.01), std::sqrt(2.0), 1e-12);
	TestEqual(TEXT("a flat tyre planes at any speed"), AquaplaneOnsetSpeed(A, 0.0, 0.008, 0.01), 0.0);
	TestEqual(TEXT("reverse counts like forward"), AquaplaneRoadShare(A, -40.0, 30.0), AquaplaneRoadShare(A, 40.0, 30.0));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSSurfaceRoughnessTest, "DriveSim.Unit.Tyre.Surface.Roughness",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSSurfaceRoughnessTest::RunTest(const FString& Parameters)
{
	FDSSurface S = Asphalt();
	TestEqual(TEXT("no amplitude: flat"), SurfaceRoughness(S, 3.2, -7.1), 0.0);
	S.RoughnessAmplitude = 0.004;
	S.RoughnessWavelength = 2.0;

	double Sum = 0.0, Sum2 = 0.0, MaxAbs = 0.0, MaxStep = 0.0;
	const int N = 200;
	for (int i = 0; i < N; ++i)
	{
		for (int j = 0; j < N; ++j)
		{
			const double X = -50.0 + 0.5 * i + 0.013 * j, Y = -50.0 + 0.5 * j;
			const double H = SurfaceRoughness(S, X, Y);
			Sum += H; Sum2 += H * H;
			MaxAbs = std::max(MaxAbs, std::abs(H));
			MaxStep = std::max(MaxStep, std::abs(SurfaceRoughness(S, X + 0.01, Y) - H));
		}
	}
	const double Mean = Sum / (N * N), Rms = std::sqrt(Sum2 / (N * N) - Mean * Mean);
	AddInfo(FString::Printf(TEXT("4 mm, 2 m texture: mean %.3f mm, rms %.3f mm, max %.3f mm, max change over 1 cm %.4f mm"),
		Mean * 1e3, Rms * 1e3, MaxAbs * 1e3, MaxStep * 1e3));
	TestTrue(TEXT("bounded by the amplitude"), MaxAbs <= S.RoughnessAmplitude);
	TestTrue(TEXT("centred on the surface"), std::abs(Mean) < 0.1 * S.RoughnessAmplitude);
	TestTrue(TEXT("a real texture (rms 15-60 % of the amplitude)"), Rms > 0.15 * S.RoughnessAmplitude && Rms < 0.6 * S.RoughnessAmplitude);
	TestTrue(TEXT("smooth: under 3 % of the amplitude per cm at a 2 m wavelength"), MaxStep < 0.03 * S.RoughnessAmplitude);
	TestEqual(TEXT("the same place gives the same height"), SurfaceRoughness(S, 12.345, -6.789), SurfaceRoughness(S, 12.345, -6.789));
	FDSSurface Other = S;
	Other.Id = "concrete";
	TestNotEqual(TEXT("another surface has its own pattern"), SurfaceRoughness(Other, 12.345, -6.789), SurfaceRoughness(S, 12.345, -6.789));
	return true;
}
