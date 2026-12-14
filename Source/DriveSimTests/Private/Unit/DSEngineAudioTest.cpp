#include "Misc/AutomationTest.h"

#include "Audio/DSEngineAudio.h"

#include <cmath>

// The placeholder engine sound's mix (Source/DriveSim/Public/Audio/DSEngineAudio.h): which loops play, how loud and
// at what pitch for an engine speed.

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSEngineAudioMixTest, "DriveSim.Unit.Audio.EngineMix", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSEngineAudioMixTest::RunTest(const FString&)
{
	using namespace DS::Audio;
	const TArray<float> Loops = { 1100.f, 3200.f, 6200.f };
	// On a loop's own speed: that loop alone, at its own pitch.
	const FEngineMix At = MixEngineLayers(Loops, 3200.0, 1.0, true);
	TestTrue(TEXT("3200 rpm: the middle loop alone at pitch 1"), At.Volume[1] > 0.99f && At.Volume[0] < 0.01f && At.Volume[2] < 0.01f && FMath::IsNearlyEqual(At.Pitch[1], 1.f));
	// Between two loops: both, at equal power, each pitched to the engine.
	const double Between = std::sqrt(3200.0 * 6200.0); // halfway in log speed
	const FEngineMix Mid = MixEngineLayers(Loops, Between, 1.0, true);
	TestTrue(*FString::Printf(TEXT("halfway: equal volumes (%.3f, %.3f)"), Mid.Volume[1], Mid.Volume[2]), FMath::IsNearlyEqual(Mid.Volume[1], Mid.Volume[2], 1e-4f));
	TestTrue(TEXT("equal power: the squares sum to the master volume's"), FMath::IsNearlyEqual(Mid.Volume[1] * Mid.Volume[1] + Mid.Volume[2] * Mid.Volume[2], 1.f, 1e-4f));
	TestTrue(TEXT("each pitched to the engine"), FMath::IsNearlyEqual(Mid.Pitch[1], float(Between / 3200.0), 1e-4f) && FMath::IsNearlyEqual(Mid.Pitch[2], float(Between / 6200.0), 1e-4f));
	// Outside the loops: the nearest one, pitched; at the redline the top loop runs a little fast.
	const FEngineMix Idle = MixEngineLayers(Loops, 850.0, 0.0, true), Red = MixEngineLayers(Loops, 7500.0, 1.0, true);
	TestTrue(TEXT("idle: the low loop, slowed"), Idle.Volume[0] > 0.f && Idle.Volume[1] == 0.f && Idle.Pitch[0] < 1.f);
	TestTrue(TEXT("redline: the high loop, sped up"), Red.Volume[2] > 0.f && Red.Volume[1] == 0.f && Red.Pitch[2] > 1.f);
	// Load: louder on the throttle; silent with the engine off.
	TestTrue(TEXT("louder under load"), MixEngineLayers(Loops, 3200.0, 1.0, true).Volume[1] > MixEngineLayers(Loops, 3200.0, 0.0, true).Volume[1]);
	const FEngineMix Off = MixEngineLayers(Loops, 3200.0, 1.0, false);
	TestTrue(TEXT("engine off: silence"), Off.Volume[0] == 0.f && Off.Volume[1] == 0.f && Off.Volume[2] == 0.f);
	return true;
}
