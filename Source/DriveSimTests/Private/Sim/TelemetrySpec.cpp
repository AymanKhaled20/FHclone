#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSTelemetryRecorder.h"
#include "HAL/PlatformTime.h"
#include "Misc/FileHelper.h"
#include "Sim/DSTelemetry.h"

#include <cstring>
#include <set>
#include <string>

namespace
{
	uint32 ReadU32(const TArray<uint8>& B, int64 At)
	{
		return B[At] | (B[At + 1] << 8) | (B[At + 2] << 16) | (static_cast<uint32>(B[At + 3]) << 24);
	}

	float FrameValue(const TArray<uint8>& B, int64 HeaderBytes, int64 Frame, DS::EDSTel C)
	{
		float V;
		const int64 At = HeaderBytes + (Frame * DS::NumTelemetryChannels + static_cast<int64>(C)) * sizeof(float);
		std::memcpy(&V, B.GetData() + At, sizeof(float));
		return V;
	}
}

BEGIN_DEFINE_SPEC(FDSTelemetrySpec, "DriveSim.Sim.Telemetry", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSTelemetrySpec)

void FDSTelemetrySpec::Define()
{
	It("has unique channel names and per-wheel blocks in FL FR RL RR order", [this]()
	{
		std::set<std::string> Names;
		for (int c = 0; c < DS::NumTelemetryChannels; ++c) { Names.insert(DS::GetTelemetryChannelName(c)); }
		TestEqual(TEXT("unique names"), static_cast<int32>(Names.size()), DS::NumTelemetryChannels);
		TestTrue(*FString::Printf(TEXT("about 150 channels (%d)"), DS::NumTelemetryChannels), DS::NumTelemetryChannels >= 120);
		TestEqual(TEXT("Fz_RR name"), FString(DS::GetTelemetryChannelName(static_cast<int>(DS::TelWheel(DS::EDSTel::Fz_FL, 3)))), FString(TEXT("Fz_RR")));
		TestEqual(TEXT("Fz unit"), FString(DS::GetTelemetryChannelUnit(static_cast<int>(DS::EDSTel::Fz_FR))), FString(TEXT("N")));
	});

	It("records an exact 10 s run as 5000 frames with contiguous steps", [this]()
	{
		const float Rate = UDSTelemetryRecorder::GetPhysicsRateHz();
		if (!TestEqual(TEXT("physics rate"), Rate, 500.f)) { return; }

		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get());
		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), 0.0);
		Car->GetSim()->bRecordHistory = false;
		DS::FDSVehicleInputs In;
		In.Throttle = 0.5;
		In.Steer = 0.2;
		Car->GetSim()->SetDriverInputs(In);
		TW->TickFixed(0.5, 1.0 / 60.0);

		UDSTelemetryRecorder* Rec = Car->GetTelemetry();
		if (!TestTrue(TEXT("recording started"), Rec->StartRecording(TEXT("spec"), 10.f))) { return; }
		int32 Frames = 0;
		while (Rec->IsRecording() && Frames < 60 * 15)
		{
			TW->Tick(1.0 / 60.0);
			++Frames;
		}
		TestFalse(TEXT("recording finished on its own"), Rec->IsRecording());
		TestEqual(TEXT("frames written"), Rec->GetFramesWritten(), static_cast<int64>(5000));
		TestEqual(TEXT("frames dropped"), Rec->GetDroppedFrames(), static_cast<uint64>(0));

		TArray<uint8> Bytes;
		if (!TestTrue(TEXT("file readable"), FFileHelper::LoadFileToArray(Bytes, *Rec->GetFilePath()))) { return; }
		TestTrue(TEXT("magic"), Bytes.Num() > 20 && std::memcmp(Bytes.GetData(), "DSTL", 4) == 0);
		TestEqual(TEXT("version"), ReadU32(Bytes, 4), DS::TelemetryFileVersion);
		const int64 HeaderBytes = ReadU32(Bytes, 8);
		TestEqual(TEXT("channel count"), static_cast<int32>(ReadU32(Bytes, 12)), DS::NumTelemetryChannels);
		const int64 FrameBytes = DS::NumTelemetryChannels * sizeof(float);
		if (!TestEqual(TEXT("file size = header + 5000 frames"), static_cast<int64>(Bytes.Num()), HeaderBytes + 5000 * FrameBytes)) { return; }

		bool bContiguous = true, bSpeedMatches = true;
		for (int64 f = 1; f < 5000; ++f)
		{
			bContiguous &= FrameValue(Bytes, HeaderBytes, f, DS::EDSTel::Step) == FrameValue(Bytes, HeaderBytes, f - 1, DS::EDSTel::Step) + 1.f;
			const double Vx = FrameValue(Bytes, HeaderBytes, f, DS::EDSTel::VelX), Vy = FrameValue(Bytes, HeaderBytes, f, DS::EDSTel::VelY),
				Vz = FrameValue(Bytes, HeaderBytes, f, DS::EDSTel::VelZ);
			bSpeedMatches &= FMath::IsNearlyEqual(FMath::Sqrt(Vx * Vx + Vy * Vy + Vz * Vz) * 3.6, FrameValue(Bytes, HeaderBytes, f, DS::EDSTel::Speed), 1e-3);
		}
		TestTrue(TEXT("step index contiguous"), bContiguous);
		TestTrue(TEXT("speed channel matches velocity"), bSpeedMatches);
		const double Duration = FrameValue(Bytes, HeaderBytes, 4999, DS::EDSTel::Time) - FrameValue(Bytes, HeaderBytes, 0, DS::EDSTel::Time);
		TestTrue(*FString::Printf(TEXT("time span %.4f s = 4999 steps"), Duration), FMath::IsNearlyEqual(Duration, 4999 * 0.002, 1e-3));
		TestTrue(TEXT("throttle input recorded"), FrameValue(Bytes, HeaderBytes, 2500, DS::EDSTel::Throttle) == 0.5f);
		TestTrue(TEXT("car is moving"), FrameValue(Bytes, HeaderBytes, 4999, DS::EDSTel::Speed) > 20.f);
	});

	It("costs under 0.05 ms per recorded step", [this]()
	{
		DS::FDSTelemetryRing Ring;
		std::vector<DS::FDSTelemetryFrame> Sink;
		DS::FDSVehicleState State;
		State.Chassis.LinearVelocity = { 20.0, 1.0, 0.0 };
		Ring.Start(-1);
		constexpr int Steps = 50000;
		const double T0 = FPlatformTime::Seconds();
		for (int i = 0; i < Steps; ++i)
		{
			State.StepIndex = i;
			Ring.RecordStep(State);
			if ((i & 255) == 255) { Sink.clear(); Ring.Drain(Sink); }
		}
		const double PerStepMs = (FPlatformTime::Seconds() - T0) * 1000.0 / Steps;
		TestTrue(*FString::Printf(TEXT("%.5f ms per step (record + drain)"), PerStepMs), PerStepMs < 0.05);
		TestEqual(TEXT("nothing dropped"), Ring.GetDroppedFrames(), static_cast<uint64>(0));
	});
}
