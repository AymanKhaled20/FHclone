#include "Components/DSTelemetryRecorder.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "GenericPlatform/GenericPlatformFile.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformFileManager.h"
#include "Misc/DateTime.h"
#include "Misc/Paths.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "Sim/DSTelemetry.h"
#include "UObject/UObjectIterator.h"

DEFINE_LOG_CATEGORY_STATIC(LogDSTelemetry, Log, All);

namespace
{
	void TelemetryCommand(const TArray<FString>& Args, UWorld* World)
	{
		const FString Verb = Args.Num() > 0 ? Args[0].ToLower() : FString();
		int32 Count = 0;
		for (TObjectIterator<UDSTelemetryRecorder> It; It; ++It)
		{
			UDSTelemetryRecorder* Rec = *It;
			if (Rec->GetWorld() != World || !Rec->HasBegunPlay()) { continue; }
			if (Verb == TEXT("start"))
			{
				const FString Tag = Args.Num() > 1 ? Args[1] : TEXT("run");
				const float Seconds = Args.Num() > 2 ? FCString::Atof(*Args[2]) : 0.f;
				Count += Rec->StartRecording(Tag, Seconds) ? 1 : 0;
			}
			else if (Verb == TEXT("stop"))
			{
				Count += Rec->IsRecording() ? 1 : 0;
				Rec->StopRecording();
			}
		}
		if (Verb != TEXT("start") && Verb != TEXT("stop"))
		{
			UE_LOG(LogDSTelemetry, Display, TEXT("Usage: ds.telemetry start [tag] [seconds] | ds.telemetry stop"));
			return;
		}
		UE_LOG(LogDSTelemetry, Display, TEXT("ds.telemetry %s: %d recorder(s)"), *Verb, Count);
	}

	FAutoConsoleCommandWithWorldAndArgs TelemetryCmd(TEXT("ds.telemetry"),
		TEXT("Physics telemetry to Saved/Telemetry: 'ds.telemetry start [tag] [seconds]' or 'ds.telemetry stop'."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateStatic(&TelemetryCommand));

	FString SanitiseTag(const FString& Tag)
	{
		FString Out;
		for (TCHAR C : Tag)
		{
			Out.AppendChar(FChar::IsAlnum(C) || C == TEXT('-') || C == TEXT('_') ? C : TEXT('_'));
		}
		return Out.IsEmpty() ? FString(TEXT("run")) : Out.Left(48);
	}
}

UDSTelemetryRecorder::UDSTelemetryRecorder()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PostPhysics;
}

UDSTelemetryRecorder::~UDSTelemetryRecorder() = default;

float UDSTelemetryRecorder::GetPhysicsRateHz()
{
	const float Dt = UPhysicsSettings::Get()->AsyncFixedTimeStepSize;
	return Dt > 0.f ? 1.f / Dt : 0.f;
}

uint64 UDSTelemetryRecorder::GetDroppedFrames() const
{
	return Ring ? Ring->GetDroppedFrames() : 0;
}

void UDSTelemetryRecorder::BeginPlay()
{
	Super::BeginPlay();
	UDSVehicleSimComponent* Sim = GetOwner() ? GetOwner()->FindComponentByClass<UDSVehicleSimComponent>() : nullptr;
	if (!Sim)
	{
		UE_LOG(LogDSTelemetry, Error, TEXT("%s: no UDSVehicleSimComponent on the owner"), *GetNameSafe(GetOwner()));
		return;
	}
	Ring = std::make_shared<DS::FDSTelemetryRing>();
	Sim->SetTelemetryRing(Ring);
}

void UDSTelemetryRecorder::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	StopRecording();
	Finish();
	if (UDSVehicleSimComponent* Sim = GetOwner() ? GetOwner()->FindComponentByClass<UDSVehicleSimComponent>() : nullptr)
	{
		Sim->SetTelemetryRing(nullptr);
	}
	Super::EndPlay(EndPlayReason);
}

bool UDSTelemetryRecorder::StartRecording(const FString& Tag, float Seconds)
{
	if (!Ring || File) { return false; }
	const float Rate = GetPhysicsRateHz();

	const FString Dir = FPaths::ProjectSavedDir() / TEXT("Telemetry");
	IPlatformFile& PF = FPlatformFileManager::Get().GetPlatformFile();
	PF.CreateDirectoryTree(*Dir);
	FilePath = FPaths::ConvertRelativePathToFull(Dir / FString::Printf(TEXT("%s_%s.dstl"),
		*FDateTime::Now().ToString(TEXT("%Y%m%d_%H%M%S")), *SanitiseTag(Tag)));
	File.Reset(PF.OpenWrite(*FilePath));
	if (!File)
	{
		UE_LOG(LogDSTelemetry, Error, TEXT("Could not open %s"), *FilePath);
		return false;
	}

	const std::vector<uint8> Header = DS::MakeTelemetryHeader(TCHAR_TO_UTF8(*Tag), Rate);
	File->Write(Header.data(), static_cast<int64>(Header.size()));
	FramesWritten = 0;

	// Discard anything left over from a previous recording, then arm the physics thread.
	Scratch.clear();
	Ring->Drain(Scratch);
	Scratch.clear();
	const int64 Steps = Seconds > 0.f ? FMath::RoundToInt64(static_cast<double>(Seconds) * Rate) : -1;
	Ring->Start(Steps);
	UE_LOG(LogDSTelemetry, Display, TEXT("Recording %s (%s, %d channels at %.0f Hz)"), *FilePath,
		Steps > 0 ? *FString::Printf(TEXT("%lld steps"), Steps) : TEXT("until stopped"), DS::NumTelemetryChannels, Rate);
	return true;
}

void UDSTelemetryRecorder::StopRecording()
{
	if (Ring && File)
	{
		Ring->Stop();
	}
}

void UDSTelemetryRecorder::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (!File) { return; }
	// Idle is checked before the drain, so every frame the physics thread produced is in the ring.
	const bool bDone = Ring->IsIdle();
	Flush();
	if (bDone)
	{
		Finish();
	}
}

void UDSTelemetryRecorder::Flush()
{
	if (!Ring || !File) { return; }
	Scratch.clear();
	Ring->Drain(Scratch);
	if (!Scratch.empty())
	{
		File->Write(reinterpret_cast<const uint8*>(Scratch.data()), static_cast<int64>(Scratch.size() * sizeof(DS::FDSTelemetryFrame)));
		FramesWritten += static_cast<int64>(Scratch.size());
	}
}

void UDSTelemetryRecorder::Finish()
{
	if (!File) { return; }
	Flush();
	File->Flush();
	File.Reset();
	UE_LOG(LogDSTelemetry, Display, TEXT("Wrote %lld frames (%llu dropped) to %s"), FramesWritten, GetDroppedFrames(), *FilePath);
}
