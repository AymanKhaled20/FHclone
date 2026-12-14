#include "Audio/DSEngineAudio.h"

#include "Components/AudioComponent.h"
#include "Components/DSVehicleSimComponent.h"
#include "GameFramework/Actor.h"
#include "Sound/SoundBase.h"

namespace DS::Audio
{
	FEngineMix MixEngineLayers(const TArray<float>& LoopRpm, double Rpm, double Load, bool bRunning)
	{
		FEngineMix Mix;
		const int32 N = FMath::Min(LoopRpm.Num(), MaxLayers);
		if (N == 0 || !bRunning || Rpm <= 1.0) { return Mix; }
		// Louder under load, never silent on the overrun.
		const float Master = static_cast<float>(0.35 + 0.65 * FMath::Clamp(Load, 0.0, 1.0));
		for (int32 i = 0; i < N; ++i) { Mix.Pitch[i] = static_cast<float>(Rpm / FMath::Max(LoopRpm[i], 1.f)); }
		if (Rpm <= LoopRpm[0]) { Mix.Volume[0] = Master; return Mix; }
		if (Rpm >= LoopRpm[N - 1]) { Mix.Volume[N - 1] = Master; return Mix; }
		for (int32 i = 0; i + 1 < N; ++i)
		{
			if (Rpm > LoopRpm[i + 1]) { continue; }
			const double U = FMath::Loge(Rpm / LoopRpm[i]) / FMath::Loge(static_cast<double>(LoopRpm[i + 1]) / LoopRpm[i]);
			Mix.Volume[i] = Master * static_cast<float>(FMath::Cos(0.5 * UE_DOUBLE_PI * U));
			Mix.Volume[i + 1] = Master * static_cast<float>(FMath::Sin(0.5 * UE_DOUBLE_PI * U));
			break;
		}
		return Mix;
	}
}

UDSEngineAudioComponent::UDSEngineAudioComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PostPhysics;
}

void UDSEngineAudioComponent::BeginPlay()
{
	Super::BeginPlay();
	for (int32 i = 0; i < FMath::Min(Loops.Num(), DS::Audio::MaxLayers); ++i)
	{
		if (!Loops[i]) { continue; }
		UAudioComponent* Layer = NewObject<UAudioComponent>(this);
		Layer->SetupAttachment(this);
		Layer->SetSound(Loops[i]);
		Layer->bAutoDestroy = false;
		Layer->bIsUISound = false;
		Layer->SetVolumeMultiplier(0.f);
		Layer->RegisterComponent();
		Layer->Play();
		Layers.Add(Layer);
	}
}

void UDSEngineAudioComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	const AActor* Owner = GetOwner();
	const UDSVehicleSimComponent* Sim = Owner ? Owner->FindComponentByClass<UDSVehicleSimComponent>() : nullptr;
	if (!Sim || !Sim->HasState() || Layers.IsEmpty()) { return; }
	const DS::FDSPowertrainState& PT = Sim->GetRenderState().Powertrain;
	const double Rpm = PT.Engine.Omega * 60.0 / (2.0 * UE_DOUBLE_PI);
	const DS::Audio::FEngineMix Mix = DS::Audio::MixEngineLayers(LoopRpm, Rpm, PT.Pedal, PT.bHasEngine && PT.Engine.bRunning);
	for (int32 i = 0; i < Layers.Num(); ++i)
	{
		Layers[i]->SetVolumeMultiplier(Gain * Mix.Volume[i]);
		Layers[i]->SetPitchMultiplier(FMath::Max(Mix.Pitch[i], 0.2f));
	}
}
