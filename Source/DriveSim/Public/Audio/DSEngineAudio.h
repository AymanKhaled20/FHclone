#pragma once

// The placeholder engine sound (MVP): looping flat-six recordings of a few engine speeds, crossfaded and pitched
// by the sim's engine speed and loudened by its load. The loops come from Tools/Audio/engine_loops.py; Phase 13
// replaces all of it with granular or recorded audio.

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "DSEngineAudio.generated.h"

class UAudioComponent;
class USoundBase;

namespace DS::Audio
{
	constexpr int32 MaxLayers = 4;

	struct FEngineMix
	{
		float Volume[MaxLayers] = {};
		float Pitch[MaxLayers] = {};
	};

	// Each loop's volume and pitch at Rpm and Load (0..1): the two loops either side of Rpm crossfade at equal
	// power in log speed, each pitched to Rpm; below the first or above the last loop, that loop alone. Silent
	// when the engine is not running.
	DRIVESIM_API FEngineMix MixEngineLayers(const TArray<float>& LoopRpm, double Rpm, double Load, bool bRunning);
}

UCLASS(ClassGroup = (DriveSim), meta = (BlueprintSpawnableComponent))
class DRIVESIM_API UDSEngineAudioComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UDSEngineAudioComponent();

	// The loops and the engine speed each was made at, lowest first.
	UPROPERTY(EditAnywhere, Category = "DriveSim|Audio")
	TArray<TObjectPtr<USoundBase>> Loops;

	UPROPERTY(EditAnywhere, Category = "DriveSim|Audio")
	TArray<float> LoopRpm;

	UPROPERTY(EditAnywhere, Category = "DriveSim|Audio", meta = (ClampMin = "0"))
	float Gain = 0.8f;

	virtual void BeginPlay() override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
	UPROPERTY(Transient)
	TArray<TObjectPtr<UAudioComponent>> Layers;
};
