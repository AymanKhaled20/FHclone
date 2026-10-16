#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Sim/DSTelemetry.h"

#include <memory>
#include <vector>

#include "DSTelemetryRecorder.generated.h"

class IFileHandle;
class UDSVehicleSimComponent;

// Records every physics step of the owner's UDSVehicleSimComponent to Saved/Telemetry/<time>_<tag>.dstl.
// Frames are produced on the physics thread (exact step count) and written here on the game thread.
// Console: ds.telemetry start [tag] [seconds]  |  ds.telemetry stop
UCLASS(ClassGroup = (DriveSim), meta = (BlueprintSpawnableComponent))
class DRIVESIMPHYSICS_API UDSTelemetryRecorder : public UActorComponent
{
	GENERATED_BODY()

public:
	UDSTelemetryRecorder();
	virtual ~UDSTelemetryRecorder() override;

	// Seconds <= 0 records until StopRecording(). Returns false if already recording or the file can't be opened.
	UFUNCTION(BlueprintCallable, Category = "DriveSim|Telemetry")
	bool StartRecording(const FString& Tag, float Seconds = 0.f);

	UFUNCTION(BlueprintCallable, Category = "DriveSim|Telemetry")
	void StopRecording();

	UFUNCTION(BlueprintPure, Category = "DriveSim|Telemetry")
	bool IsRecording() const { return File != nullptr; }

	// Path of the current or most recently finished recording.
	const FString& GetFilePath() const { return FilePath; }
	int64 GetFramesWritten() const { return FramesWritten; }
	uint64 GetDroppedFrames() const;

	// Physics steps per second, from the project's async physics step.
	static float GetPhysicsRateHz();

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
	void Flush();
	void Finish();

	std::shared_ptr<DS::FDSTelemetryRing> Ring;
	std::vector<DS::FDSTelemetryFrame> Scratch;
	TUniquePtr<IFileHandle> File;
	FString FilePath;
	int64 FramesWritten = 0;
};
