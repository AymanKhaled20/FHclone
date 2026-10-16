#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Testing/DSRobotControl.h"

#include <memory>
#include "DSTestDriver.generated.h"

class ADSVehiclePawn;

// Robot driver: runs a proving-ground manoeuvre on its owning ADSVehiclePawn by feeding the vehicle state to a
// DS::Robot::FManoeuvreRunner each tick and applying the inputs it returns. Keyboard driving is suspended while
// a manoeuvre runs. In game: `ds.robot <name> | list | demo | stop` (see Docs/Physics/03-proving-ground.md).
UCLASS(ClassGroup = (DriveSim), meta = (BlueprintSpawnableComponent))
class DRIVESIM_API UDSTestDriver : public UActorComponent
{
	GENERATED_BODY()

public:
	UDSTestDriver();

	// Tools/Tests/manoeuvres/ under the project directory.
	static FString ManoeuvreDir();
	static TArray<FString> ListManoeuvres();
	// Loads <name>.json from ManoeuvreDir() (or an absolute path). Returns false with a reason on failure.
	static bool LoadManoeuvre(const FString& NameOrPath, DS::Robot::FManoeuvre& Out, FString& OutError);

	// Starts a manoeuvre. With bTeleport the car is first placed at its start pose on the ground below.
	void Start(const DS::Robot::FManoeuvre& Manoeuvre, bool bTeleport);
	// Runs several manoeuvres back to back (by name), teleporting to each start.
	void StartQueue(const TArray<FString>& Names);
	void Stop();

	bool IsRunning() const { return Runner.IsValid() && !Runner->GetResult().bDone; }
	const DS::Robot::FManoeuvreRunner* GetRunner() const { return Runner.Get(); }

	// Show phase, speed and lateral error on screen while running (game only).
	UPROPERTY(EditAnywhere, Category = "DriveSim|Robot")
	bool bShowStatus = true;

protected:
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
	ADSVehiclePawn* GetPawn() const;
	void OnFinished();
	bool StartNextQueued();
	void TeleportToStart(const DS::Robot::FManoeuvre& M);
	void StopTelemetry();

	TUniquePtr<DS::Robot::FManoeuvreRunner> Runner;
	TArray<FString> Queue;
	bool bRestoreKeyboard = false;
	bool bReported = false;
	bool bRunStarted = false; // past the settle, the runner is driving
	bool bRecording = false;  // this driver started the pawn's telemetry recording (ds.robot.record)
	double SettleUntil = -1.0; // sim time; the car settles on its springs after a teleport before the run starts
};
