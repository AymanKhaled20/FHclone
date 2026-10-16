#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Sim/DSVehicleInputs.h"
#include "Sim/DSVehicleParams.h"
#include "Sim/DSVehicleState.h"
#include "DSVehicleSimComponent.generated.h"

class UPrimitiveComponent;
class FDSVehicleSimCallback;

// Runs FDSVehicleModel on the Chaos physics thread (async tick, fixed step) and drives the owner's
// root primitive as the chassis rigid body. Inputs go game -> physics thread; state snapshots come back.
UCLASS(ClassGroup = (DriveSim), meta = (BlueprintSpawnableComponent))
class DRIVESIMPHYSICS_API UDSVehicleSimComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UDSVehicleSimComponent();

	// Must be called before BeginPlay to take effect.
	void SetParams(const DS::FDSVehicleParams& InParams) { Params = InParams; }
	const DS::FDSVehicleParams& GetParams() const { return Params; }

	// Latest inputs; sent to the physics thread every game frame.
	void SetDriverInputs(const DS::FDSVehicleInputs& InInputs) { Inputs = InInputs; }
	const DS::FDSVehicleInputs& GetDriverInputs() const { return Inputs; }

	// Most recent state published by the physics thread.
	const DS::FDSVehicleState& GetState() const { return LatestState; }
	bool HasState() const { return bHasState; }

	// Every published state, in step order, while bRecordHistory is set (tests, telemetry precursor).
	const TArray<DS::FDSVehicleState>& GetHistory() const { return History; }

	// Speed of the chassis CoG, km/h.
	UFUNCTION(BlueprintPure, Category = "DriveSim|Vehicle")
	float GetSpeedKmh() const;

	UPROPERTY(EditAnywhere, Category = "DriveSim|Vehicle")
	bool bRecordHistory = false;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
	UPrimitiveComponent* GetChassis() const;
	void PushInputs();
	void PullOutputs();

	DS::FDSVehicleParams Params = DS::FDSVehicleParams::MakeBoxCar();
	DS::FDSVehicleInputs Inputs;
	DS::FDSVehicleState LatestState;
	bool bHasState = false;
	TArray<DS::FDSVehicleState> History;

	FDSVehicleSimCallback* Callback = nullptr;
};
