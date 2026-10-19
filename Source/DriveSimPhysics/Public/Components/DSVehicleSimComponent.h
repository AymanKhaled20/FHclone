#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Sim/DSVehicleInputs.h"
#include "Sim/DSVehicleModel.h"
#include "Sim/DSVehicleParams.h"
#include "Sim/DSVehicleState.h"
#include "Sim/Tyre/DSSurface.h"

#include <memory>
#include "DSVehicleSimComponent.generated.h"

class UPrimitiveComponent;
class UDSVehicleDefinition;
class UDSSurfaceLibrary;
class FDSVehicleSimCallback;
struct FDSSurfaceLookup;
namespace DS { class FDSTelemetryRing; }
namespace DS::Debug { class FSlipGraph; class FTyrePanel; }

// Runs FDSVehicleModel on the Chaos physics thread (async tick, fixed step) and drives the owner's
// root primitive as the chassis rigid body. Inputs go game -> physics thread; state snapshots come back.
UCLASS(ClassGroup = (DriveSim), meta = (BlueprintSpawnableComponent))
class DRIVESIMPHYSICS_API UDSVehicleSimComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UDSVehicleSimComponent();
	virtual ~UDSVehicleSimComponent() override;

	// Must be called before BeginPlay to take effect. Clears Definition, so explicit params win.
	void SetParams(const DS::FDSVehicleParams& InParams) { Params = InParams; Definition = nullptr; }
	// Builds the params from a reference-data asset (and keeps it, so editor changes to it apply at BeginPlay).
	void SetDefinition(UDSVehicleDefinition* InDefinition);
	UDSVehicleDefinition* GetDefinition() const { return Definition; }
	const DS::FDSVehicleParams& GetParams() const { return Params; }

	// Latest inputs; sent to the physics thread every game frame.
	void SetDriverInputs(const DS::FDSVehicleInputs& InInputs) { Inputs = InInputs; }
	const DS::FDSVehicleInputs& GetDriverInputs() const { return Inputs; }

	// Most recent state published by the physics thread.
	const DS::FDSVehicleState& GetState() const { return LatestState; }
	bool HasState() const { return bHasState; }

	// Every published state, in step order, while bRecordHistory is set (tests, telemetry precursor).
	const TArray<DS::FDSVehicleState>& GetHistory() const { return History; }

	// Changes one tyre's state (damage, temperature, wear); sent with the next inputs.
	void EditTyre(const DS::FDSTyreEdit& Edit) { PendingTyreEdits.Add(Edit); }

	// Fuel: a pump adds (up to the brim), a play-test or save game sets. Sent with the next inputs.
	void Refuel(double Litres) { DS::FDSFuelEdit E; E.AddLitres = Litres; PendingFuelEdits.Add(E); }
	void SetFuelLitres(double Litres) { DS::FDSFuelEdit E; E.SetLitres = Litres; PendingFuelEdits.Add(E); }
	double GetFuelLitres() const { return LatestState.Fuel.Litres; }
	// Distance the fuel left lasts at the recent average consumption, km (the cluster's range, Phase 12).
	double GetRangeEstimateKm() const { return DS::RangeEstimate(Params.Fuel, LatestState.Fuel) * 1e-3; }
	bool IsFuelLow() const { return LatestState.Fuel.Litres < Params.Fuel.LowFuelLitres; }

	// Physics-thread telemetry sink (UDSTelemetryRecorder). Takes effect on the next pushed input.
	void SetTelemetryRing(std::shared_ptr<DS::FDSTelemetryRing> InRing) { TelemetryRing = MoveTemp(InRing); }

	// The road surfaces the wheels resolve their physical materials against; built at BeginPlay.
	const DS::FDSSurfaceTable& GetSurfaceTable() const;

	// Speed of the chassis CoG, km/h.
	UFUNCTION(BlueprintPure, Category = "DriveSim|Vehicle")
	float GetSpeedKmh() const;

	UPROPERTY(EditAnywhere, Category = "DriveSim|Vehicle")
	bool bRecordHistory = false;

	// Reference-data asset the params are built from at BeginPlay; null keeps the params set in code.
	UPROPERTY(EditAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<UDSVehicleDefinition> Definition;

	// Road surface table; null loads UDSSurfaceLibrary::DefaultPath at BeginPlay.
	UPROPERTY(EditAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<UDSSurfaceLibrary> SurfaceLibrary;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
	UPrimitiveComponent* GetChassis() const;
	void PushInputs();
	void PullOutputs();
	void DrawDebug();

	DS::FDSVehicleParams Params = DS::FDSVehicleParams::MakeBoxCar();
	DS::FDSVehicleInputs Inputs;
	DS::FDSVehicleState LatestState;
	bool bHasState = false;
	TArray<DS::FDSVehicleState> History;

	FDSVehicleSimCallback* Callback = nullptr;
	std::shared_ptr<DS::FDSTelemetryRing> TelemetryRing;
	std::shared_ptr<const FDSSurfaceLookup> SurfaceLookup; // immutable once built: shared with the physics thread
	TSharedPtr<DS::Debug::FSlipGraph> SlipGraph; // shared: deleter bound where the type is complete
	TSharedPtr<DS::Debug::FTyrePanel> TyrePanel;
	TArray<DS::FDSTyreEdit> PendingTyreEdits;
	TArray<DS::FDSFuelEdit> PendingFuelEdits;
	uint32 TyreEditBatch = 0;
};
