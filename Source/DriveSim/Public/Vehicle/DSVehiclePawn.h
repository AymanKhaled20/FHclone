#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "Sim/DSVehicleParams.h"
#include "DSVehiclePawn.generated.h"

class UBoxComponent;
class UCameraComponent;
class USpringArmComponent;
class UStaticMeshComponent;
class UDSEngineAudioComponent;
class UDSTelemetryRecorder;
class UDSVehicleSimComponent;

// Phase 2 box-car: a physics-simulating box chassis driven by UDSVehicleSimComponent, with visual wheels
// placed from the sim state. Keyboard and gamepad driving here is a stand-in until Enhanced Input in Phase 9.
UCLASS()
class DRIVESIM_API ADSVehiclePawn : public APawn
{
	GENERATED_BODY()

public:
	ADSVehiclePawn();

	virtual void Tick(float DeltaSeconds) override;
	virtual void BeginPlay() override;

	UDSVehicleSimComponent* GetSim() const { return Sim; }
	USceneComponent* GetVisualRoot() const { return VisualRoot; }
	UDSTelemetryRecorder* GetTelemetry() const { return Telemetry; }
	UStaticMeshComponent* GetBodyMesh() const { return Body; }
	UStaticMeshComponent* GetWheelMesh(int32 Wheel) const { return WheelMeshes[Wheel]; }
	// The car model's own wheels are in use (not the scaled engine cylinders).
	bool UsesModelWheels() const { return bModelWheels; }

	// Places the car with its wheels just touching GroundPoint (cm, world), facing YawDeg, at rest.
	void PlaceOnGround(const FVector& GroundPoint, float YawDeg);

	// Height of the body origin above flat ground with the suspension fully extended (m).
	static double FullExtensionHeight(const DS::FDSVehicleParams& P);

	// When false, inputs are set by code (tests, robot drivers) instead of the keyboard.
	UPROPERTY(EditAnywhere, Category = "DriveSim|Vehicle")
	bool bKeyboardDriving = true;

protected:
	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<UBoxComponent> Chassis;

	// What the player sees: follows the sim's interpolated pose, not the physics body (see AdvanceRenderPose).
	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<USceneComponent> VisualRoot;

	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<UStaticMeshComponent> Body;

	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<UStaticMeshComponent> WheelMeshes[DS::NumWheels];

	// Brake calipers: they follow the wheel centre and its steering, but do not spin. Hidden without the car model.
	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<UStaticMeshComponent> CaliperMeshes[DS::NumWheels];

	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<UDSEngineAudioComponent> EngineAudio;

	// The body is the hero car's model or shaped placeholder, not the box (placed at the static ground height in BeginPlay).
	bool bShapedBody = false;

	// The wheels are the car model's own (pivot at the wheel centre, axle along Y), not the scaled engine cylinder.
	bool bModelWheels = false;

	// Per wheel: the sim's tyre radius over the model wheel's, so the drawn tyre touches the road the sim drives on.
	double ModelWheelScale[DS::NumWheels] = { 1.0, 1.0, 1.0, 1.0 };

	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<UDSVehicleSimComponent> Sim;

	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Vehicle")
	TObjectPtr<UDSTelemetryRecorder> Telemetry;

	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Camera")
	TObjectPtr<USpringArmComponent> CameraArm;

	UPROPERTY(VisibleAnywhere, Category = "DriveSim|Camera")
	TObjectPtr<UCameraComponent> Camera;

private:
	void UpdateDriverInputs(float DeltaSeconds);
	void UpdateWheelVisuals();
	void UpdateVisualPose(float DeltaSeconds);
	void UpdateChaseCamera(float DeltaSeconds);
	void UpdateCameraMode();

	float SteerSmoothed = 0.f;     // keyboard steering after its ramp
	float PadSteerSmoothed = 0.f;  // gamepad steering after shaping
	int32 Gear = 1;                // PDK selector: 1 drive, -1 reverse
	int32 HGear = 0;               // H-pattern lever
	int32 ShiftUps = 0;            // paddle presses so far
	int32 ShiftDowns = 0;
	float ClutchSmoothed = 0.f;    // keyboard clutch pedal after its ramp
	int32 CameraMode = 0;
	static constexpr double CameraLagRate = 10.0; // 1/s: the chase camera trails the car by speed / rate
	FVector CameraPivot = FVector::ZeroVector;
	FVector CameraPivotTarget = FVector::ZeroVector;
	bool bCameraPivotValid = false;
};
