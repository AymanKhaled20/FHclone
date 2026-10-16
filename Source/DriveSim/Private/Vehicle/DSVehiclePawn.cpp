#include "Vehicle/DSVehiclePawn.h"

#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Components/DSTelemetryRecorder.h"
#include "Components/DSVehicleSimComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Data/DSVehicleDefinition.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "InputCoreTypes.h"
#include "Sim/DSUnits.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	constexpr double CmPerM = 100.0;
	FVector ToUE(const DS::FVec3d& V) { return FVector(V.X, V.Y, V.Z) * CmPerM; }
}

ADSVehiclePawn::ADSVehiclePawn()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PostPhysics;

	static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeMesh(TEXT("/Engine/BasicShapes/Cube.Cube"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> CylinderMesh(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	// Hero car reference data (Tools/Editor/scripts/import_vehicle_json.py); the box car is the fallback.
	static ConstructorHelpers::FObjectFinder<UDSVehicleDefinition> HeroCar(TEXT("/Game/DriveSim/Vehicles/DA_Porsche911Carrera992_2.DA_Porsche911Carrera992_2"));

	const DS::FDSVehicleParams Params = DS::FDSVehicleParams::MakeBoxCar();
	const DS::FVec3d& Half = Params.Chassis.CollisionHalfExtent;

	Chassis = CreateDefaultSubobject<UBoxComponent>(TEXT("Chassis"));
	Chassis->SetBoxExtent(ToUE(Half));
	Chassis->SetCollisionProfileName(UCollisionProfile::PhysicsActor_ProfileName);
	Chassis->SetSimulatePhysics(true);
	Chassis->BodyInstance.bUseCCD = true;
	Chassis->SetHiddenInGame(true);
	SetRootComponent(Chassis);

	Body = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Body"));
	Body->SetupAttachment(Chassis);
	Body->SetStaticMesh(CubeMesh.Object);
	Body->SetRelativeScale3D(ToUE(Half) / 50.0); // the engine cube is 100 cm across
	Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);

	for (int32 i = 0; i < DS::NumWheels; ++i)
	{
		UStaticMeshComponent* Wheel = CreateDefaultSubobject<UStaticMeshComponent>(*FString::Printf(TEXT("Wheel%d"), i));
		Wheel->SetupAttachment(Chassis);
		Wheel->SetStaticMesh(CylinderMesh.Object);
		Wheel->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		WheelMeshes[i] = Wheel;
	}

	Sim = CreateDefaultSubobject<UDSVehicleSimComponent>(TEXT("Sim"));
	if (HeroCar.Succeeded())
	{
		Sim->SetDefinition(HeroCar.Object);
	}
	else
	{
		Sim->SetParams(Params);
	}
	Telemetry = CreateDefaultSubobject<UDSTelemetryRecorder>(TEXT("Telemetry"));

	CameraArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("CameraArm"));
	CameraArm->SetupAttachment(Chassis);
	CameraArm->TargetArmLength = 650.f;
	CameraArm->SocketOffset = FVector(0.f, 0.f, 150.f);
	CameraArm->SetRelativeRotation(FRotator(-10.f, 0.f, 0.f));
	CameraArm->bInheritPitch = false;
	CameraArm->bInheritRoll = false;
	CameraArm->bEnableCameraLag = true;
	CameraArm->bEnableCameraRotationLag = true;
	CameraArm->CameraRotationLagSpeed = 6.f;
	CameraArm->bDoCollisionTest = false;

	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(CameraArm, USpringArmComponent::SocketName);
	Camera->SetFieldOfView(75.f);

	AutoPossessPlayer = EAutoReceiveInput::Disabled;
}

void ADSVehiclePawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (bKeyboardDriving)
	{
		UpdateKeyboardInputs(DeltaSeconds);
	}
	UpdateWheelVisuals();
}

void ADSVehiclePawn::UpdateKeyboardInputs(float DeltaSeconds)
{
	const APlayerController* PC = Cast<APlayerController>(GetController());
	if (!PC) { return; }

	const bool bUp = PC->IsInputKeyDown(EKeys::W) || PC->IsInputKeyDown(EKeys::Up);
	const bool bDown = PC->IsInputKeyDown(EKeys::S) || PC->IsInputKeyDown(EKeys::Down);
	const bool bLeft = PC->IsInputKeyDown(EKeys::A) || PC->IsInputKeyDown(EKeys::Left);
	const bool bRight = PC->IsInputKeyDown(EKeys::D) || PC->IsInputKeyDown(EKeys::Right);

	// Steering ramps in over ~0.4 s and recentres faster, like a keyboard filter in any driving game.
	const float SteerTarget = (bRight ? 1.f : 0.f) - (bLeft ? 1.f : 0.f);
	const float Rate = FMath::IsNearlyZero(SteerTarget) ? 4.f : 2.5f;
	SteerSmoothed = FMath::FInterpConstantTo(SteerSmoothed, SteerTarget, DeltaSeconds, Rate);

	// Arcade-style reverse: hold brake at a standstill to back up, throttle at a standstill to go forward.
	const double ForwardSpeed = Sim->HasState()
		? DS::Dot(Sim->GetState().Chassis.LinearVelocity, Sim->GetState().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }))
		: 0.0;
	const bool bStopped = FMath::Abs(ForwardSpeed) < 0.5;
	if (bStopped && bDown && !bUp) { Gear = -1; }
	if (bStopped && bUp && !bDown) { Gear = 1; }

	DS::FDSVehicleInputs In;
	In.Gear = Gear;
	In.Steer = SteerSmoothed;
	In.Throttle = (Gear > 0 ? bUp : bDown) ? 1.0 : 0.0;
	In.Brake = (Gear > 0 ? bDown : bUp) ? 1.0 : 0.0;
	In.Handbrake = PC->IsInputKeyDown(EKeys::SpaceBar) ? 1.0 : 0.0;
	Sim->SetDriverInputs(In);
}

void ADSVehiclePawn::UpdateWheelVisuals()
{
	if (!Sim->HasState()) { return; }
	const DS::FDSVehicleParams& P = Sim->GetParams();
	const DS::FDSVehicleState& S = Sim->GetState();

	for (int32 i = 0; i < DS::NumWheels; ++i)
	{
		const DS::FDSWheelParams& WP = P.Wheels[i];
		const DS::FDSWheelState& W = S.Wheels[i];

		DS::FVec3d Centre = WP.Hardpoint;
		Centre.Z -= P.Suspension.RestLength - W.Compression;

		// Engine cylinder: 100 cm diameter along local Z. Roll it onto the axle (Y), then spin and steer.
		const FQuat Steer(FVector::UpVector, W.SteerAngle);
		const FQuat Spin(FVector::RightVector, W.SpinAngle);
		const FQuat ToAxle(FVector::ForwardVector, UE_HALF_PI);
		WheelMeshes[i]->SetRelativeLocationAndRotation(ToUE(Centre), Steer * Spin * ToAxle);
		WheelMeshes[i]->SetRelativeScale3D(FVector(WP.Radius * 2.0, WP.Radius * 2.0, WP.Width));
	}
}

double ADSVehiclePawn::FullExtensionHeight(const DS::FDSVehicleParams& P)
{
	double Lowest = 0.0;
	for (const DS::FDSWheelParams& W : P.Wheels)
	{
		Lowest = FMath::Min(Lowest, W.Hardpoint.Z - P.Suspension.RestLength - W.Radius);
	}
	return -Lowest;
}

void ADSVehiclePawn::PlaceOnGround(const FVector& GroundPoint, float YawDeg)
{
	const FVector Location = GroundPoint + FVector(0.0, 0.0, (FullExtensionHeight(Sim->GetParams()) + 0.02) * CmPerM);
	Chassis->SetWorldLocationAndRotation(Location, FRotator(0.f, YawDeg, 0.f), false, nullptr, ETeleportType::ResetPhysics);
	Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
	Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
	SteerSmoothed = 0.f;
	Gear = 1;
}
