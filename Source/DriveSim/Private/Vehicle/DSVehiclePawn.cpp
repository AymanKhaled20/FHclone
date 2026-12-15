#include "Vehicle/DSVehiclePawn.h"

#include "Audio/DSEngineAudio.h"
#include "Algo/AllOf.h"

#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Components/DSTelemetryRecorder.h"
#include "Components/DSVehicleSimComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Data/DSVehicleDefinition.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "Sound/SoundBase.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "DrawDebugHelpers.h"
#include "HAL/IConsoleManager.h"
#include "InputCoreTypes.h"
#include "Vehicle/DSPadMapping.h"
#include "Sim/DSUnits.h"
#include "Sim/DSVehicleSpec.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	constexpr double CmPerM = 100.0;
	FVector ToUE(const DS::FVec3d& V) { return FVector(V.X, V.Y, V.Z) * CmPerM; }

	TAutoConsoleVariable<int32> CVarGearbox(TEXT("ds.gearbox"), 0,
		TEXT("Gearbox: 0 PDK automatic (paddles take over for a few seconds), 1 PDK on the paddles, 2 H-pattern with a clutch pedal (M toggles 0 and 1)"));

	TAutoConsoleVariable<int32> CVarCamera(TEXT("ds.cam"), 0,
		TEXT("Vehicle camera: 0 chase, 1 side view (right), 2 close on the front-right wheel, 3 close on the rear-right wheel. Side views show the body as a wireframe so the wheels are visible."));
}

ADSVehiclePawn::ADSVehiclePawn()
{
	PrimaryActorTick.bCanEverTick = true;
	// Early in the frame, right after the sim component has pulled the new physics states (prerequisite in
	// BeginPlay): the visuals are placed before anything that follows them (camera arm, debug draw) ticks.
	PrimaryActorTick.TickGroup = TG_PrePhysics;

	static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeMesh(TEXT("/Engine/BasicShapes/Cube.Cube"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> CylinderMesh(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	// Hero car reference data (Tools/Editor/scripts/import_vehicle_json.py); the box car is the fallback.
	static ConstructorHelpers::FObjectFinder<UDSVehicleDefinition> HeroCar(TEXT("/Game/DriveSim/Vehicles/DA_Porsche911Carrera992_2.DA_Porsche911Carrera992_2"));
	// Its model (Tools/Editor/scripts/import_car_911.py): body, and per corner a wheel and a caliper, in the body frame.
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ModelBody(TEXT("/Game/DriveSim/Vehicles/Porsche911/SM_911_Body.SM_911_Body"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ModelWheelFL(TEXT("/Game/DriveSim/Vehicles/Porsche911/SM_911_Wheel_FL.SM_911_Wheel_FL"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ModelWheelFR(TEXT("/Game/DriveSim/Vehicles/Porsche911/SM_911_Wheel_FR.SM_911_Wheel_FR"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ModelWheelRL(TEXT("/Game/DriveSim/Vehicles/Porsche911/SM_911_Wheel_RL.SM_911_Wheel_RL"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ModelWheelRR(TEXT("/Game/DriveSim/Vehicles/Porsche911/SM_911_Wheel_RR.SM_911_Wheel_RR"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ModelCaliperFL(TEXT("/Game/DriveSim/Vehicles/Porsche911/SM_911_Caliper_FL.SM_911_Caliper_FL"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ModelCaliperFR(TEXT("/Game/DriveSim/Vehicles/Porsche911/SM_911_Caliper_FR.SM_911_Caliper_FR"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ModelCaliperRL(TEXT("/Game/DriveSim/Vehicles/Porsche911/SM_911_Caliper_RL.SM_911_Caliper_RL"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ModelCaliperRR(TEXT("/Game/DriveSim/Vehicles/Porsche911/SM_911_Caliper_RR.SM_911_Caliper_RR"));
	// The generated placeholder body (Tools/Editor/scripts/import_car_placeholder.py), if the model is missing.
	static ConstructorHelpers::FObjectFinder<UStaticMesh> HeroBody(TEXT("/Game/DriveSim/Vehicles/Meshes/SM_911_Placeholder.SM_911_Placeholder"));
	// The placeholder engine loops (Tools/Editor/scripts/import_engine_audio.py), at the engine speeds they were made at.
	static ConstructorHelpers::FObjectFinder<USoundBase> EngineLow(TEXT("/Game/DriveSim/Audio/engine_1100.engine_1100"));
	static ConstructorHelpers::FObjectFinder<USoundBase> EngineMid(TEXT("/Game/DriveSim/Audio/engine_3200.engine_3200"));
	static ConstructorHelpers::FObjectFinder<USoundBase> EngineHigh(TEXT("/Game/DriveSim/Audio/engine_6200.engine_6200"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> TyreMaterial(TEXT("/Game/DriveSim/Vehicles/Materials/MI_Car_Tyre.MI_Car_Tyre"));

	const DS::FDSVehicleParams Params = DS::FDSVehicleParams::MakeBoxCar();
	const DS::FVec3d& Half = Params.Chassis.CollisionHalfExtent;

	Chassis = CreateDefaultSubobject<UBoxComponent>(TEXT("Chassis"));
	Chassis->SetBoxExtent(ToUE(Half));
	Chassis->SetCollisionProfileName(UCollisionProfile::PhysicsActor_ProfileName);
	Chassis->SetSimulatePhysics(true);
	Chassis->BodyInstance.bUseCCD = true;
	Chassis->SetHiddenInGame(true);
	SetRootComponent(Chassis);

	// Attached for the editor and spawning, but placed in world space every frame.
	VisualRoot = CreateDefaultSubobject<USceneComponent>(TEXT("VisualRoot"));
	VisualRoot->SetupAttachment(Chassis);
	VisualRoot->SetUsingAbsoluteLocation(true);
	VisualRoot->SetUsingAbsoluteRotation(true);

	Body = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Body"));
	Body->SetupAttachment(VisualRoot);
	Body->SetStaticMesh(CubeMesh.Object);
	Body->SetRelativeScale3D(ToUE(Half) / 50.0); // the engine cube is 100 cm across
	Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);

	for (int32 i = 0; i < DS::NumWheels; ++i)
	{
		UStaticMeshComponent* Wheel = CreateDefaultSubobject<UStaticMeshComponent>(*FString::Printf(TEXT("Wheel%d"), i));
		Wheel->SetupAttachment(VisualRoot);
		Wheel->SetStaticMesh(CylinderMesh.Object);
		if (TyreMaterial.Succeeded()) { Wheel->SetMaterial(0, TyreMaterial.Object); }
		Wheel->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		WheelMeshes[i] = Wheel;

		UStaticMeshComponent* Caliper = CreateDefaultSubobject<UStaticMeshComponent>(*FString::Printf(TEXT("Caliper%d"), i));
		Caliper->SetupAttachment(VisualRoot);
		Caliper->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Caliper->SetVisibility(false);
		CaliperMeshes[i] = Caliper;
	}

	Sim = CreateDefaultSubobject<UDSVehicleSimComponent>(TEXT("Sim"));
	if (HeroCar.Succeeded())
	{
		Sim->SetDefinition(HeroCar.Object);
		const ConstructorHelpers::FObjectFinder<UStaticMesh>* Wheels[] = { &ModelWheelFL, &ModelWheelFR, &ModelWheelRL, &ModelWheelRR };
		const ConstructorHelpers::FObjectFinder<UStaticMesh>* Calipers[] = { &ModelCaliperFL, &ModelCaliperFR, &ModelCaliperRL, &ModelCaliperRR };
		const bool bModel = ModelBody.Succeeded()
			&& Algo::AllOf(Wheels, [](const auto* F) { return F->Succeeded(); })
			&& Algo::AllOf(Calipers, [](const auto* F) { return F->Succeeded(); });
		UStaticMesh* ShapedBody = bModel ? ModelBody.Object : (HeroBody.Succeeded() ? HeroBody.Object : nullptr);
		if (ShapedBody)
		{
			// Modelled in the body frame with the ground at z = 0: BeginPlay drops it to the sim's static ground.
			Body->SetStaticMesh(ShapedBody);
			Body->SetRelativeScale3D(FVector::OneVector);
			bShapedBody = true;
		}
		if (bModel)
		{
			for (int32 i = 0; i < DS::NumWheels; ++i)
			{
				WheelMeshes[i]->SetStaticMesh(Wheels[i]->Object);
				WheelMeshes[i]->EmptyOverrideMaterials(); // the model's own tyre and rim materials
				CaliperMeshes[i]->SetStaticMesh(Calipers[i]->Object);
				CaliperMeshes[i]->SetVisibility(true);
			}
			bModelWheels = true;
		}
	}
	else
	{
		Sim->SetParams(Params);
	}
	Telemetry = CreateDefaultSubobject<UDSTelemetryRecorder>(TEXT("Telemetry"));

	EngineAudio = CreateDefaultSubobject<UDSEngineAudioComponent>(TEXT("EngineAudio"));
	EngineAudio->SetupAttachment(VisualRoot);
	EngineAudio->SetRelativeLocation(FVector(-150.0, 0.0, 0.0)); // the engine sits behind the rear axle
	if (EngineLow.Succeeded() && EngineMid.Succeeded() && EngineHigh.Succeeded())
	{
		EngineAudio->Loops = { EngineLow.Object, EngineMid.Object, EngineHigh.Object };
		EngineAudio->LoopRpm = { 1100.f, 3200.f, 6200.f };
	}

	CameraArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("CameraArm"));
	CameraArm->SetupAttachment(VisualRoot);
	CameraArm->TargetArmLength = 650.f;
	CameraArm->SocketOffset = FVector(0.f, 0.f, 150.f);
	CameraArm->SetRelativeRotation(FRotator(-10.f, 0.f, 0.f));
	CameraArm->bInheritPitch = false;
	CameraArm->bInheritRoll = false;
	// Positional lag is done in UpdateChaseCamera instead (frame-rate exact); the arm keeps its rotation lag.
	CameraArm->bEnableCameraLag = false;
	CameraArm->SetUsingAbsoluteLocation(true); // chase camera (mode 0) at start
	CameraArm->bEnableCameraRotationLag = true;
	CameraArm->CameraRotationLagSpeed = 6.f;
	CameraArm->bUseCameraLagSubstepping = true;
	CameraArm->CameraLagMaxTimeStep = 1.f / 200.f;
	CameraArm->bDoCollisionTest = false;

	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(CameraArm, USpringArmComponent::SocketName);
	Camera->SetFieldOfView(75.f);

	AutoPossessPlayer = EAutoReceiveInput::Disabled;
}

void ADSVehiclePawn::BeginPlay()
{
	Super::BeginPlay();
	// The camera arm follows the visual pose, so it must tick after this pawn has placed it.
	CameraArm->PrimaryComponentTick.AddPrerequisite(this, PrimaryActorTick);
	AddTickPrerequisiteComponent(Sim);
	VisualRoot->SetWorldTransform(Chassis->GetComponentTransform());
	if (bShapedBody) { Body->SetRelativeLocation(FVector(0.0, 0.0, DS::StaticGroundZ(Sim->GetParams()) * CmPerM)); }
	if (bModelWheels)
	{
		// Fit each model wheel to the sim's tyre: its bounds' half-height is the modelled tyre radius.
		for (int32 i = 0; i < DS::NumWheels; ++i)
		{
			const double ModelRadiusCm = WheelMeshes[i]->GetStaticMesh()->GetBounds().BoxExtent.Z;
			ModelWheelScale[i] = ModelRadiusCm > 1.0 ? Sim->GetParams().Wheels[i].Radius * CmPerM / ModelRadiusCm : 1.0;
			WheelMeshes[i]->SetRelativeScale3D(FVector(ModelWheelScale[i]));
		}
	}
}

void ADSVehiclePawn::UpdateChaseCamera(float DeltaSeconds)
{
	if (CameraMode != 0) { bCameraPivotValid = false; return; }
	// First-order lag of the arm's pivot behind the car, solved exactly for a target that moves steadily through the
	// frame: x = T1 - v/k + (x0 - T0 + v/k) e^(-k dt). The engine's own lag blends per update, so its result depends on
	// the frame length and uneven frames make the camera surge and sag; this is the same at any frame rate.
	const FVector Target = VisualRoot->GetComponentLocation();
	const double Dt = DeltaSeconds;
	if (!bCameraPivotValid || Dt <= 0.0 || FVector::Dist(Target, CameraPivotTarget) > 1000.0)
	{
		CameraPivot = Target;
	}
	else
	{
		const FVector V = (Target - CameraPivotTarget) / Dt;
		CameraPivot = Target - V / CameraLagRate + (CameraPivot - CameraPivotTarget + V / CameraLagRate) * FMath::Exp(-CameraLagRate * Dt);
	}
	CameraPivotTarget = Target;
	bCameraPivotValid = true;
	CameraArm->SetWorldLocation(CameraPivot);
}

void ADSVehiclePawn::UpdateVisualPose(float DeltaSeconds)
{
	FTransform Pose;
	if (!Sim->AdvanceRenderPose(DeltaSeconds, Pose)) { Pose = Chassis->GetComponentTransform(); }
	VisualRoot->SetWorldLocationAndRotation(Pose.GetLocation(), Pose.GetRotation());
}

void ADSVehiclePawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (bKeyboardDriving)
	{
		UpdateDriverInputs(DeltaSeconds);
	}
	UpdateVisualPose(DeltaSeconds);
	UpdateWheelVisuals();
	UpdateCameraMode();
	UpdateChaseCamera(DeltaSeconds);
#if ENABLE_DRAW_DEBUG
	if (CameraMode != 0)
	{
		DrawDebugBox(GetWorld(), VisualRoot->GetComponentLocation(), Chassis->GetScaledBoxExtent(), VisualRoot->GetComponentQuat(),
			FColor(40, 40, 40), false, -1.f, 0, 1.5f);
	}
#endif
}

void ADSVehiclePawn::UpdateCameraMode()
{
	const int32 Mode = FMath::Clamp(CVarCamera.GetValueOnGameThread(), 0, 3);
	if (Mode == CameraMode) { return; }
	CameraMode = Mode;
	// The chase camera's pivot is placed in world space (UpdateChaseCamera); side views ride on the body.
	CameraArm->SetUsingAbsoluteLocation(Mode == 0);
	// Side views: the body box is as wide as the track and would hide the wheels; motion blur smears them.
	Body->SetVisibility(Mode == 0);
	Camera->PostProcessSettings.bOverride_MotionBlurAmount = Mode != 0;
	Camera->PostProcessSettings.MotionBlurAmount = 0.f;
	const DS::FDSVehicleParams& P = Sim->GetParams();
	if (Mode == 0)
	{
		CameraArm->SetRelativeLocation(FVector::ZeroVector);
		CameraArm->SetRelativeRotation(FRotator(-10.f, 0.f, 0.f));
		CameraArm->TargetArmLength = 650.f;
		CameraArm->SocketOffset = FVector(0.f, 0.f, 150.f);
		CameraArm->bEnableCameraRotationLag = true;
		return;
	}
	// Side views: level with the axles, looking at the car's right side, following its yaw but not its
	// pitch or roll, so body motion and wheel travel show against the horizon.
	const double WheelX = Mode == 2 ? P.Wheels[DS::FR].Hardpoint.X : (Mode == 3 ? P.Wheels[DS::RR].Hardpoint.X : 0.0);
	CameraArm->SetRelativeLocation(FVector(WheelX * CmPerM, 0.f, -20.f));
	CameraArm->SetRelativeRotation(FRotator(-3.f, -90.f, 0.f));
	CameraArm->TargetArmLength = Mode == 1 ? 700.f : 300.f;
	CameraArm->SocketOffset = FVector::ZeroVector;
	CameraArm->bEnableCameraRotationLag = false;
}

void ADSVehiclePawn::UpdateDriverInputs(float DeltaSeconds)
{
	APlayerController* PC = Cast<APlayerController>(GetController());
	if (!PC) { return; }

	// Keyboard: WASD or arrows, Space for the handbrake.
	const bool bKeyUp = PC->IsInputKeyDown(EKeys::W) || PC->IsInputKeyDown(EKeys::Up);
	const bool bKeyDown = PC->IsInputKeyDown(EKeys::S) || PC->IsInputKeyDown(EKeys::Down);
	const bool bKeyLeft = PC->IsInputKeyDown(EKeys::A) || PC->IsInputKeyDown(EKeys::Left);
	const bool bKeyRight = PC->IsInputKeyDown(EKeys::D) || PC->IsInputKeyDown(EKeys::Right);

	// Steering ramps in over ~0.4 s and recentres faster, like a keyboard filter in any driving game.
	const float KeySteerTarget = (bKeyRight ? 1.f : 0.f) - (bKeyLeft ? 1.f : 0.f);
	const float Rate = FMath::IsNearlyZero(KeySteerTarget) ? 4.f : 2.5f;
	SteerSmoothed = FMath::FInterpConstantTo(SteerSmoothed, KeySteerTarget, DeltaSeconds, Rate);

	const double ForwardSpeed = Sim->HasState()
		? DS::Dot(Sim->GetState().Chassis.LinearVelocity, Sim->GetState().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }))
		: 0.0;

	// Gamepad (XInput layout): left stick steers, right trigger accelerates, left trigger brakes, A is the
	// handbrake, Y cycles the camera. Both devices work at once; the larger request wins.
	const DS::Pad::FPadTuning Tuning;
	const float PadSteer = DS::Pad::ShapeStick(PC->GetInputAnalogKeyState(EKeys::Gamepad_LeftX), Tuning)
		* DS::Pad::SteerSpeedScale(static_cast<float>(FMath::Abs(ForwardSpeed)), Tuning);
	// A light filter takes the edge off stick flicks without adding noticeable lag (~50 ms).
	PadSteerSmoothed = FMath::FInterpTo(PadSteerSmoothed, PadSteer, DeltaSeconds, 20.f);
	const float PadUp = DS::Pad::ShapeTrigger(PC->GetInputAnalogKeyState(EKeys::Gamepad_RightTriggerAxis), Tuning);
	const float PadDown = DS::Pad::ShapeTrigger(PC->GetInputAnalogKeyState(EKeys::Gamepad_LeftTriggerAxis), Tuning);
	if (PC->WasInputKeyJustPressed(EKeys::Gamepad_FaceButton_Top))
	{
		CVarCamera->Set((CVarCamera.GetValueOnGameThread() + 1) % 4, ECVF_SetByConsole);
	}

	const float Up = FMath::Max(bKeyUp ? 1.f : 0.f, PadUp);
	const float Down = FMath::Max(bKeyDown ? 1.f : 0.f, PadDown);

	// Gearbox: E/Q or the bumpers are the paddles, M toggles automatic and paddles. The H-pattern (ds.gearbox 2)
	// takes 1-8, 0 for neutral and R on the keyboard, with Left Shift as the clutch pedal.
	// (M leaves the H-pattern alone: a wheel user must not lose the lever to a stray key.)
	if (PC->WasInputKeyJustPressed(EKeys::M) && CVarGearbox.GetValueOnGameThread() != 2)
	{
		CVarGearbox->Set(CVarGearbox.GetValueOnGameThread() == 1 ? 0 : 1, ECVF_SetByConsole);
	}
	const int32 Mode = FMath::Clamp(CVarGearbox.GetValueOnGameThread(), 0, 2);
	if (PC->WasInputKeyJustPressed(EKeys::E) || PC->WasInputKeyJustPressed(EKeys::Gamepad_RightShoulder)) { ++ShiftUps; }
	if (PC->WasInputKeyJustPressed(EKeys::Q) || PC->WasInputKeyJustPressed(EKeys::Gamepad_LeftShoulder)) { ++ShiftDowns; }
	const FKey LeverKeys[] = { EKeys::Zero, EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four, EKeys::Five, EKeys::Six, EKeys::Seven, EKeys::Eight };
	for (int32 k = 0; k < UE_ARRAY_COUNT(LeverKeys); ++k)
	{
		if (PC->WasInputKeyJustPressed(LeverKeys[k])) { HGear = k; }
	}
	if (PC->WasInputKeyJustPressed(EKeys::R)) { HGear = -1; }
	// The keyboard clutch goes down quickly and comes up over about 0.4 s, so a launch is possible.
	const float ClutchTarget = PC->IsInputKeyDown(EKeys::LeftShift) ? 1.f : 0.f;
	ClutchSmoothed = FMath::FInterpConstantTo(ClutchSmoothed, ClutchTarget, DeltaSeconds, ClutchTarget > ClutchSmoothed ? 8.f : 2.5f);

	// Arcade-style reverse on the PDK: hold brake at a standstill to back up, throttle at a standstill to go forward.
	const bool bStopped = FMath::Abs(ForwardSpeed) < 0.5;
	if (bStopped && Down > 0.1f && Up <= 0.1f) { Gear = -1; }
	if (bStopped && Up > 0.1f && Down <= 0.1f) { Gear = 1; }
	const bool bReversing = Mode != 2 && Gear < 0;

	DS::FDSVehicleInputs In;
	In.GearboxMode = static_cast<uint8>(Mode);
	In.Gear = Mode == 2 ? HGear : Gear;
	In.ShiftUps = ShiftUps;
	In.ShiftDowns = ShiftDowns;
	In.Clutch = Mode == 2 ? ClutchSmoothed : 0.0;
	In.Steer = FMath::Clamp(SteerSmoothed + PadSteerSmoothed, -1.f, 1.f);
	In.Throttle = bReversing ? Down : Up;
	In.Brake = bReversing ? Up : Down;
	In.Handbrake = PC->IsInputKeyDown(EKeys::SpaceBar) || PC->IsInputKeyDown(EKeys::Gamepad_FaceButton_Bottom) ? 1.0 : 0.0;
	Sim->SetDriverInputs(In);
}

void ADSVehiclePawn::UpdateWheelVisuals()
{
	if (!Sim->HasState()) { return; }
	const DS::FDSVehicleParams& P = Sim->GetParams();
	const DS::FDSVehicleState& S = Sim->GetRenderState();

	for (int32 i = 0; i < DS::NumWheels; ++i)
	{
		const DS::FDSWheelParams& WP = P.Wheels[i];
		const DS::FDSWheelState& W = S.Wheels[i];

		DS::FVec3d Centre = WP.Hardpoint;
		Centre.Z -= P.Suspension[i / 2].RestLength - W.Compression;

		const FQuat Steer(FVector::UpVector, W.SteerAngle);
		const FQuat Spin(FVector::RightVector, W.SpinAngle);
		if (bModelWheels)
		{
			// The model's wheel already has its axle along Y and its pivot at the wheel centre.
			WheelMeshes[i]->SetRelativeLocationAndRotation(ToUE(Centre), Steer * Spin);
			CaliperMeshes[i]->SetRelativeLocationAndRotation(ToUE(Centre), Steer);
		}
		else
		{
			// Engine cylinder: 100 cm diameter along local Z. Roll it onto the axle (Y), then spin and steer.
			const FQuat ToAxle(FVector::ForwardVector, UE_HALF_PI);
			WheelMeshes[i]->SetRelativeLocationAndRotation(ToUE(Centre), Steer * Spin * ToAxle);
			WheelMeshes[i]->SetRelativeScale3D(FVector(WP.Radius * 2.0, WP.Radius * 2.0, WP.Width));
		}
	}
}

double ADSVehiclePawn::FullExtensionHeight(const DS::FDSVehicleParams& P)
{
	double Lowest = 0.0;
	for (int32 i = 0; i < DS::NumWheels; ++i)
	{
		const DS::FDSWheelParams& W = P.Wheels[i];
		Lowest = FMath::Min(Lowest, W.Hardpoint.Z - P.Suspension[i / 2].RestLength - W.Radius);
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
	PadSteerSmoothed = 0.f;
	Gear = 1;
}
