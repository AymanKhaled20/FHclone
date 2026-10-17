#include "Testing/DSTestDriver.h"

#include "Components/DSTelemetryRecorder.h"
#include "Components/DSVehicleSimComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

DEFINE_LOG_CATEGORY_STATIC(LogDSRobot, Log, All);

namespace
{
	using namespace DS::Robot;

	double Num(const TSharedPtr<FJsonObject>& O, const TCHAR* Key, double Default)
	{
		double V = Default;
		return (O.IsValid() && O->TryGetNumberField(Key, V)) ? V : Default;
	}

	bool ParsePhase(const TSharedPtr<FJsonObject>& J, FPhase& P, FString& Err)
	{
		P.Name = TCHAR_TO_UTF8(*J->GetStringField(TEXT("name")));
		J->TryGetBoolField(TEXT("measure"), P.bMeasure);

		FString SteerStr;
		const TSharedPtr<FJsonObject>* SteerObj = nullptr;
		if (J->TryGetStringField(TEXT("steer"), SteerStr))
		{
			if (SteerStr == TEXT("path")) { P.Steer = FPhase::ESteer::Path; }
			else if (SteerStr == TEXT("zero")) { P.Steer = FPhase::ESteer::Zero; }
			else { Err = FString::Printf(TEXT("phase '%hs': unknown steer '%s'"), P.Name.c_str(), *SteerStr); return false; }
		}
		else if (J->TryGetObjectField(TEXT("steer"), SteerObj))
		{
			P.Steer = FPhase::ESteer::Pattern;
			double A = 0.0;
			if ((*SteerObj)->TryGetNumberField(TEXT("step"), A))
			{
				P.Pattern.Type = FSteerPattern::EType::Step;
				P.Pattern.Amplitude = A;
				P.Pattern.RiseTime = Num(*SteerObj, TEXT("rise_s"), 0.1);
			}
			else if ((*SteerObj)->TryGetNumberField(TEXT("sine_dwell"), A))
			{
				P.Pattern.Type = FSteerPattern::EType::SineDwell;
				P.Pattern.Amplitude = A;
				P.Pattern.FreqHz = Num(*SteerObj, TEXT("freq_hz"), 0.7);
				P.Pattern.Dwell = Num(*SteerObj, TEXT("dwell_s"), 0.5);
			}
			else { Err = FString::Printf(TEXT("phase '%hs': unknown steer pattern"), P.Name.c_str()); return false; }
		}

		const TSharedPtr<FJsonObject>* Drive = nullptr;
		if (J->TryGetObjectField(TEXT("drive"), Drive))
		{
			double V = 0.0;
			bool B = false;
			if ((*Drive)->TryGetNumberField(TEXT("hold_kmh"), V)) { P.Drive = FPhase::EDrive::HoldSpeed; P.DriveValue = V; }
			else if ((*Drive)->TryGetNumberField(TEXT("throttle"), V)) { P.Drive = FPhase::EDrive::Throttle; P.DriveValue = V; }
			else if ((*Drive)->TryGetNumberField(TEXT("brake"), V)) { P.Drive = FPhase::EDrive::Brake; P.DriveValue = V; }
			else if ((*Drive)->TryGetBoolField(TEXT("coast"), B) && B) { P.Drive = FPhase::EDrive::Coast; }
			else if ((*Drive)->TryGetBoolField(TEXT("throttle_hold"), B) && B) { P.Drive = FPhase::EDrive::KeepThrottle; }
			else { Err = FString::Printf(TEXT("phase '%hs': unknown drive"), P.Name.c_str()); return false; }
		}

		const TSharedPtr<FJsonObject>* Until = nullptr;
		if (!J->TryGetObjectField(TEXT("until"), Until))
		{
			Err = FString::Printf(TEXT("phase '%hs' has no 'until'"), P.Name.c_str());
			return false;
		}
		P.UntilTime = Num(*Until, TEXT("time_s"), -1.0);
		P.UntilSpeedAboveKmh = Num(*Until, TEXT("speed_kmh_above"), -1.0);
		P.UntilSpeedBelowKmh = Num(*Until, TEXT("speed_kmh_below"), -1.0);
		P.UntilDistance = Num(*Until, TEXT("distance_m"), -1.0);
		P.UntilLaps = Num(*Until, TEXT("laps"), -1.0);
		return true;
	}

	TAutoConsoleVariable<int32> CVarRobotSettle(TEXT("ds.robot.settle"), 1, TEXT("Seconds the car settles after a robot teleport."));
	TAutoConsoleVariable<int32> CVarRobotRecord(TEXT("ds.robot.record"), 0,
		TEXT("1: record physics telemetry (Saved/Telemetry/<time>_robot_<name>.dstl) for every robot run."));
}

UDSTestDriver::UDSTestDriver()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

FString UDSTestDriver::ManoeuvreDir()
{
	return FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectDir(), TEXT("Tools/Tests/manoeuvres")));
}

TArray<FString> UDSTestDriver::ListManoeuvres()
{
	TArray<FString> Files;
	IFileManager::Get().FindFiles(Files, *FPaths::Combine(ManoeuvreDir(), TEXT("*.json")), true, false);
	for (FString& F : Files) { F = FPaths::GetBaseFilename(F); }
	Files.Sort();
	return Files;
}

bool UDSTestDriver::LoadManoeuvre(const FString& NameOrPath, FManoeuvre& Out, FString& OutError)
{
	const FString Path = FPaths::FileExists(NameOrPath) ? NameOrPath : FPaths::Combine(ManoeuvreDir(), NameOrPath + TEXT(".json"));
	FString Text;
	if (!FFileHelper::LoadFileToString(Text, *Path))
	{
		OutError = FString::Printf(TEXT("cannot read %s"), *Path);
		return false;
	}
	TSharedPtr<FJsonObject> J;
	if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), J) || !J.IsValid())
	{
		OutError = FString::Printf(TEXT("%s is not valid JSON"), *Path);
		return false;
	}

	Out = FManoeuvre();
	Out.Name = TCHAR_TO_UTF8(*J->GetStringField(TEXT("name")));
	Out.Description = TCHAR_TO_UTF8(*J->GetStringField(TEXT("description")));
	const TSharedPtr<FJsonObject> Start = J->GetObjectField(TEXT("start"));
	Out.Start = { Num(Start, TEXT("x"), 0.0), Num(Start, TEXT("y"), 0.0) };
	Out.StartYaw = FMath::DegreesToRadians(Num(Start, TEXT("yaw_deg"), 0.0));

	const TSharedPtr<FJsonObject> PathJ = J->GetObjectField(TEXT("path"));
	std::vector<FVec2> Points;
	for (const TSharedPtr<FJsonValue>& V : PathJ->GetArrayField(TEXT("points")))
	{
		const TArray<TSharedPtr<FJsonValue>>& XY = V->AsArray();
		if (XY.Num() != 2) { OutError = TEXT("path points must be [x, y]"); return false; }
		Points.push_back({ XY[0]->AsNumber(), XY[1]->AsNumber() });
	}
	if (Points.size() < 2) { OutError = TEXT("path needs at least two points"); return false; }
	Out.Path = FPath(std::move(Points), PathJ->GetBoolField(TEXT("closed")));

	for (const TSharedPtr<FJsonValue>& V : J->GetArrayField(TEXT("phases")))
	{
		FPhase P;
		if (!ParsePhase(V->AsObject(), P, OutError)) { return false; }
		Out.Phases.push_back(P);
	}

	const TSharedPtr<FJsonObject> Limits = J->GetObjectField(TEXT("limits"));
	Out.MaxLateralError = Num(Limits, TEXT("max_lateral_error_m"), Out.MaxLateralError);
	Out.MaxRmsLateralError = Num(Limits, TEXT("max_rms_lateral_error_m"), -1.0);
	Out.MaxDuration = Num(Limits, TEXT("max_duration_s"), Out.MaxDuration);
	const TSharedPtr<FJsonObject>* Bounds = nullptr;
	if (Limits->TryGetObjectField(TEXT("bounds"), Bounds))
	{
		const TArray<TSharedPtr<FJsonValue>>& X = (*Bounds)->GetArrayField(TEXT("x"));
		const TArray<TSharedPtr<FJsonValue>>& Y = (*Bounds)->GetArrayField(TEXT("y"));
		Out.bHasBounds = X.Num() == 2 && Y.Num() == 2;
		if (Out.bHasBounds)
		{
			Out.BoundsMin = { X[0]->AsNumber(), Y[0]->AsNumber() };
			Out.BoundsMax = { X[1]->AsNumber(), Y[1]->AsNumber() };
		}
	}
	return true;
}

ADSVehiclePawn* UDSTestDriver::GetPawn() const
{
	return Cast<ADSVehiclePawn>(GetOwner());
}

void UDSTestDriver::TeleportToStart(const FManoeuvre& M)
{
	ADSVehiclePawn* Pawn = GetPawn();
	FVector Ground(M.Start.X * 100.0, M.Start.Y * 100.0, 0.0);
	FHitResult Hit;
	FCollisionQueryParams Params(SCENE_QUERY_STAT(DSRobotStart), false, Pawn);
	if (GetWorld()->LineTraceSingleByChannel(Hit, Ground + FVector(0, 0, 5000), Ground - FVector(0, 0, 5000), ECC_WorldDynamic, Params))
	{
		Ground = Hit.ImpactPoint;
	}
	Pawn->PlaceOnGround(Ground, FMath::RadiansToDegrees(M.StartYaw));
}

void UDSTestDriver::Start(const FManoeuvre& Manoeuvre, bool bTeleport)
{
	ADSVehiclePawn* Pawn = GetPawn();
	if (!Pawn) { UE_LOG(LogDSRobot, Error, TEXT("UDSTestDriver needs an ADSVehiclePawn owner")); return; }
	const DS::FDSVehicleParams& P = Pawn->GetSim()->GetParams();
	const double Wheelbase = P.Wheels[DS::FL].Hardpoint.X - P.Wheels[DS::RL].Hardpoint.X;
	StopTelemetry();
	Runner = MakeUnique<FManoeuvreRunner>(Manoeuvre, Wheelbase, P.Steering.MaxWheelAngle);
	bReported = false;
	bRunStarted = false;
	if (!bRestoreKeyboard && Pawn->bKeyboardDriving)
	{
		bRestoreKeyboard = true;
		Pawn->bKeyboardDriving = false;
	}
	SettleUntil = -1.0;
	if (bTeleport)
	{
		TeleportToStart(Manoeuvre);
		SettleUntil = (Pawn->GetSim()->HasState() ? Pawn->GetSim()->GetState().SimTime : 0.0) + CVarRobotSettle.GetValueOnGameThread();
	}
	UE_LOG(LogDSRobot, Log, TEXT("robot: start '%hs' - %hs"), Manoeuvre.Name.c_str(), Manoeuvre.Description.c_str());
}

void UDSTestDriver::StartQueue(const TArray<FString>& Names)
{
	Queue = Names;
	StartNextQueued();
}

bool UDSTestDriver::StartNextQueued()
{
	while (Queue.Num() > 0)
	{
		const FString Name = Queue[0];
		Queue.RemoveAt(0);
		FManoeuvre M;
		FString Err;
		if (LoadManoeuvre(Name, M, Err))
		{
			Start(M, true);
			return true;
		}
		UE_LOG(LogDSRobot, Error, TEXT("robot: %s"), *Err);
	}
	return false;
}

void UDSTestDriver::StopTelemetry()
{
	ADSVehiclePawn* Pawn = GetPawn();
	if (bRecording && Pawn && Pawn->GetTelemetry()) { Pawn->GetTelemetry()->StopRecording(); }
	bRecording = false;
}

void UDSTestDriver::Stop()
{
	StopTelemetry();
	Queue.Reset();
	Runner.Reset();
	if (ADSVehiclePawn* Pawn = GetPawn())
	{
		DS::FDSVehicleInputs In;
		In.Brake = 1.0;
		Pawn->GetSim()->SetDriverInputs(In);
		if (bRestoreKeyboard) { Pawn->bKeyboardDriving = true; }
	}
	bRestoreKeyboard = false;
}

void UDSTestDriver::OnFinished()
{
	StopTelemetry();
	const FResult& R = Runner->GetResult();
	const FString Line = FString::Printf(TEXT("robot: '%hs' %s in %.1f s - max lateral %.2f m, RMS %.3f m, top %.0f km/h, %.0f m%s%hs"),
		Runner->GetManoeuvre().Name.c_str(), R.bPassed ? TEXT("PASSED") : TEXT("FAILED"), R.Duration, R.MaxLateral, R.RmsLateral,
		R.MaxSpeedKmh, R.Progress, R.bPassed ? TEXT("") : TEXT(": "), R.Failure.c_str());
	UE_LOG(LogDSRobot, Log, TEXT("%s"), *Line);
	if (GEngine && bShowStatus && GetWorld()->IsGameWorld())
	{
		GEngine->AddOnScreenDebugMessage(static_cast<uint64>(GetUniqueID()) + 1, 20.f, R.bPassed ? FColor::Green : FColor::Red, Line);
	}
	bReported = true;
	if (!StartNextQueued() && bRestoreKeyboard)
	{
		if (ADSVehiclePawn* Pawn = GetPawn()) { Pawn->bKeyboardDriving = true; }
		bRestoreKeyboard = false;
	}
}

void UDSTestDriver::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	ADSVehiclePawn* Pawn = GetPawn();
	if (!Runner.IsValid() || !Pawn || !Pawn->GetSim()->HasState()) { return; }
	if (Runner->GetResult().bDone)
	{
		if (!bReported) { OnFinished(); }
		return;
	}

	const DS::FDSVehicleState& S = Pawn->GetSim()->GetState();
	if (S.SimTime < SettleUntil)
	{
		DS::FDSVehicleInputs Hold;
		Hold.Brake = 1.0;
		Pawn->GetSim()->SetDriverInputs(Hold);
		return;
	}
	if (!bRunStarted)
	{
		// The run starts once the car has settled; telemetry covers the run only.
		bRunStarted = true;
		if (CVarRobotRecord.GetValueOnGameThread() != 0 && Pawn->GetTelemetry())
		{
			bRecording = Pawn->GetTelemetry()->StartRecording(FString::Printf(TEXT("robot_%hs"), Runner->GetManoeuvre().Name.c_str()));
		}
	}
	const DS::FVec3d Fwd = S.Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 });
	FVehicleSample Sample;
	Sample.Time = S.SimTime;
	Sample.Position = { S.Chassis.Position.X, S.Chassis.Position.Y };
	Sample.Yaw = std::atan2(Fwd.Y, Fwd.X);
	Sample.Speed = DS::Dot(S.Chassis.LinearVelocity, Fwd);
	Pawn->GetSim()->SetDriverInputs(Runner->Step(Sample));

	if (Runner->GetResult().bDone)
	{
		OnFinished();
	}
	else if (GEngine && bShowStatus && GetWorld()->IsGameWorld())
	{
		GEngine->AddOnScreenDebugMessage(static_cast<uint64>(GetUniqueID()), 0.f, FColor::Cyan,
			FString::Printf(TEXT("robot '%hs' | phase %hs | %.0f km/h | lateral %+.2f m | %.0f m"), Runner->GetManoeuvre().Name.c_str(),
				Runner->PhaseName(), Sample.Speed * 3.6, Runner->LastLateral(), Runner->GetResult().Progress));
	}
}

// ---------------------------------------------------------------- console

namespace
{
	// The demo for play-tests: one of each kind of robot.
	const TCHAR* DemoSequence[] = { TEXT("skidpad_right"), TEXT("slalom"), TEXT("lane_change"), TEXT("straight_accel_brake") };

	FAutoConsoleCommandWithWorldAndArgs GRobotCommand(
		TEXT("ds.robot"),
		TEXT("ds.robot <manoeuvre> [<manoeuvre> ...] | list | demo | stop - drive the player's car with a proving-ground robot."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			ADSVehiclePawn* Pawn = nullptr;
			for (TActorIterator<ADSVehiclePawn> It(World); It; ++It)
			{
				if (It->IsPlayerControlled() || !Pawn) { Pawn = *It; }
			}
			if (!Pawn) { UE_LOG(LogDSRobot, Warning, TEXT("ds.robot: no vehicle in the world")); return; }
			UDSTestDriver* Driver = Pawn->FindComponentByClass<UDSTestDriver>();
			if (!Driver)
			{
				Driver = NewObject<UDSTestDriver>(Pawn, TEXT("Robot"));
				Driver->RegisterComponent();
			}

			const FString Cmd = Args.Num() > 0 ? Args[0] : TEXT("list");
			if (Cmd == TEXT("list"))
			{
				const FString All = FString::Join(UDSTestDriver::ListManoeuvres(), TEXT(", "));
				UE_LOG(LogDSRobot, Display, TEXT("manoeuvres: %s"), *All);
				if (GEngine) { GEngine->AddOnScreenDebugMessage(-1, 10.f, FColor::White, TEXT("ds.robot: ") + All); }
			}
			else if (Cmd == TEXT("stop"))
			{
				Driver->Stop();
			}
			else if (Cmd == TEXT("demo"))
			{
				TArray<FString> Demo;
				for (const TCHAR* Name : DemoSequence) { Demo.Add(Name); }
				Driver->StartQueue(Demo);
			}
			else
			{
				Driver->StartQueue(Args); // one or more manoeuvres, run back to back
			}
		}));
}
