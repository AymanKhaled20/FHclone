#include "Components/DSVehicleSimComponent.h"

#include "Engine/Engine.h"

#include "DSVehicleDebugDraw.h"
#include "Data/DSPhysicalMaterial.h"
#include "Data/DSSurfaceLibrary.h"
#include "Data/DSVehicleDefinition.h"
#include "Chaos/SimCallbackInput.h"
#include "Chaos/SimCallbackObject.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PBDRigidsSolver.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Sim/DSTelemetry.h"
#include "Sim/DSUnits.h"
#include "Sim/DSVehicleModel.h"
#include "Sim/DSVehicleSpec.h"
#include "UObject/UObjectIterator.h"

// Physical material -> surface table index. Built on the game thread at BeginPlay, then only read.
struct FDSSurfaceLookup
{
	DS::FDSSurfaceTable Table;
	TMap<FName, int32> Index;

	explicit FDSSurfaceLookup(DS::FDSSurfaceTable InTable) : Table(MoveTemp(InTable))
	{
		for (int32 i = 0; i < static_cast<int32>(Table.Surfaces.size()); ++i)
		{
			Index.Add(FName(UTF8_TO_TCHAR(Table.Surfaces[i].Id.c_str())), i);
		}
	}

	// Surface, wetness and water depth of a hit; anything but a UDSPhysicalMaterial is the dry default surface.
	void Resolve(const UPhysicalMaterial* Material, DS::FDSRayHit& Hit) const
	{
		const UDSPhysicalMaterial* M = Cast<UDSPhysicalMaterial>(Material);
		if (!M) { return; }
		const int32* Found = Index.Find(M->SurfaceId);
		Hit.SurfaceId = Found ? *Found : 0;
		Hit.Wetness = M->Wetness;
		Hit.WaterDepth = M->WaterDepth;
	}
};

namespace
{
	using namespace DS;

	// Chaos works in Unreal units: cm, kg, s. The model works in SI.
	constexpr double CmPerM = 100.0;
	constexpr double ForceToUE = CmPerM;            // N -> kg*cm/s^2
	constexpr double TorqueToUE = CmPerM * CmPerM;  // N*m -> kg*cm^2/s^2
	constexpr double InertiaToUE = CmPerM * CmPerM; // kg*m^2 -> kg*cm^2

	FVec3d ToSI(const FVector& V) { return { V.X / CmPerM, V.Y / CmPerM, V.Z / CmPerM }; }
	FVector ToUE(const FVec3d& V) { return FVector(V.X, V.Y, V.Z) * CmPerM; }
	FVector ToUEDir(const FVec3d& V) { return FVector(V.X, V.Y, V.Z); }
	FVec3d ToDS(const FVector& V) { return { V.X, V.Y, V.Z }; }
	FQuatd ToDS(const FQuat& Q) { return { Q.X, Q.Y, Q.Z, Q.W }; }

	// Wheel contact by world line traces from the physics thread, as Chaos Vehicles does.
	class FDSWorldContactProvider final : public IDSContactProvider
	{
	public:
		FDSWorldContactProvider(const UWorld* InWorld, const FCollisionQueryParams& InParams, const FDSSurfaceLookup* InSurfaces)
			: World(InWorld), Params(InParams), Surfaces(InSurfaces) {}

		FDSRayHit Raycast(const FVec3d& Origin, const FVec3d& Dir, FMetres Length) const override
		{
			FHitResult Hit;
			const FVector Start = ToUE(Origin);
			const FVector End = Start + ToUEDir(Dir) * (Length * CmPerM);
			const bool bHit = World && World->LineTraceSingleByChannel(Hit, Start, End, ECC_WorldDynamic, Params);
			return ToRayHit(bHit, Hit);
		}

		FDSRayHit SphereSweep(const FVec3d& Origin, const FVec3d& Dir, FMetres Length, FMetres Radius) const override
		{
			FHitResult Hit;
			const FVector Start = ToUE(Origin);
			const FVector End = Start + ToUEDir(Dir) * (Length * CmPerM);
			const bool bHit = World && World->SweepSingleByChannel(Hit, Start, End, FQuat::Identity, ECC_WorldDynamic,
				FCollisionShape::MakeSphere(static_cast<float>(Radius * CmPerM)), Params);
			// A sweep that starts inside geometry reports no usable touch point.
			return ToRayHit(bHit && !Hit.bStartPenetrating, Hit);
		}

	private:
		FDSRayHit ToRayHit(bool bHit, const FHitResult& Hit) const
		{
			FDSRayHit H;
			if (bHit && Hit.bBlockingHit)
			{
				H.bHit = true;
				H.Point = ToSI(Hit.ImpactPoint);
				H.Normal = ToDS(Hit.ImpactNormal);
				H.Distance = Hit.Distance / CmPerM;
				if (Surfaces) { Surfaces->Resolve(Hit.PhysMaterial.Get(), H); }
			}
			return H;
		}

		const UWorld* World;
		FCollisionQueryParams Params;
		const FDSSurfaceLookup* Surfaces;
	};
}

struct FDSSimCallbackInput : public Chaos::FSimCallbackInput
{
	FDSVehicleInputs Inputs;
	Chaos::FSingleParticlePhysicsProxy* Proxy = nullptr;
	TWeakObjectPtr<const UWorld> World;
	FCollisionQueryParams QueryParams;
	std::shared_ptr<FDSTelemetryRing> TelemetryRing;
	std::shared_ptr<const FDSSurfaceLookup> Surfaces;
	TArray<FDSTyreEdit> TyreEdits;
	uint32 TyreEditBatch = 0; // the same input can serve several steps: apply each batch once
	TArray<FDSFuelEdit> FuelEdits; // applied with the same batch
	TArray<FDSDifferentialEdit> DifferentialEdits;
	TArray<FDSDrivelineParams> DrivelineEdits;

	void Reset()
	{
		Proxy = nullptr;
		World = nullptr;
		TelemetryRing.reset();
		Surfaces.reset();
		TyreEdits.Reset();
		FuelEdits.Reset();
		DifferentialEdits.Reset();
		DrivelineEdits.Reset();
		TyreEditBatch = 0;
	}
};

struct FDSSimCallbackOutput : public Chaos::FSimCallbackOutput
{
	FDSVehicleState State;

	void Reset() {}
};

// Lives on the physics thread once registered; owns the model. The game thread only touches it
// through the producer input and output queues.
class FDSVehicleSimCallback : public Chaos::TSimCallbackObject<FDSSimCallbackInput, FDSSimCallbackOutput>
{
public:
	explicit FDSVehicleSimCallback(const FDSVehicleParams& InParams) : Model(InParams) {}

	virtual FName GetFNameForStatId() const override
	{
		static const FName Name(TEXT("FDSVehicleSimCallback"));
		return Name;
	}

	virtual void OnPreSimulate_Internal() override
	{
		// One input per game frame; when a frame runs several physics steps, later steps reuse it.
		if (const FDSSimCallbackInput* In = GetConsumerInput_Internal())
		{
			LastInputs = In->Inputs;
			Proxy = In->Proxy;
			World = In->World.Get();
			QueryParams = In->QueryParams;
			TelemetryRing = In->TelemetryRing;
			Surfaces = In->Surfaces;
			if (In->TyreEditBatch != AppliedTyreEditBatch)
			{
				for (const FDSTyreEdit& Edit : In->TyreEdits) { Model.ApplyTyreEdit(Edit); }
				for (const FDSFuelEdit& Edit : In->FuelEdits) { Model.ApplyFuelEdit(Edit); }
				for (const FDSDifferentialEdit& Edit : In->DifferentialEdits) { Model.ApplyDifferentialEdit(Edit); }
				for (const FDSDrivelineParams& Edit : In->DrivelineEdits) { Model.ApplyDrivelineEdit(Edit); }
				AppliedTyreEditBatch = In->TyreEditBatch;
			}
		}
		if (!Proxy || !World) { return; }

		Chaos::FRigidBodyHandle_Internal* Body = Proxy->GetPhysicsThreadAPI();
		if (!Body || Body->InvM() <= 0.0) { return; }

		const FDSVehicleParams& P = Model.GetParams();
		if (!bInertiaApplied)
		{
			const Chaos::TVec3<Chaos::FRealSingle> I(
				static_cast<float>(P.Chassis.InertiaDiag.X * InertiaToUE),
				static_cast<float>(P.Chassis.InertiaDiag.Y * InertiaToUE),
				static_cast<float>(P.Chassis.InertiaDiag.Z * InertiaToUE));
			Body->SetI(I);
			Body->SetInvI(Chaos::TVec3<Chaos::FRealSingle>(1.0f / I.X, 1.0f / I.Y, 1.0f / I.Z));
			// Our forces change every step; a sleeping body would freeze between them.
			Body->SetSleepType(Chaos::ESleepType::NeverSleep);
			bInertiaApplied = true;
		}

		// 1. Read the chassis state.
		const FQuat R = Body->R();
		FDSChassisState Chassis;
		Chassis.Position = ToSI(Body->X());
		Chassis.Rotation = ToDS(R);
		Chassis.CoGPosition = ToSI(Body->X() + R.RotateVector(Body->CenterOfMass()));
		Chassis.LinearVelocity = ToSI(Body->V());
		Chassis.AngularVelocity = ToDS(Body->W());
		Model.SetChassisState(Chassis);

		// 2-10. Step the model.
		LastInputs.StepIndex = Model.GetState().StepIndex;
		const FDSWorldContactProvider Contact(World, QueryParams, Surfaces.get());
		Model.SetSurfaceTable(Surfaces ? &Surfaces->Table : nullptr);
		Model.Step(GetDeltaTime_Internal(), LastInputs, Contact, Forces);

		// Apply the accumulated forces at the CoG plus the equivalent torque.
		const FVec3d NetForce = Forces.NetForce();
		const FVec3d NetTorque = Forces.NetTorque(Chassis.CoGPosition);
		Body->AddForce(FVector(NetForce.X, NetForce.Y, NetForce.Z) * ForceToUE);
		Body->AddTorque(FVector(NetTorque.X, NetTorque.Y, NetTorque.Z) * TorqueToUE);

		FDSSimCallbackOutput& Out = GetProducerOutputData_Internal();
		Out.State = Model.GetState();
		if (TelemetryRing)
		{
			TelemetryRing->RecordStep(Model.GetState());
		}
	}

private:
	FDSVehicleModel Model;
	FDSForceAccumulator Forces;
	FDSVehicleInputs LastInputs;
	Chaos::FSingleParticlePhysicsProxy* Proxy = nullptr;
	const UWorld* World = nullptr;
	FCollisionQueryParams QueryParams;
	std::shared_ptr<FDSTelemetryRing> TelemetryRing;
	std::shared_ptr<const FDSSurfaceLookup> Surfaces;
	uint32 AppliedTyreEditBatch = 0;
	bool bInertiaApplied = false;
};

UDSVehicleSimComponent::UDSVehicleSimComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

UDSVehicleSimComponent::~UDSVehicleSimComponent() = default;

UPrimitiveComponent* UDSVehicleSimComponent::GetChassis() const
{
	return GetOwner() ? Cast<UPrimitiveComponent>(GetOwner()->GetRootComponent()) : nullptr;
}

void UDSVehicleSimComponent::SetDefinition(UDSVehicleDefinition* InDefinition)
{
	Definition = InDefinition;
	if (Definition)
	{
		Params = Definition->BuildParams();
	}
}

void UDSVehicleSimComponent::SetDriveline(const DS::FDSDrivelineParams& Driveline)
{
	if (const char* Problem = DS::CheckDrivelineParams(Driveline); *Problem)
	{
		UE_LOG(LogTemp, Warning, TEXT("SetDriveline ignored: %hs"), Problem);
		return;
	}
	// Before play, with nothing swapped yet, Params still holds the car's own.
	if (!HasBegunPlay() && PendingDrivelineEdits.Num() == 0) { DefaultDriveline = Params.Driveline; }
	Params.Driveline = Driveline; // this thread's copy: the debug panel and GetParams read it
	PendingDrivelineEdits.Add(Driveline);
}

void UDSVehicleSimComponent::BeginPlay()
{
	Super::BeginPlay();

	if (Definition)
	{
		Params = Definition->BuildParams();
		// A differential swapped before play began is still queued for the model: keep this copy in step with it.
		for (const DS::FDSDifferentialEdit& Edit : PendingDifferentialEdits) { Params.Differential[Edit.Index] = Edit.Differential; }
	}
	// The same for a driveline swapped before play began. (Without a definition to rebuild from, SetDriveline
	// noted the car's own before the swap.)
	if (Definition || PendingDrivelineEdits.Num() == 0) { DefaultDriveline = Params.Driveline; }
	if (PendingDrivelineEdits.Num() > 0) { Params.Driveline = PendingDrivelineEdits.Last(); }
	for (const std::string& Problem : DS::CheckVehicleParams(Params))
	{
		UE_LOG(LogTemp, Error, TEXT("DSVehicleSim: %s params (%s): %hs"), *GetNameSafe(GetOwner()),
			Definition ? *Definition->DisplayName : TEXT("code"), Problem.c_str());
	}

	DS::FDSSurfaceTable Surfaces;
	if (!SurfaceLibrary)
	{
		SurfaceLibrary = UDSSurfaceLibrary::LoadDefault();
	}
	FString SurfaceError;
	if (!SurfaceLibrary)
	{
		UE_LOG(LogTemp, Warning, TEXT("DSVehicleSim: no surface library at %s; every surface is dry asphalt"), UDSSurfaceLibrary::DefaultPath);
	}
	else if (!SurfaceLibrary->BuildTable(Surfaces, SurfaceError))
	{
		UE_LOG(LogTemp, Error, TEXT("DSVehicleSim: surface library %s: %s"), *GetNameSafe(SurfaceLibrary), *SurfaceError);
	}
	SurfaceLookup = std::make_shared<const FDSSurfaceLookup>(MoveTemp(Surfaces));

	UPrimitiveComponent* Chassis = GetChassis();
	UWorld* World = GetWorld();
	FPhysScene* Scene = World ? World->GetPhysicsScene() : nullptr;
	if (!Chassis || !Scene || !Scene->GetSolver())
	{
		UE_LOG(LogTemp, Error, TEXT("DSVehicleSim: %s needs a physics-simulating root primitive"), *GetNameSafe(GetOwner()));
		return;
	}

	// Chassis mass and CoG come from the params; Chaos integrates the body.
	Chassis->SetMassOverrideInKg(NAME_None, static_cast<float>(Params.Chassis.Mass), true);
	Chassis->SetCenterOfMass(ToUE(Params.Chassis.CoGOffset));
	// All resistance (drag, rolling, tyre) comes from the model; engine damping would be a fake drag.
	Chassis->SetLinearDamping(0.f);
	Chassis->SetAngularDamping(0.f);
	Chassis->SetSimulatePhysics(true);

	Callback = Scene->GetSolver()->CreateAndRegisterSimCallbackObject_External<FDSVehicleSimCallback>(Params);
	PushInputs();
}

void UDSVehicleSimComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	if (Callback)
	{
		if (UWorld* World = GetWorld())
		{
			if (FPhysScene* Scene = World->GetPhysicsScene())
			{
				Scene->GetSolver()->UnregisterAndFreeSimCallbackObject_External(Callback);
			}
		}
		Callback = nullptr;
	}
	SlipGraph.Reset();
	TyrePanel.Reset();
	Super::EndPlay(EndPlayReason);
}

void UDSVehicleSimComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	PullOutputs();
	PushInputs();
	DrawDebug();
}

void UDSVehicleSimComponent::DrawDebug()
{
#if ENABLE_DRAW_DEBUG
	if (!bHasState) { return; }
	if (DS::Debug::ForcesEnabled())
	{
		DS::Debug::DrawForces(GetWorld(), Params, LatestState);
	}
	if (DS::Debug::GraphEnabled() && !SlipGraph)
	{
		SlipGraph = MakeShared<DS::Debug::FSlipGraph>(this);
	}
	else if (!DS::Debug::GraphEnabled() && SlipGraph)
	{
		SlipGraph.Reset();
	}
	if (SlipGraph)
	{
		SlipGraph->AddSample(LatestState);
	}
	if (DS::Debug::TyresEnabled() != TyrePanel.IsValid())
	{
		TyrePanel = DS::Debug::TyresEnabled() ? MakeShared<DS::Debug::FTyrePanel>(this).ToSharedPtr() : nullptr;
	}
#endif
}

void UDSVehicleSimComponent::PushInputs()
{
	if (!Callback) { return; }
	UPrimitiveComponent* Chassis = GetChassis();
	FDSSimCallbackInput* In = Callback->GetProducerInputData_External();
	if (!In || !Chassis) { return; }

	In->Inputs = Inputs;
	In->Proxy = Chassis->GetBodyInstance() ? Chassis->GetBodyInstance()->GetPhysicsActor() : nullptr;
	In->World = GetWorld();
	In->QueryParams = FCollisionQueryParams(SCENE_QUERY_STAT(DSWheelTrace), false, GetOwner());
	In->QueryParams.bReturnPhysicalMaterial = true;
	In->TelemetryRing = TelemetryRing;
	In->Surfaces = SurfaceLookup;
	if (PendingTyreEdits.Num() > 0 || PendingFuelEdits.Num() > 0 || PendingDifferentialEdits.Num() > 0 || PendingDrivelineEdits.Num() > 0)
	{
		// Appended: a second push in the same frame gets the same input object.
		In->TyreEdits.Append(PendingTyreEdits);
		In->FuelEdits.Append(PendingFuelEdits);
		In->DifferentialEdits.Append(PendingDifferentialEdits);
		In->DrivelineEdits.Append(PendingDrivelineEdits);
		PendingTyreEdits.Reset();
		PendingFuelEdits.Reset();
		PendingDifferentialEdits.Reset();
		PendingDrivelineEdits.Reset();
		In->TyreEditBatch = ++TyreEditBatch;
	}
}

void UDSVehicleSimComponent::PullOutputs()
{
	if (!Callback) { return; }
	while (Chaos::TSimCallbackOutputHandle<FDSSimCallbackOutput> Out = Callback->PopOutputData_External())
	{
		// A jump of more than 10 m between steps is a teleport: restart the render clock there.
		if (RenderBuffer.Num() > 0 && (Out->State.Chassis.Position - RenderBuffer.Last().Chassis.Position).Length() > 10.0)
		{
			RenderBuffer.Reset();
			RenderTime = -1.0;
		}
		RenderBuffer.Add(Out->State);
		// Only a few steps behind the newest are ever drawn; cap it for an owner that never advances the render clock.
		if (RenderBuffer.Num() > MaxRenderBuffer) { RenderBuffer.RemoveAt(0, RenderBuffer.Num() - MaxRenderBuffer, EAllowShrinking::No); }
		LatestState = Out->State;
		bHasState = true;
		if (bRecordHistory)
		{
			History.Add(Out->State);
		}
	}
}

bool UDSVehicleSimComponent::AdvanceRenderPose(float DeltaSeconds, FTransform& OutPose)
{
	if (RenderBuffer.Num() == 0) { return false; }
	const double Newest = RenderBuffer.Last().SimTime;
	// Held behind the newest step by three steps plus 1.5 frames, so a run of frames that bring few steps still finds a pair
	// of poses around the clock. The clock runs at frame rate and is only nudged toward that target (0.5 s time
	// constant): following the newest step directly would bring the jumps back.
	const double Dt = FMath::Max(static_cast<double>(DeltaSeconds), 0.0);
	SmoothedFrameDt += (FMath::Clamp(Dt, 1e-3, 0.1) - SmoothedFrameDt) * 0.1;
	const double StepDt = RenderBuffer.Num() > 1 ? RenderBuffer.Last().SimTime - RenderBuffer.Last(1).SimTime : 0.002;
	const double Target = Newest - (3.0 * StepDt + 1.5 * SmoothedFrameDt);
	if (RenderTime < 0.0 || FMath::Abs(Target - RenderTime) > 0.25) { RenderTime = Target; }
	else { RenderTime += Dt + (Target - RenderTime) * FMath::Min(2.0 * Dt, 1.0); }
	RenderTime = FMath::Clamp(RenderTime, RenderBuffer[0].SimTime, Newest);

	// Drop what the clock has passed, keeping one sample at or before it.
	int32 I = 0;
	while (I + 1 < RenderBuffer.Num() && RenderBuffer[I + 1].SimTime <= RenderTime) { ++I; }
	if (I > 0) { RenderBuffer.RemoveAt(0, I, EAllowShrinking::No); }

	const DS::FDSChassisState& A = RenderBuffer[0].Chassis;
	const DS::FDSChassisState& B = RenderBuffer.Num() > 1 ? RenderBuffer[1].Chassis : A;
	const double T0 = RenderBuffer[0].SimTime;
	const double T1 = RenderBuffer.Num() > 1 ? RenderBuffer[1].SimTime : T0;
	const double Alpha = T1 > T0 ? FMath::Clamp((RenderTime - T0) / (T1 - T0), 0.0, 1.0) : 0.0;
	const FQuat QA(A.Rotation.X, A.Rotation.Y, A.Rotation.Z, A.Rotation.W);
	const FQuat QB(B.Rotation.X, B.Rotation.Y, B.Rotation.Z, B.Rotation.W);
	OutPose = FTransform(FQuat::Slerp(QA, QB, Alpha), FMath::Lerp(ToUE(A.Position), ToUE(B.Position), Alpha));
	RenderIndex = Alpha > 0.5 && RenderBuffer.Num() > 1 ? 1 : 0;
	return true;
}

const DS::FDSVehicleState& UDSVehicleSimComponent::GetRenderState() const
{
	return RenderBuffer.IsValidIndex(RenderIndex) ? RenderBuffer[RenderIndex] : LatestState;
}

const DS::FDSSurfaceTable& UDSVehicleSimComponent::GetSurfaceTable() const
{
	static const DS::FDSSurfaceTable Empty;
	return SurfaceLookup ? SurfaceLookup->Table : Empty;
}

void UDSVehicleSimComponent::SetDifferential(int32 Index, const DS::FDSDifferentialParams& Differential)
{
	if (Index < 0 || Index >= DS::NumDifferentials) { return; }
	Params.Differential[Index] = Differential; // this thread's copy: the debug panel and GetParams read it
	DS::FDSDifferentialEdit Edit;
	Edit.Index = Index;
	Edit.Differential = Differential;
	PendingDifferentialEdits.Add(Edit);
}

float UDSVehicleSimComponent::GetSpeedKmh() const
{
	return static_cast<float>(DS::Units::MsToKmh(LatestState.Chassis.LinearVelocity.Length()));
}

namespace
{
	// Console tools for play-tests, acting on every simulated car in the world the command runs in.
	template <typename F>
	void ForEachSim(UWorld* World, F&& Fn)
	{
		for (TObjectIterator<UDSVehicleSimComponent> It; It; ++It)
		{
			if (It->GetWorld() == World && It->HasState()) { Fn(**It); }
		}
	}

	FDSTyreThermalState ThermalAt(const UDSVehicleSimComponent& Sim, int Wheel, FKelvin T)
	{
		FDSTyreThermalState S = Sim.GetState().Wheels[Wheel].TyreThermal;
		S.Surface = S.Carcass = S.Gas = T;
		return S;
	}

	FAutoConsoleCommandWithWorldAndArgs CmdFuel(TEXT("ds.fuel"),
		TEXT("ds.fuel [litres]: set the fuel in the tank (default: full). Logs the level, mass and range."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			ForEachSim(World, [&](UDSVehicleSimComponent& Sim)
			{
				const double Litres = Args.Num() > 0 ? FCString::Atod(*Args[0]) : Sim.GetParams().Fuel.TankLitres;
				Sim.SetFuelLitres(Litres);
				const FDSFuelParams& F = Sim.GetParams().Fuel;
				const double Set = FMath::Clamp(Litres, 0.0, F.TankLitres);
				DS::FDSFuelState After = Sim.GetState().Fuel;
				After.Litres = Set;
				const FString Line = FString::Printf(TEXT("ds.fuel: %.1f l -> %.1f l (%.1f kg of fuel); range at %.1f l/100 km: %.0f km"),
					Sim.GetFuelLitres(), Set, Set * F.DensityKgPerLitre, AverageLitresPer100Km(F, After), RangeEstimate(F, After) * 1e-3);
				UE_LOG(LogTemp, Display, TEXT("%s"), *Line);
				if (GEngine) { GEngine->AddOnScreenDebugMessage(-1, 8.f, FColor::White, Line); }
			});
		}));

	FAutoConsoleCommandWithWorldAndArgs CmdTyresWarm(TEXT("ds.tyres.warm"),
		TEXT("ds.tyres.warm [C]: bring every tyre to C degrees (default: the grip optimum), keeping its air, so the pressure rises with it."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			ForEachSim(World, [&](UDSVehicleSimComponent& Sim)
			{
				const FKelvin T = Args.Num() > 0 ? CelsiusZero + FCString::Atod(*Args[0]) : Sim.GetParams().TyreThermal.OptimumTemperature;
				for (int w = 0; w < NumWheels; ++w)
				{
					FDSTyreEdit E;
					E.Wheel = w;
					E.bSetThermal = true;
					E.Thermal = ThermalAt(Sim, w, T);
					Sim.EditTyre(E);
				}
			});
		}));

	FAutoConsoleCommandWithWorldAndArgs CmdTyresPuncture(TEXT("ds.tyres.puncture"),
		TEXT("ds.tyres.puncture <FL|FR|RL|RR> [hole diameter mm, default 4]: let the air out of one tyre. 0 mm seals it."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			const TCHAR* const Names[NumWheels] = { TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR") };
			int Wheel = -1;
			for (int w = 0; w < NumWheels && Args.Num() > 0; ++w) { if (Args[0].Equals(Names[w], ESearchCase::IgnoreCase)) { Wheel = w; } }
			if (Wheel < 0) { UE_LOG(LogTemp, Warning, TEXT("ds.tyres.puncture: name a wheel, FL FR RL or RR")); return; }
			const double DiameterM = (Args.Num() > 1 ? FCString::Atod(*Args[1]) : 4.0) * 1e-3;
			ForEachSim(World, [&](UDSVehicleSimComponent& Sim)
			{
				FDSTyreEdit E;
				E.Wheel = Wheel;
				E.bSetDamage = true;
				E.Damage.LeakArea = 0.25 * UE_DOUBLE_PI * DiameterM * DiameterM;
				Sim.EditTyre(E);
			});
		}));

	FAutoConsoleCommandWithWorldAndArgs CmdTyresReset(TEXT("ds.tyres.reset"),
		TEXT("ds.tyres.reset: new, undamaged tyres at the air temperature and their set pressure."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World)
		{
			ForEachSim(World, [&](UDSVehicleSimComponent& Sim)
			{
				const FDSVehicleParams& P = Sim.GetParams();
				for (int w = 0; w < NumWheels; ++w)
				{
					const FDSMagicFormulaParams& MF = P.TyreMF[w < 2 ? 0 : 1];
					FDSTyreEdit E;
					E.Wheel = w;
					E.bSetDamage = true;
					E.bSetThermal = true;
					E.Thermal = MakeColdTyre(P.TyreThermal, MakeTyreGeometry(MF), MF.INFLPRES);
					E.TreadDepth = P.TyreWear.NewTreadDepth;
					Sim.EditTyre(E);
				}
			});
		}));

	FAutoConsoleCommandWithWorldAndArgs CmdDiff(TEXT("ds.diff"),
		TEXT("ds.diff [open | locked | lsd [preload Nm] [power lock] [coast lock] | torsen [power TBR] [coast TBR] | viscous [Nm per rad/s] [exponent]]: "
			"swap the driven axle's differential. lsd defaults to 60 Nm, 0.22, 0.27. No argument: log the one fitted."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			auto Arg = [&](int32 i, double Default) { return Args.Num() > i ? FCString::Atod(*Args[i]) : Default; };
			ForEachSim(World, [&](UDSVehicleSimComponent& Sim)
			{
				const FDSVehicleParams& P = Sim.GetParams();
				const int32 Axle = P.MainDifferential();
				FDSDifferentialParams D = P.Differential[Axle];
				bool bSet = true;
				if (Args.Num() == 0) { bSet = false; }
				else if (Args[0] == TEXT("open")) { D = MakeOpenDifferential(); }
				else if (Args[0] == TEXT("locked")) { D = MakeLockedDifferential(); }
				else if (Args[0] == TEXT("lsd")) { D = MakeClutchPackDifferential(Arg(1, 60.0), Arg(2, 0.22), Arg(3, 0.27)); }
				else if (Args[0] == TEXT("torsen")) { D = MakeTorsenDifferential(Arg(1, 2.5), Arg(2, 2.0)); }
				else if (Args[0] == TEXT("viscous")) { D = MakeViscousDifferential(Arg(1, 100.0), Arg(2, 1.0)); }
				else { bSet = false; UE_LOG(LogTemp, Warning, TEXT("ds.diff: unknown type '%s'"), *Args[0]); }
				if (bSet && *CheckDifferentialParams(D))
				{
					UE_LOG(LogTemp, Warning, TEXT("ds.diff: %hs"), CheckDifferentialParams(D));
					return;
				}
				if (bSet)
				{
					for (int32 a = 0; a < 2; ++a) { if (P.IsAxleDriven(a)) { Sim.SetDifferential(a, D); } }
				}
				const FString Line = FString::Printf(TEXT("ds.diff: %hs%s"), DifferentialTypeName(D.Type), IsOpenDifferential(D) || D.Type == EDSDifferentialType::Locked ? TEXT("")
					: *FString::Printf(TEXT(" (preload %.0f Nm, lock %.0f %% driving, %.0f %% coasting, viscous %.0f Nm per rad/s)"),
						D.Preload, D.PowerLock * 100.0, D.CoastLock * 100.0, D.ViscousRate));
				UE_LOG(LogTemp, Display, TEXT("%s"), *Line);
				if (GEngine) { GEngine->AddOnScreenDebugMessage(-1, 8.f, FColor::White, Line); }
			});
		}));

	FAutoConsoleCommandWithWorldAndArgs CmdDriveline(TEXT("ds.driveline"),
		TEXT("ds.driveline [rigid | default | <stiffness N*m/rad> [damping N*m*s/rad]]: swap the half-shafts. "
			"Without a damping the fitted one stays. No argument: log what is fitted."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			ForEachSim(World, [&](UDSVehicleSimComponent& Sim)
			{
				FDSDrivelineParams D = Sim.GetParams().Driveline;
				bool bSet = Args.Num() > 0;
				if (!bSet) {}
				else if (Args[0] == TEXT("rigid")) { D.ShaftStiffness = D.ShaftDamping = 0.0; }
				else if (Args[0] == TEXT("default")) { D = Sim.GetDefaultDriveline(); }
				else if (Args[0].IsNumeric())
				{
					D.ShaftStiffness = FCString::Atod(*Args[0]);
					// Coming from rigid shafts there is no damping fitted: take the car's own.
					if (Args.Num() > 1) { D.ShaftDamping = FCString::Atod(*Args[1]); }
					else if (!(D.ShaftDamping > 0.0)) { D.ShaftDamping = Sim.GetDefaultDriveline().ShaftDamping; }
					if (!(D.ShaftStiffness > 0.0)) { D.ShaftStiffness = D.ShaftDamping = 0.0; }
				}
				else { bSet = false; UE_LOG(LogTemp, Warning, TEXT("ds.driveline: unknown argument '%s'"), *Args[0]); }
				if (bSet && *CheckDrivelineParams(D))
				{
					UE_LOG(LogTemp, Warning, TEXT("ds.driveline: %hs"), CheckDrivelineParams(D));
					return;
				}
				if (bSet) { Sim.SetDriveline(D); }
				const FString Line = HasCompliantShafts(D)
					? FString::Printf(TEXT("ds.driveline: half-shafts %.0f N*m/rad, damping %.1f N*m*s/rad"), D.ShaftStiffness, D.ShaftDamping)
					: FString(TEXT("ds.driveline: rigid half-shafts"));
				UE_LOG(LogTemp, Display, TEXT("%s"), *Line);
				if (GEngine) { GEngine->AddOnScreenDebugMessage(-1, 8.f, FColor::White, Line); }
			});
		}));
}
