#include "Components/DSVehicleSimComponent.h"

#include "DSVehicleDebugDraw.h"
#include "Data/DSVehicleDefinition.h"
#include "Chaos/SimCallbackInput.h"
#include "Chaos/SimCallbackObject.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PBDRigidsSolver.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Sim/DSTelemetry.h"
#include "Sim/DSUnits.h"
#include "Sim/DSVehicleModel.h"
#include "Sim/DSVehicleSpec.h"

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
		FDSWorldContactProvider(const UWorld* InWorld, const FCollisionQueryParams& InParams)
			: World(InWorld), Params(InParams) {}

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
		static FDSRayHit ToRayHit(bool bHit, const FHitResult& Hit)
		{
			FDSRayHit H;
			if (bHit && Hit.bBlockingHit)
			{
				H.bHit = true;
				H.Point = ToSI(Hit.ImpactPoint);
				H.Normal = ToDS(Hit.ImpactNormal);
				H.Distance = Hit.Distance / CmPerM;
			}
			return H;
		}

		const UWorld* World;
		FCollisionQueryParams Params;
	};
}

struct FDSSimCallbackInput : public Chaos::FSimCallbackInput
{
	FDSVehicleInputs Inputs;
	Chaos::FSingleParticlePhysicsProxy* Proxy = nullptr;
	TWeakObjectPtr<const UWorld> World;
	FCollisionQueryParams QueryParams;
	std::shared_ptr<FDSTelemetryRing> TelemetryRing;

	void Reset()
	{
		Proxy = nullptr;
		World = nullptr;
		TelemetryRing.reset();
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
		const FDSWorldContactProvider Contact(World, QueryParams);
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

void UDSVehicleSimComponent::BeginPlay()
{
	Super::BeginPlay();

	if (Definition)
	{
		Params = Definition->BuildParams();
	}
	for (const std::string& Problem : DS::CheckVehicleParams(Params))
	{
		UE_LOG(LogTemp, Error, TEXT("DSVehicleSim: %s params (%s): %hs"), *GetNameSafe(GetOwner()),
			Definition ? *Definition->DisplayName : TEXT("code"), Problem.c_str());
	}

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
	In->TelemetryRing = TelemetryRing;
}

void UDSVehicleSimComponent::PullOutputs()
{
	if (!Callback) { return; }
	while (Chaos::TSimCallbackOutputHandle<FDSSimCallbackOutput> Out = Callback->PopOutputData_External())
	{
		LatestState = Out->State;
		bHasState = true;
		if (bRecordHistory)
		{
			History.Add(Out->State);
		}
	}
}

float UDSVehicleSimComponent::GetSpeedKmh() const
{
	return static_cast<float>(DS::Units::MsToKmh(LatestState.Chassis.LinearVelocity.Length()));
}
