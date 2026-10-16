#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"

#include "Components/BoxComponent.h"
#include "Components/DSVehicleSimComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "Sim/DSUnits.h"
#include "Vehicle/DSVehiclePawn.h"

namespace
{
	// Rest height of the body origin with the lowest wheel just touching z = 0 at full extension.
	double FullExtensionHeight(const DS::FDSVehicleParams& P)
	{
		double Lowest = 0.0;
		for (const DS::FDSWheelParams& W : P.Wheels)
		{
			Lowest = FMath::Min(Lowest, W.Hardpoint.Z - P.Suspension.RestLength - W.Radius);
		}
		return -Lowest;
	}

	void SpawnGround(UWorld* World)
	{
		AStaticMeshActor* Ground = World->SpawnActor<AStaticMeshActor>(FVector(0.0, 0.0, -50.0), FRotator::ZeroRotator);
		UStaticMeshComponent* Mesh = Ground->GetStaticMeshComponent();
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube")));
		Mesh->SetWorldScale3D(FVector(4000.0, 4000.0, 1.0)); // 4 km square, top face at z = 0
		Mesh->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
	}

	ADSVehiclePawn* SpawnCar(UWorld* World, double DropHeight)
	{
		const double Z = FullExtensionHeight(DS::FDSVehicleParams::MakeBoxCar()) + DropHeight;
		ADSVehiclePawn* Car = World->SpawnActor<ADSVehiclePawn>(FVector(0.0, 0.0, DS::Units::MToCm(Z)), FRotator::ZeroRotator);
		Car->bKeyboardDriving = false;
		Car->GetSim()->bRecordHistory = true;
		return Car;
	}

	const DS::FDSVehicleState* FindStep(const TArray<DS::FDSVehicleState>& History, int64 Step)
	{
		return History.FindByPredicate([Step](const DS::FDSVehicleState& S) { return S.StepIndex == Step; });
	}

	double ForwardSpeed(const DS::FDSVehicleState& S)
	{
		return DS::Dot(S.Chassis.LinearVelocity, S.Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }));
	}

	// Scripted inputs as a function of frame time, so every run sees the same sequence.
	DS::FDSVehicleInputs ManoeuvreInputs(double T)
	{
		DS::FDSVehicleInputs In;
		In.Throttle = T < 1.0 ? 0.0 : 0.6;
		In.Steer = T < 3.0 ? 0.0 : 0.4 * FMath::Sin(0.8 * (T - 3.0));
		In.Brake = (T > 20.0 && T < 23.0) ? 0.7 : 0.0;
		return In;
	}

	// Runs a fresh world for Seconds at the given frame rate and returns the car's state history.
	TArray<DS::FDSVehicleState> RunManoeuvre(double Seconds, double FrameDt, bool bScripted, const DS::FDSVehicleInputs& Constant = {})
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		SpawnGround(TW->Get());
		ADSVehiclePawn* Car = SpawnCar(TW->Get(), 0.0);
		const int32 Frames = FMath::CeilToInt32(Seconds / FrameDt);
		for (int32 i = 0; i < Frames; ++i)
		{
			Car->GetSim()->SetDriverInputs(bScripted ? ManoeuvreInputs(i * FrameDt) : Constant);
			TW->Tick(FrameDt);
		}
		return Car->GetSim()->GetHistory();
	}

	double PositionError(const DS::FDSVehicleState& A, const DS::FDSVehicleState& B)
	{
		return (A.Chassis.Position - B.Chassis.Position).Length();
	}
}

BEGIN_DEFINE_SPEC(FDSSimArchSpec, "DriveSim.Sim.Arch", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSSimArchSpec)

void FDSSimArchSpec::Define()
{
	It("settles at rest with the suspension carrying m*g", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		SpawnGround(TW->Get());
		ADSVehiclePawn* Car = SpawnCar(TW->Get(), 0.2);
		TW->TickFixed(3.0, 1.0 / 60.0);

		const TArray<DS::FDSVehicleState>& H = Car->GetSim()->GetHistory();
		if (!TestTrue(TEXT("physics produced at least 1400 steps"), H.Num() >= 1400)) { return; }

		// Settled by 2 s (step 1000): vertical speed and body rates stay tiny from there on.
		double MaxVz = 0.0, MaxW = 0.0;
		for (const DS::FDSVehicleState& S : H)
		{
			if (S.StepIndex < 1000) { continue; }
			MaxVz = FMath::Max(MaxVz, FMath::Abs(S.Chassis.LinearVelocity.Z));
			MaxW = FMath::Max(MaxW, S.Chassis.AngularVelocity.Length());
		}
		TestTrue(*FString::Printf(TEXT("settled within 2 s (max |vz| %.4f m/s, max |w| %.4f rad/s)"), MaxVz, MaxW),
			MaxVz < 0.01 && MaxW < 0.01);

		const DS::FDSVehicleState& Last = H.Last();
		double FzSum = 0.0;
		for (const DS::FDSWheelState& W : Last.Wheels) { FzSum += W.Fz; }
		const double Mass = Car->GetSim()->GetParams().Chassis.Mass;
		const double G = -TW->Get()->GetGravityZ() / 100.0;
		TestTrue(*FString::Printf(TEXT("resting Fz sum %.1f N vs m*g %.1f N within 0.5%%"), FzSum, Mass * G),
			DS::Test::WithinPercent(FzSum, Mass * G, 0.5));

		const double Clearance = Last.Chassis.Position.Z - Car->GetSim()->GetParams().Chassis.CollisionHalfExtent.Z;
		TestTrue(*FString::Printf(TEXT("body clear of the ground (%.3f m)"), Clearance), Clearance > 0.05);
	});

	It("free-rolls from 50 km/h and decelerates monotonically", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		SpawnGround(TW->Get());
		ADSVehiclePawn* Car = SpawnCar(TW->Get(), 0.0);
		TW->TickFixed(1.5, 1.0 / 60.0); // settle on the springs

		UBoxComponent* Chassis = Cast<UBoxComponent>(Car->GetRootComponent());
		const FVector V0 = Chassis->GetForwardVector() * DS::Units::MToCm(DS::Units::KmhToMs(50.0));
		Chassis->SetPhysicsLinearVelocity(V0);
		const int64 StartStep = Car->GetSim()->GetState().StepIndex;
		TW->TickFixed(6.0, 1.0 / 60.0);

		const TArray<DS::FDSVehicleState>& H = Car->GetSim()->GetHistory();
		double Prev = TNumericLimits<double>::Max(), First = -1.0, Last = 0.0, MaxRise = 0.0;
		for (const DS::FDSVehicleState& S : H)
		{
			const double V = ForwardSpeed(S);
			// The velocity change reaches the physics thread a few steps after it is set.
			if (First < 0.0 && (S.StepIndex <= StartStep || V < DS::Units::KmhToMs(40.0))) { continue; }
			if (First < 0.0) { First = V; }
			MaxRise = FMath::Max(MaxRise, V - Prev);
			Prev = V;
			Last = V;
		}
		TestTrue(*FString::Printf(TEXT("started near 50 km/h (%.2f km/h)"), DS::Units::MsToKmh(First)), First > DS::Units::KmhToMs(45.0));
		TestTrue(*FString::Printf(TEXT("never speeds up (max rise %.2e m/s per step)"), MaxRise), MaxRise <= 1e-4);
		TestTrue(*FString::Printf(TEXT("slowed down (%.2f -> %.2f km/h)"), DS::Units::MsToKmh(First), DS::Units::MsToKmh(Last)),
			Last < First - 0.5 && Last > 0.0);
	});

	It("is deterministic: two identical 60 s runs match", [this]()
	{
		const TArray<DS::FDSVehicleState> A = RunManoeuvre(60.0, 1.0 / 60.0, true);
		const TArray<DS::FDSVehicleState> B = RunManoeuvre(60.0, 1.0 / 60.0, true);
		if (!TestTrue(TEXT("both runs produced states"), A.Num() > 25000 && B.Num() > 25000)) { return; }

		const int64 Step = FMath::Min(A.Last().StepIndex, B.Last().StepIndex);
		const DS::FDSVehicleState* SA = FindStep(A, Step);
		const DS::FDSVehicleState* SB = FindStep(B, Step);
		if (!TestTrue(TEXT("common final step found"), SA && SB)) { return; }
		const double Err = PositionError(*SA, *SB);
		const double Travel = (SA->Chassis.Position - A[0].Chassis.Position).Length();
		AddInfo(FString::Printf(TEXT("step %lld: travelled %.1f m, position difference %.3g m"), Step, Travel, Err));
		TestTrue(TEXT("the car actually drove"), Travel > 50.0);
		TestTrue(*FString::Printf(TEXT("final position difference %.3g m < 1e-6 m"), Err), Err < 1e-6);
	});

	It("gives the same physics at 30, 60 and 144 fps", [this]()
	{
		DS::FDSVehicleInputs In;
		In.Throttle = 1.0;
		In.Steer = 0.2;
		const double Rates[] = { 30.0, 60.0, 144.0 };
		TArray<TArray<DS::FDSVehicleState>> Runs;
		for (double Fps : Rates)
		{
			Runs.Add(RunManoeuvre(3.0, 1.0 / Fps, false, In));
		}

		const int64 Step = 1200; // 2.4 s
		const DS::FDSVehicleState* Ref = FindStep(Runs[1], Step);
		if (!TestTrue(TEXT("60 fps run reached step 1200"), Ref != nullptr)) { return; }
		TestTrue(TEXT("the car is moving"), ForwardSpeed(*Ref) > 5.0);
		for (int32 i = 0; i < Runs.Num(); ++i)
		{
			const DS::FDSVehicleState* S = FindStep(Runs[i], Step);
			if (!TestTrue(*FString::Printf(TEXT("%.0f fps run reached step 1200"), Rates[i]), S != nullptr)) { continue; }
			const double Err = PositionError(*S, *Ref);
			TestTrue(*FString::Printf(TEXT("%.0f fps vs 60 fps at step 1200: %.3g m < 1e-6 m"), Rates[i], Err), Err < 1e-6);
		}
	});
}
