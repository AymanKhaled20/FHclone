#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Data/DSPhysicalMaterial.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 4.5 in the car: pulling away with one side on ice, and a tight circle, with the rear differential open,
// limited-slip and locked.

namespace
{
	using namespace DS;

	constexpr double FrameDt = 1.0 / 60.0;

	struct FDiffCar : DS::Test::FTestCar
	{
		// On dry asphalt; with bIceLeft the road's left half (under the left wheels) is ice.
		FDiffCar(const FDSDifferentialParams& Rear, bool bIceLeft)
		{
			UWorld* World = TW->Get();
			if (bIceLeft)
			{
				DS::Test::SpawnGround(World, 400.0, 100.0, 1000.0, 200.0);
				UStaticMeshComponent* Ice = DS::Test::SpawnGround(World, 400.0, -100.0, 1000.0, 200.0);
				UDSPhysicalMaterial* M = NewObject<UDSPhysicalMaterial>(GetTransientPackage());
				M->SurfaceId = TEXT("ice");
				Ice->SetPhysMaterialOverride(M);
			}
			else { DS::Test::SpawnGround(World); }
			Spawn();
			Sim->SetDifferential(DiffRear, Rear);
		}

		FVec3d Forward() const { return State().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }); }
		double Speed() const { return Dot(State().Chassis.LinearVelocity, Forward()); }
		double Heading() const { const FVec3d F = Forward(); return std::atan2(F.Y, F.X); } // + to the right
	};

	// How far the rear differential's two outputs turn apart over a stretch of history, rad. Its outputs are the
	// half-shafts' inner ends: the wheel's angle plus its shaft's wind-up. A locked differential allows none, while
	// the wheels themselves part by whatever their shafts wind up.
	double OutputsPart(const TArray<FDSVehicleState>& H, int32 From)
	{
		auto Gap = [&H](int32 i)
		{
			return (H[i].Wheels[RL].SpinAngle + H[i].Driveline.ShaftTwist[RL]) - (H[i].Wheels[RR].SpinAngle + H[i].Driveline.ShaftTwist[RR]);
		};
		double Sum = 0.0, Lo = 0.0, Hi = 0.0;
		for (int32 i = From + 1; i < H.Num(); ++i)
		{
			Sum += std::remainder(Gap(i) - Gap(i - 1), 2.0 * UE_DOUBLE_PI); // the spin angles wrap
			Lo = FMath::Min(Lo, Sum);
			Hi = FMath::Max(Hi, Sum);
		}
		return Hi - Lo;
	}

	struct FLaunch
	{
		double Kmh = 0.0;          // after 3 s flat out
		double MaxWheelGap = 0.0;  // rad/s, largest difference between the rear wheels' speeds
		double LockTorque = 0.0;   // N*m at the end, + towards the right wheel
		double AxleTorque = 0.0;   // N*m into the differential at the end
		double MaxTorqueGap = 0.0; // N*m, largest difference between the rear wheels' drive torques
		double OutputsPart = 0.0;  // rad, how far the differential's outputs turned apart
		double RmsWheelGap = 0.0;  // rad/s, over the last second
		bool bLocked = false;      // at the end
	};

	// Three seconds flat out from rest with the left wheels on ice, steering to stay straight.
	FLaunch SplitLaunch(const FDSDifferentialParams& Rear)
	{
		FDiffCar Car(Rear, true);
		Car.Drive(1.0, [] { FDSVehicleInputs In; In.Brake = 1.0; return In; });
		const int32 From = Car.Sim->GetHistory().Num();
		double PrevHeading = Car.Heading();
		Car.Drive(3.0, [&]
		{
			const double Heading = Car.Heading();
			FDSVehicleInputs In;
			In.Throttle = 1.0;
			In.TCSMode = 0; // the differential alone: traction control would brake the wheel on ice (TCSSpec)
			In.Steer = FMath::Clamp(-(4.0 * Heading + 0.5 * (Heading - PrevHeading) / FrameDt), -1.0, 1.0);
			PrevHeading = Heading;
			return In;
		});
		FLaunch L;
		L.Kmh = Car.Speed() * 3.6;
		L.LockTorque = Car.State().DiffLockTorque[DiffRear];
		// (What the output shaft's own inertia takes of the gearbox's torque does not reach the differential.)
		L.AxleTorque = Car.State().Driveline.InputTorque;
		L.bLocked = Car.State().bDiffLocked[DiffRear];
		const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
		int32 Late = 0;
		for (int32 i = From; i < H.Num(); ++i)
		{
			const double Gap = H[i].Wheels[RL].Omega - H[i].Wheels[RR].Omega;
			L.MaxWheelGap = FMath::Max(L.MaxWheelGap, FMath::Abs(Gap));
			L.MaxTorqueGap = FMath::Max(L.MaxTorqueGap, FMath::Abs(H[i].Wheels[RL].DriveTorque - H[i].Wheels[RR].DriveTorque));
			if (H.Last().SimTime - H[i].SimTime < 1.0) { L.RmsWheelGap += Gap * Gap; ++Late; }
		}
		L.RmsWheelGap = std::sqrt(L.RmsWheelGap / FMath::Max(Late, 1));
		L.OutputsPart = OutputsPart(H, From);
		return L;
	}

	struct FCircle
	{
		double Curvature = 0.0;  // 1/m, yaw rate over speed
		double WheelGap = 0.0;   // rad/s, outer rear wheel minus inner
		double Geometric = 0.0;  // rad/s, what the turn asks of a free-rolling axle
		double Kmh = 0.0;
		double OutputsPart = 0.0; // rad, how far the differential's outputs turned apart
	};

	// Half lock to the right at about 20 km/h: the mean over the last 3 s of 10.
	FCircle TightCircle(const FDSDifferentialParams& Rear)
	{
		FDiffCar Car(Rear, false);
		auto Inputs = [&]
		{
			FDSVehicleInputs In;
			const double Err = 20.0 / 3.6 - Car.Speed();
			In.Throttle = FMath::Clamp(0.1 + 0.3 * Err, 0.0, 1.0);
			In.Steer = 0.5;
			return In;
		};
		Car.Drive(7.0, Inputs);
		const int32 From = Car.Sim->GetHistory().Num();
		Car.Drive(3.0, Inputs);
		const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
		const double Track = Car.Sim->GetParams().Wheels[RR].Hardpoint.Y - Car.Sim->GetParams().Wheels[RL].Hardpoint.Y;
		FCircle C;
		const int32 N = H.Num() - From;
		for (int32 i = From; i < H.Num(); ++i)
		{
			const FDSVehicleState& S = H[i];
			const double Yaw = std::abs(S.Chassis.AngularVelocity.Z);
			const double V = S.Chassis.LinearVelocity.Length();
			C.Curvature += Yaw / V / N;
			C.WheelGap += (S.Wheels[RL].Omega - S.Wheels[RR].Omega) / N; // turning right: the left wheel is the outer one
			C.Geometric += Yaw * Track / S.Wheels[RL].RollingRadius / N;
			C.Kmh += V * 3.6 / N;
		}
		C.OutputsPart = OutputsPart(H, From);
		return C;
	}

	// The limited-slip differential Porsche fits where it fits one: 22 % driving, 27 % on the overrun.
	FDSDifferentialParams Lsd() { return MakeClutchPackDifferential(60.0, 0.22, 0.27); }
}

BEGIN_DEFINE_SPEC(FDSDifferentialSpec, "DriveSim.Sim.Differential", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSDifferentialSpec)

void FDSDifferentialSpec::Define()
{
	It("pulls away with one side on ice: open spins the wheel on ice, limited-slip does better, locked best", [this]()
	{
		const FLaunch Open = SplitLaunch(MakeOpenDifferential());
		const FLaunch Slip = SplitLaunch(Lsd());
		const FLaunch Locked = SplitLaunch(MakeLockedDifferential());
		AddInfo(FString::Printf(TEXT("3 s flat out, left wheels on ice: open %.1f km/h (rear wheels up to %.0f rad/s apart); limited-slip %.1f km/h (%.0f rad/s, %.0f Nm to the right wheel); locked %.1f km/h (%.0f Nm)"),
			Open.Kmh, Open.MaxWheelGap, Slip.Kmh, Slip.MaxWheelGap, Slip.LockTorque, Locked.Kmh, Locked.LockTorque));
		AddInfo(FString::Printf(TEXT("locked: its outputs part by %.2g rad in 3 s; the wheels, on their shafts, by up to %.1f rad/s (rms %.2f rad/s over the last second)"),
			Locked.OutputsPart, Locked.MaxWheelGap, Locked.RmsWheelGap));
		TestTrue(TEXT("open: the wheel on ice runs away from the other"), Open.MaxWheelGap > 30.0);
		TestTrue(TEXT("open: the wheel with grip never gets more torque than the one on ice"), Open.LockTorque == 0.0 && Open.MaxTorqueGap == 0.0);
		const double Capacity = 60.0 + (Slip.AxleTorque >= 0.0 ? 0.22 : 0.27) * FMath::Abs(Slip.AxleTorque);
		TestTrue(*FString::Printf(TEXT("limited-slip, slipping: the torque difference is its capacity at %.0f Nm in (%.1f vs %.1f Nm)"), Slip.AxleTorque, Slip.LockTorque, Capacity),
			!Slip.bLocked && FMath::Abs(Slip.LockTorque - Capacity) < 1e-6);
		TestTrue(*FString::Printf(TEXT("limited-slip is at least a quarter quicker than open (%.1f vs %.1f km/h)"), Slip.Kmh, Open.Kmh), Slip.Kmh > 1.25 * Open.Kmh);
		TestTrue(TEXT("limited-slip sends torque to the wheel with grip"), Slip.LockTorque > 60.0);
		TestTrue(*FString::Printf(TEXT("locked is at least half again quicker than limited-slip (%.1f vs %.1f km/h)"), Locked.Kmh, Slip.Kmh), Locked.Kmh > 1.5 * Slip.Kmh);
		TestTrue(*FString::Printf(TEXT("locked: the differential's outputs never part (%.2g rad)"), Locked.OutputsPart), Locked.OutputsPart < 1e-3);
		TestTrue(*FString::Printf(TEXT("locked: the wheels differ only as their shafts wind (%.1f against %.0f rad/s open)"), Locked.MaxWheelGap, Open.MaxWheelGap),
			Locked.MaxWheelGap < 0.1 * Open.MaxWheelGap);
	});

	It("turns a tight circle: open lets the rear wheels differ as the turn asks, locked drags them and runs wide", [this]()
	{
		const FCircle Open = TightCircle(MakeOpenDifferential());
		const FCircle Locked = TightCircle(MakeLockedDifferential());
		AddInfo(FString::Printf(TEXT("half lock at 20 km/h: open %.1f m radius at %.1f km/h, rear wheels %.2f rad/s apart (geometry %.2f); locked %.1f m radius at %.1f km/h, %.2g rad/s apart"),
			1.0 / Open.Curvature, Open.Kmh, Open.WheelGap, Open.Geometric, 1.0 / Locked.Curvature, Locked.Kmh, Locked.WheelGap));
		TestTrue(*FString::Printf(TEXT("open: the wheels differ by the turn's geometry, within 10 %% (%.2f vs %.2f rad/s)"), Open.WheelGap, Open.Geometric),
			std::abs(Open.WheelGap / Open.Geometric - 1.0) < 0.10);
		TestTrue(*FString::Printf(TEXT("locked: its outputs turn as one (%.2g rad apart in 3 s), the wheels with them (%.2g rad/s)"), Locked.OutputsPart, Locked.WheelGap),
			Locked.OutputsPart < 1e-3 && std::abs(Locked.WheelGap) < 0.05);
		TestTrue(*FString::Printf(TEXT("locked runs at least 10 %% wider (%.1f vs %.1f m)"), 1.0 / Locked.Curvature, 1.0 / Open.Curvature), Locked.Curvature < 0.9 * Open.Curvature);
	});

	It("locks harder on the overrun than on the throttle in a turn: 27 % against 22 %", [this]()
	{
		// Half lock in 1st on the paddles: 6 s on the throttle into the circle, then a hard pull and a lift. (Since the
		// anti-roll bars of Phase 5.1 the light inner wheel needs a hard pull to slip the differential on the throttle.)
		FDiffCar Car(Lsd(), false);
		auto Inputs = [&](double Throttle)
		{
			FDSVehicleInputs In;
			In.GearboxMode = 1;
			In.Throttle = Throttle;
			In.TCSMode = 0; // the hard pull has to slip the inner wheel, which traction control would stop
			In.Steer = 0.5;
			return In;
		};
		Car.Drive(6.0, [&] { return Inputs(FMath::Clamp(0.1 + 0.3 * (25.0 / 3.6 - Car.Speed()), 0.0, 1.0)); });
		const int32 From = Car.Sim->GetHistory().Num();
		Car.Drive(1.0, [&] { return Inputs(0.8); });
		Car.Drive(2.0, [&] { return Inputs(0.0); });
		const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
		int32 Power = 0, Coast = 0, LockedCoast = 0, LightCoast = 0;
		double PowerLock = 0.0, PowerIn = 0.0, CoastLock = 0.0, CoastIn = 0.0, WorstError = 0.0;
		for (int32 i = From; i < H.Num(); ++i)
		{
			const FDSVehicleState& S = H[i];
			const double In = S.Driveline.InputTorque; // into the differential
			if (S.SimTime - H[From].SimTime > 1.0) { (S.bDiffLocked[DiffRear] ? LockedCoast : LightCoast) += S.bDiffLocked[DiffRear] || FMath::Abs(In) < 100.0 ? 1 : 0; }
			if (S.bDiffLocked[DiffRear] || FMath::Abs(In) < 100.0) { continue; }
			const double Lock = FMath::Abs(S.DiffLockTorque[DiffRear]);
			WorstError = FMath::Max(WorstError, FMath::Abs(Lock - (60.0 + (In >= 0.0 ? 0.22 : 0.27) * FMath::Abs(In))));
			(In >= 0.0 ? Power : Coast) += 1;
			(In >= 0.0 ? PowerLock : CoastLock) += Lock;
			(In >= 0.0 ? PowerIn : CoastIn) += FMath::Abs(In);
		}
		AddInfo(FString::Printf(TEXT("slipping in the turn: on the throttle %.0f Nm across at %.0f Nm in (%d steps); on the overrun %.0f Nm across at %.0f Nm in (%d steps); worst error %.2g Nm; after the lift %d steps locked, %d under 100 Nm"),
			PowerLock / FMath::Max(Power, 1), PowerIn / FMath::Max(Power, 1), Power, CoastLock / FMath::Max(Coast, 1), CoastIn / FMath::Max(Coast, 1), Coast, WorstError, LockedCoast, LightCoast));
		// On the overrun the clutch pack holds the turn locked most of the time (the bars share the rear load, so the
		// inner wheel scrubs only lightly); the steps it slips each check the rule exactly.
		TestTrue(TEXT("slips on the throttle and on the overrun"), Power > 100 && Coast > 10);
		TestTrue(*FString::Printf(TEXT("the torque across is 60 Nm + 22 %% of the input driving, 27 %% coasting (worst error %.2g Nm)"), WorstError), WorstError < 1e-6);
		TestTrue(TEXT("left wheel outside: the lock sends torque to the inner right wheel"), Car.State().DiffLockTorque[DiffRear] > 0.0);
	});

	It("keeps a differential swapped before play begins", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		DS::Test::SpawnGround(World);
		const FTransform Spawn(FVector(0.0, 0.0, DS::Units::MToCm(DS::Test::FullExtensionHeight(GetDefault<ADSVehiclePawn>()->GetSim()->GetParams()))));
		ADSVehiclePawn* Car = World->SpawnActorDeferred<ADSVehiclePawn>(ADSVehiclePawn::StaticClass(), Spawn);
		Car->bKeyboardDriving = false;
		Car->GetSim()->SetDifferential(DiffRear, MakeLockedDifferential());
		Car->FinishSpawning(Spawn);
		UDSVehicleSimComponent* Sim = Car->GetSim();
		FDSVehicleInputs In;
		In.Throttle = 0.3;
		In.Steer = 0.5;
		for (int32 i = 0; i < FMath::CeilToInt32(4.0 / FrameDt); ++i)
		{
			Sim->SetDriverInputs(In);
			TW->Tick(FrameDt);
		}
		const FDSVehicleState& S = Sim->GetState();
		AddInfo(FString::Printf(TEXT("after 4 s turning: rear wheels %.2g rad/s apart at %.1f km/h"), S.Wheels[RL].Omega - S.Wheels[RR].Omega, S.Chassis.LinearVelocity.Length() * 3.6));
		TestTrue(TEXT("the component reports the locked differential"), Sim->GetParams().Differential[DiffRear].Type == EDSDifferentialType::Locked);
		// (The wheels differ by what their shafts are winding up; an open differential would leave them rad/s apart.)
		TestTrue(TEXT("and the model runs it"), S.bDiffLocked[DiffRear] && std::abs(S.Wheels[RL].Omega - S.Wheels[RR].Omega) < 0.1 && S.Chassis.LinearVelocity.Length() > 2.0);
	});

	It("fits the 911 Carrera with an open rear differential, as Porsche does", [this]()
	{
		const FDSVehicleParams& P = GetDefault<ADSVehiclePawn>()->GetSim()->GetParams();
		TestTrue(TEXT("rear-wheel drive"), P.IsAxleDriven(DiffRear) && !P.IsAxleDriven(DiffFront));
		TestTrue(TEXT("open"), P.Differential[DiffRear].Type == EDSDifferentialType::Open);
	});
}
