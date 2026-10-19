#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Data/DSPhysicalMaterial.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 3.5: the surface under the tyres changes how the car brakes, corners and rolls. The car runs up to speed on
// dry asphalt, then drives onto a test surface 600 m down the road.

namespace
{
	using namespace DS;

	constexpr double FrameDt = 1.0 / 60.0;
	constexpr double G = 9.80665;
	constexpr double TestStartX = 600.0; // m: the test surface begins here

	FVec3d BodyForward(const FDSVehicleState& S) { return S.Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }); }
	double Forward(const FDSVehicleState& S) { return Dot(S.Chassis.LinearVelocity, BodyForward(S)); }

	FDSVehicleInputs HoldSpeed(const FDSVehicleState& S, double Target)
	{
		const double Err = Target - Forward(S);
		FDSVehicleInputs In;
		In.Throttle = FMath::Clamp(0.08 + 0.15 * Err, 0.0, 1.0);
		In.Brake = FMath::Clamp(-0.1 * Err, 0.0, 1.0);
		return In;
	}

	struct FTestSurface
	{
		FName Id;
		float Wetness = 0.f;
		float WaterDepth = 0.f; // m
	};

	struct FSurfaceRun
	{
		TUniquePtr<DS::Test::FTestWorld> TW;
		ADSVehiclePawn* Car = nullptr;

		const FDSVehicleState& State() const { return Car->GetSim()->GetState(); }

		template <typename F>
		void Drive(double Seconds, F&& Fn)
		{
			for (int32 i = 0, N = FMath::CeilToInt32(Seconds / FrameDt); i < N; ++i)
			{
				Car->GetSim()->SetDriverInputs(Fn(State()));
				TW->Tick(FrameDt);
			}
		}

		// Holds Speed until the whole car is on the test surface; false if it never got there.
		bool RunOnto(double Speed)
		{
			double T = 0.0;
			while (State().Wheels[RL].ContactPoint.X < TestStartX + 2.0 || State().Wheels[RR].ContactPoint.X < TestStartX + 2.0)
			{
				if ((T += FrameDt) > 60.0) { return false; }
				Car->GetSim()->SetDriverInputs(HoldSpeed(State(), Speed));
				TW->Tick(FrameDt);
			}
			return true;
		}
	};

	FSurfaceRun MakeScene(const FTestSurface& Surface)
	{
		FSurfaceRun S;
		S.TW = DS::Test::SpawnTestWorld();
		UWorld* World = S.TW->Get();
		DS::Test::SpawnGround(World, TestStartX / 2.0 - 250.0, 0.0, TestStartX + 500.0, 200.0); // dry run-up: x -550..600
		UStaticMeshComponent* Test = DS::Test::SpawnGround(World, TestStartX + 1000.0, 0.0, 2000.0, 400.0);
		UDSPhysicalMaterial* M = NewObject<UDSPhysicalMaterial>(GetTransientPackage());
		M->SurfaceId = Surface.Id;
		M->Wetness = Surface.Wetness;
		M->WaterDepth = Surface.WaterDepth;
		Test->SetPhysMaterialOverride(M);
		S.Car = DS::Test::SpawnCar(World, 0.0);
		S.Car->GetSim()->bRecordHistory = false;
		return S;
	}

	// Full brakes from 80 km/h on the surface: the mean deceleration down to 20 km/h, in g.
	double BrakingG(const FTestSurface& Surface)
	{
		FSurfaceRun S = MakeScene(Surface);
		if (!S.RunOnto(80.0 / 3.6)) { return -1.0; }
		const double V0 = Forward(S.State());
		const FVec3d P0 = S.State().Chassis.Position;
		const double V1 = 20.0 / 3.6;
		double Dist = -1.0;
		FDSVehicleInputs In;
		In.Brake = 1.0;
		for (int32 i = 0, N = FMath::CeilToInt32(40.0 / FrameDt); i < N && Dist < 0.0; ++i) // ice needs ~20 s
		{
			S.Car->GetSim()->SetDriverInputs(In);
			S.TW->Tick(FrameDt);
			if (Forward(S.State()) < V1) { Dist = (S.State().Chassis.Position - P0).Length(); }
		}
		return Dist > 0.0 ? (V0 * V0 - V1 * V1) / (2.0 * G * Dist) : 0.0;
	}

	// Speed held at 60 km/h while the steering winds on over 6 s: the most horizontal acceleration the tyres made
	// (0.5 s window), in g. Bounded by the friction however the car ends up.
	double CorneringG(const FTestSurface& Surface)
	{
		FSurfaceRun S = MakeScene(Surface);
		if (!S.RunOnto(60.0 / 3.6)) { return -1.0; }
		constexpr int32 Window = 30;
		TArray<FVec3d> Vel;
		double T = 0.0, Max = 0.0;
		S.Drive(6.0, [&](const FDSVehicleState& St)
		{
			Vel.Add(St.Chassis.LinearVelocity);
			if (Vel.Num() > Window)
			{
				FVec3d A = (Vel.Last() - Vel[Vel.Num() - 1 - Window]) / (Window * FrameDt);
				A.Z = 0.0;
				Max = std::max(Max, A.Length() / G);
			}
			FDSVehicleInputs In = HoldSpeed(St, 60.0 / 3.6);
			In.Steer = 0.6 * std::min((T += FrameDt) / 6.0, 1.0);
			return In;
		});
		return Max;
	}

	// Coasting in neutral from 60 km/h: the mean deceleration over 3 s, in g.
	double CoastG(const FTestSurface& Surface)
	{
		FSurfaceRun S = MakeScene(Surface);
		if (!S.RunOnto(60.0 / 3.6)) { return -1.0; }
		const double V0 = Forward(S.State());
		S.Drive(3.0, [](const FDSVehicleState&) { return FDSVehicleInputs(); });
		return (V0 - Forward(S.State())) / (3.0 * G);
	}

	const FTestSurface Dry = { TEXT("asphalt") };
	const FTestSurface Wet = { TEXT("asphalt"), 1.f, 0.f };
	const FTestSurface Gravel = { TEXT("gravel") };
	const FTestSurface Grass = { TEXT("grass") };
	const FTestSurface Ice = { TEXT("ice") };
	const FTestSurface Flooded = { TEXT("asphalt"), 1.f, 0.008f };
}

BEGIN_DEFINE_SPEC(FDSSurfaceGripSpec, "DriveSim.Sim.SurfaceGrip", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSSurfaceGripSpec)

void FDSSurfaceGripSpec::Define()
{
	It("brakes by the surface friction: dry > wet > gravel > grass > ice", [this]()
	{
		const double D = BrakingG(Dry), W = BrakingG(Wet), Gr = BrakingG(Gravel), Gs = BrakingG(Grass), I = BrakingG(Ice);
		AddInfo(FString::Printf(TEXT("80-20 km/h full brakes (locked, no ABS): dry %.2f g, wet %.2f, gravel %.2f, grass %.2f, ice %.2f; vs dry %.2f / %.2f / %.2f / %.2f"),
			D, W, Gr, Gs, I, W / D, Gr / D, Gs / D, I / D));
		TestTrue(TEXT("dry braking above 0.7 g"), D > 0.7);
		TestTrue(TEXT("wet: 0.5-0.8 of dry (table 0.65)"), W / D > 0.5 && W / D < 0.8);
		TestTrue(TEXT("gravel: 0.45-0.8 of dry (table 0.60)"), Gr / D > 0.45 && Gr / D < 0.8);
		TestTrue(TEXT("grass: 0.25-0.55 of dry (table 0.40)"), Gs / D > 0.25 && Gs / D < 0.55);
		TestTrue(TEXT("ice: under 0.2 of dry (table 0.10)"), I / D < 0.2);
		TestTrue(TEXT("in order"), D > W && W > Gr && Gr > Gs && Gs > I);
	});

	It("corners by the surface friction: wet asphalt holds about 0.65 of dry", [this]()
	{
		const double D = CorneringG(Dry), W = CorneringG(Wet), Gs = CorneringG(Grass);
		AddInfo(FString::Printf(TEXT("ramp steer at 60 km/h, peak horizontal accel: dry %.2f g, wet %.2f g (%.2f), grass %.2f g (%.2f)"),
			D, W, W / D, Gs, Gs / D));
		TestTrue(TEXT("dry above 0.85 g"), D > 0.85);
		TestTrue(TEXT("wet: 0.5-0.8 of dry"), W / D > 0.5 && W / D < 0.8);
		TestTrue(TEXT("grass: 0.25-0.6 of dry"), Gs / D > 0.25 && Gs / D < 0.6);
	});

	It("rolls harder on grass and gravel than on asphalt", [this]()
	{
		const double A = CoastG(Dry), Gr = CoastG(Gravel), Gs = CoastG(Grass);
		AddInfo(FString::Printf(TEXT("coasting from 60 km/h: asphalt %.3f g, gravel %.3f g, grass %.3f g"), A, Gr, Gs));
		TestTrue(TEXT("gravel adds 0.01-0.04 g (table Crr +0.02)"), Gr - A > 0.01 && Gr - A < 0.04);
		TestTrue(TEXT("grass adds 0.015-0.05 g (table Crr +0.03)"), Gs - A > 0.015 && Gs - A < 0.05);
	});

	It("aquaplanes on 8 mm of standing water at 140 km/h but not at 60", [this]()
	{
		double Share[2] = {};
		const double Speeds[2] = { 60.0, 140.0 };
		for (int k = 0; k < 2; ++k)
		{
			FSurfaceRun S = MakeScene(Flooded);
			if (!TestTrue(TEXT("reached the water"), S.RunOnto(Speeds[k] / 3.6))) { return; }
			S.Drive(0.3, [&](const FDSVehicleState& St) { return HoldSpeed(St, Speeds[k] / 3.6); });
			const FDSWheelState& Front = S.State().Wheels[FL];
			Share[k] = 0.5 * (Front.RoadShare + S.State().Wheels[FR].RoadShare);
			TestTrue(TEXT("the patch sees the water"), std::abs(Front.WaterDepth - 0.008) < 1e-4 && Front.Wetness > 0.99);
		}
		AddInfo(FString::Printf(TEXT("front tyres' share of load on the road: %.2f at 60 km/h, %.2f at 140 km/h"), Share[0], Share[1]));
		TestTrue(TEXT("60 km/h: the tyre stays on the road"), Share[0] > 0.95);
		TestTrue(TEXT("140 km/h: the tyre rides on the water"), Share[1] < 0.3);
	});
}
