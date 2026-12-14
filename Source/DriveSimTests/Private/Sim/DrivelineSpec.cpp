#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 4.6 in the car: the half-shafts wind up and ring. A lift in 2nd shunts, a launch on reduced shaft damping
// hops, and lifting in a corner tucks the nose in further in gear than out of it. Docs/Physics/10-driveline.md.

namespace
{
	using namespace DS;

	constexpr double TwoPi = 6.283185307179586;

	struct FDrivelineCar : DS::Test::FTestCar
	{
		// On an 8 km strip, 400 m wide.
		FDrivelineCar()
		{
			DS::Test::SpawnGround(TW->Get(), 3000.0, 0.0, 8000.0, 400.0);
			Spawn();
		}

		// The car's own shafts with another damping, or rigid ones (no stiffness).
		void SetShafts(double Stiffness, double Damping)
		{
			FDSDrivelineParams D = Sim->GetParams().Driveline;
			D.ShaftStiffness = Stiffness;
			D.ShaftDamping = Damping;
			Sim->SetDriveline(D);
		}

		int32 Mark() const { return Sim->GetHistory().Num(); }
	};

	FDSVehicleInputs Pedals(double Throttle, double Brake = 0.0, bool bPaddles = false)
	{
		FDSVehicleInputs In;
		In.Throttle = Throttle;
		In.Brake = Brake;
		In.TCSMode = 0; // the driveline alone: traction control would smother the launch's hop
		if (bPaddles) { In.GearboxMode = static_cast<uint8>(EDSGearboxMode::Manual); }
		return In;
	}

	// Torque the two rear half-shafts put on their wheels.
	double ShaftTorque(const FDSVehicleState& S) { return S.Wheels[RL].DriveTorque + S.Wheels[RR].DriveTorque; }
	// How fast the rear shafts are winding up: the output shaft's speed over the rear wheels' mean.
	double WindRate(const FDSVehicleState& S) { return S.Driveline.Omega - 0.5 * (S.Wheels[RL].Omega + S.Wheels[RR].Omega); }

	struct FLine
	{
		double Hz = 0.0;
		double Amplitude = 0.0; // of the sine at Hz, in the signal's unit
	};

	// The strongest spectral line of X between two frequencies: mean removed, Hann window, 0.25 Hz steps.
	FLine StrongestLine(const TArray<double>& X, double Rate, double FromHz, double ToHz)
	{
		const int32 N = X.Num();
		FLine Best;
		if (N < 8) { return Best; }
		double Mean = 0.0;
		for (double V : X) { Mean += V / N; }
		for (double Hz = FromHz; Hz <= ToHz + 1e-9; Hz += 0.25)
		{
			double Re = 0.0, Im = 0.0, Sum = 0.0;
			for (int32 n = 0; n < N; ++n)
			{
				const double W = 0.5 - 0.5 * std::cos(TwoPi * n / (N - 1));
				const double Phase = TwoPi * Hz * n / Rate;
				Re += W * (X[n] - Mean) * std::cos(Phase);
				Im += W * (X[n] - Mean) * std::sin(Phase);
				Sum += W;
			}
			const double Amplitude = 2.0 * std::hypot(Re, Im) / Sum;
			if (Amplitude > Best.Amplitude) { Best = { Hz, Amplitude }; }
		}
		return Best;
	}

	struct FLift
	{
		double TorqueBefore = 0.0; // N*m on the rear shafts as the pedal comes up
		double TorqueAfter = 0.0;  // settled on the overrun
		double Undershoot = 0.0;   // how far past the settled torque the shafts swing, as a share of the step
		FLine Ring;                // the shunt: strongest line of the shaft torque about its settled value, 1.5-10 Hz
		double Kmh = 0.0;
		double Rpm = 0.0;
	};

	// Half throttle in 2nd on the paddles, then the pedal comes straight up.
	FLift LiftInSecond(const TFunction<void(FDrivelineCar&)>& Setup)
	{
		FDrivelineCar Car;
		Setup(Car);
		Car.Hold(1.0, Pedals(0.0, 1.0, true));
		FDSVehicleInputs In = Pedals(0.5, 0.0, true);
		Car.Hold(1.5, In);
		++In.ShiftUps;
		Car.Hold(2.5, In);
		FLift L;
		L.Kmh = Car.Kmh();
		L.Rpm = Units::RadSToRpm(Car.State().Powertrain.Engine.Omega);
		L.TorqueBefore = ShaftTorque(Car.State());
		const int32 From = Car.Mark();
		In.Throttle = 0.0;
		Car.Hold(1.5, In);
		const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
		const double T0 = H[From].SimTime;
		const double Rate = (H.Num() - 1 - From) / (H.Last().SimTime - T0);
		int32 Count = 0;
		for (int32 i = From; i < H.Num(); ++i)
		{
			if (H[i].SimTime - T0 >= 1.0) { L.TorqueAfter += ShaftTorque(H[i]); ++Count; }
		}
		L.TorqueAfter /= FMath::Max(Count, 1);
		double Lowest = L.TorqueBefore;
		TArray<double> Residual;
		for (int32 i = From; i < H.Num(); ++i)
		{
			const double T = H[i].SimTime - T0;
			if (T < 0.6) { Lowest = FMath::Min(Lowest, ShaftTorque(H[i])); }
			if (T >= 0.1 && T < 1.1) { Residual.Add(ShaftTorque(H[i]) - L.TorqueAfter); }
		}
		L.Undershoot = (L.TorqueAfter - Lowest) / FMath::Max(L.TorqueBefore - L.TorqueAfter, 1.0);
		L.Ring = StrongestLine(Residual, Rate, 1.5, 10.0);
		return L;
	}

	struct FHop
	{
		FLine Line;        // strongest line of the rear shafts' winding rate, 5-30 Hz, rad/s
		double Rms = 0.0;  // rad/s, of that rate
		double Kmh = 0.0;  // after 3 s
		double MaxSlip = 0.0; // largest rear slip ratio
	};

	// Flat out from rest for 3 s; the oscillation from 0.4 s on.
	FHop Launch(const TFunction<void(FDrivelineCar&)>& Setup)
	{
		FDrivelineCar Car;
		Setup(Car);
		Car.Hold(1.0, Pedals(0.0, 1.0));
		const int32 From = Car.Mark();
		Car.Hold(3.0, Pedals(1.0));
		const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
		const double T0 = H[From].SimTime;
		const double Rate = (H.Num() - 1 - From) / (H.Last().SimTime - T0);
		TArray<double> X;
		FHop Out;
		for (int32 i = From; i < H.Num(); ++i)
		{
			Out.MaxSlip = FMath::Max(Out.MaxSlip, FMath::Max(H[i].Wheels[RL].SlipRatio, H[i].Wheels[RR].SlipRatio));
			if (H[i].SimTime - T0 < 0.4) { continue; }
			X.Add(WindRate(H[i]));
			Out.Rms += WindRate(H[i]) * WindRate(H[i]);
		}
		Out.Rms = std::sqrt(Out.Rms / FMath::Max(X.Num(), 1));
		Out.Line = StrongestLine(X, Rate, 5.0, 30.0);
		Out.Kmh = Car.Kmh();
		return Out;
	}

	struct FTuckIn
	{
		double Before = 0.0; // 1/m, the circle's curvature (yaw rate over speed) before the lift
		double Peak = 0.0;   // 1/m, the tightest within 2 s of it
		double Kmh = 0.0;
		double LatG = 0.0;
		double RearTorque = 0.0; // N*m on the rear shafts 0.5 s after the lift
	};

	// A steady right-hand circle in 3rd on the paddles, then the pedal comes up, in gear or with the gearbox in neutral.
	FTuckIn LiftInCorner(bool bNeutral)
	{
		FDrivelineCar Car;
		Car.Hold(1.0, Pedals(0.0, 1.0, true));
		FDSVehicleInputs In = Pedals(0.6, 0.0, true);
		Car.Hold(2.0, In);
		++In.ShiftUps;
		Car.Hold(1.5, In);
		++In.ShiftUps;
		// Into the corner at 80 km/h, well inside the tyres' limit.
		constexpr double Target = 80.0 / 3.6, Steer = 0.06;
		auto Circle = [&]
		{
			FDSVehicleInputs C = In;
			const double V = Car.State().Chassis.LinearVelocity.Length();
			C.Throttle = FMath::Clamp(0.25 + 0.25 * (Target - V), 0.0, 1.0);
			C.Steer = Steer;
			return C;
		};
		Car.Drive(8.0, Circle);
		auto Curvature = [](const FDSVehicleState& S) { return S.Chassis.AngularVelocity.Z / FMath::Max(S.Chassis.LinearVelocity.Length(), 1.0); };
		FTuckIn T;
		const int32 Steady = Car.Mark();
		Car.Drive(1.0, Circle);
		const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
		for (int32 i = Steady; i < H.Num(); ++i) { T.Before += Curvature(H[i]) / (H.Num() - Steady); }
		T.Kmh = Car.Kmh();
		T.LatG = T.Before * FMath::Square(Car.Kmh() / 3.6) / 9.80665;
		const int32 From = Car.Mark();
		FDSVehicleInputs Lift = In;
		Lift.Throttle = 0.0;
		Lift.Steer = Steer;
		if (bNeutral) { Lift.Gear = 0; }
		Car.Hold(2.0, Lift);
		const TArray<FDSVehicleState>& H2 = Car.Sim->GetHistory();
		// Smoothed over 0.1 s, so one step's yaw-rate ripple does not count as the peak.
		const int32 Window = 50;
		for (int32 i = From; i + Window <= H2.Num(); ++i)
		{
			double Mean = 0.0;
			for (int32 k = 0; k < Window; ++k) { Mean += Curvature(H2[i + k]) / Window; }
			T.Peak = FMath::Max(T.Peak, Mean);
		}
		const double T0 = H2[From].SimTime;
		for (int32 i = From; i < H2.Num(); ++i)
		{
			if (H2[i].SimTime - T0 >= 0.5) { T.RearTorque = ShaftTorque(H2[i]); break; }
		}
		return T;
	}
}

BEGIN_DEFINE_SPEC(FDSDrivelineSpec, "DriveSim.Sim.Driveline", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSDrivelineSpec)

void FDSDrivelineSpec::Define()
{
	It("gives the hero car compliant half-shafts, its gearbox's inertia and each gear's efficiency", [this]()
	{
		FDrivelineCar Car;
		const FDSVehicleParams& P = Car.Sim->GetParams();
		TestTrue(*FString::Printf(TEXT("half-shafts from the data (%.0f N*m/rad, %.1f N*m*s/rad)"), P.Driveline.ShaftStiffness, P.Driveline.ShaftDamping),
			P.Driveline.ShaftStiffness > 4000.0 && P.Driveline.ShaftStiffness < 12000.0 && P.Driveline.ShaftDamping > 0.0);
		TestTrue(TEXT("an output inertia and the input shafts'"), P.Driveline.OutputInertia > 0.0 && P.Gearbox.InputShaftInertia > 0.0);
		TestEqual(TEXT("an efficiency for each gear"), static_cast<int32>(P.Gearbox.GearEfficiency.size()), NumGears(P.Gearbox));
		TestTrue(*FString::Printf(TEXT("1st %.3f below 6th %.3f"), GearEfficiency(P.Gearbox, 1), GearEfficiency(P.Gearbox, 6)), GearEfficiency(P.Gearbox, 1) < GearEfficiency(P.Gearbox, 6));
		// Driving, the shafts are wound up by the torque they carry.
		Car.Hold(1.0, Pedals(0.0, 1.0, true));
		Car.Hold(2.0, Pedals(0.3, 0.0, true));
		const FDSVehicleState& S = Car.State();
		const double Expected = S.Wheels[RL].DriveTorque / P.Driveline.ShaftStiffness;
		AddInfo(FString::Printf(TEXT("at 30 %% pedal in 1st: %.0f Nm a shaft, wound up %.2f deg (T / k = %.2f deg)"), S.Wheels[RL].DriveTorque,
			FMath::RadiansToDegrees(S.Driveline.ShaftTwist[RL]), FMath::RadiansToDegrees(Expected)));
		TestTrue(TEXT("wound up by T / k"), S.Wheels[RL].DriveTorque > 50.0 && FMath::Abs(S.Driveline.ShaftTwist[RL] / Expected - 1.0) < 0.1);
		TestTrue(TEXT("the front shafts carry nothing"), S.Driveline.ShaftTwist[FL] == 0.0 && S.Wheels[FL].DriveTorque == 0.0);
	});

	It("keeps half-shafts swapped before play begins, remembers the car's own, and refuses ones that cannot run", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		DS::Test::SpawnGround(World);
		const FDSDrivelineParams Own = GetDefault<ADSVehiclePawn>()->GetSim()->GetParams().Driveline;
		const FTransform Spawn(FVector(0.0, 0.0, DS::Units::MToCm(DS::Test::FullExtensionHeight(GetDefault<ADSVehiclePawn>()->GetSim()->GetParams()))));
		ADSVehiclePawn* Car = World->SpawnActorDeferred<ADSVehiclePawn>(ADSVehiclePawn::StaticClass(), Spawn);
		Car->bKeyboardDriving = false;
		FDSDrivelineParams Rigid = Own;
		Rigid.ShaftStiffness = Rigid.ShaftDamping = 0.0;
		Car->GetSim()->SetDriveline(Rigid);
		FDSDrivelineParams Bad = Own;
		Bad.ShaftStiffness = -1.0;
		AddExpectedError(TEXT("SetDriveline ignored"), EAutomationExpectedErrorFlags::Contains, 1);
		Car->GetSim()->SetDriveline(Bad);
		Car->FinishSpawning(Spawn);
		UDSVehicleSimComponent* Sim = Car->GetSim();
		FDSVehicleInputs In;
		In.Throttle = 0.3;
		for (int32 i = 0; i < FMath::CeilToInt32(2.0 / DS::Test::FTestCar::FrameDt); ++i)
		{
			Sim->SetDriverInputs(In);
			TW->Tick(DS::Test::FTestCar::FrameDt);
		}
		const FDSVehicleState& S = Sim->GetState();
		TestTrue(TEXT("the component reports the rigid shafts, not the refused ones"), !HasCompliantShafts(Sim->GetParams().Driveline));
		TestTrue(*FString::Printf(TEXT("and the model runs them: %.0f Nm a shaft and nothing wound up"), S.Wheels[RL].DriveTorque),
			S.Wheels[RL].DriveTorque > 50.0 && S.Driveline.ShaftTwist[RL] == 0.0);
		TestTrue(TEXT("the car's own shafts are remembered"), Own.ShaftStiffness > 0.0 && Sim->GetDefaultDriveline().ShaftStiffness == Own.ShaftStiffness
			&& Sim->GetDefaultDriveline().ShaftDamping == Own.ShaftDamping);
	});

	It("shunts when the pedal comes up in 2nd, and not on rigid shafts", [this]()
	{
		const FLift Fitted = LiftInSecond([](FDrivelineCar&) {});
		const FLift Soft = LiftInSecond([](FDrivelineCar& Car) { Car.SetShafts(Car.Sim->GetParams().Driveline.ShaftStiffness, 3.0); });
		const FLift Rigid = LiftInSecond([](FDrivelineCar& Car) { Car.SetShafts(0.0, 0.0); });
		auto Describe = [this](const TCHAR* Name, const FLift& L)
		{
			AddInfo(FString::Printf(TEXT("%s: lift at %.0f km/h, %.0f rpm; shaft torque %.0f -> %.0f Nm, swinging %.0f %% of the step past it; strongest line %.2f Hz, %.0f Nm"),
				Name, L.Kmh, L.Rpm, L.TorqueBefore, L.TorqueAfter, L.Undershoot * 100.0, L.Ring.Hz, L.Ring.Amplitude));
		};
		Describe(TEXT("fitted shafts"), Fitted);
		Describe(TEXT("a tenth of the damping"), Soft);
		Describe(TEXT("rigid shafts"), Rigid);
		TestTrue(TEXT("the lift takes the shafts from drive to overrun"), Fitted.TorqueBefore > 200.0 && Fitted.TorqueAfter < 0.0);
		// The engine's inertia through 2nd against the car on its tyres, on the two shafts: a few hertz.
		TestTrue(*FString::Printf(TEXT("the shunt rings at 2-8 Hz (%.2f Hz)"), Soft.Ring.Hz), Soft.Ring.Hz >= 2.0 && Soft.Ring.Hz <= 8.0);
		TestTrue(*FString::Printf(TEXT("the shafts swing well past the settled torque (%.0f %% of the step)"), Fitted.Undershoot * 100.0), Fitted.Undershoot > 0.2);
		TestTrue(*FString::Printf(TEXT("the fitted damping quiets it (%.0f Nm against %.0f Nm)"), Fitted.Ring.Amplitude, Soft.Ring.Amplitude), Fitted.Ring.Amplitude < 0.8 * Soft.Ring.Amplitude);
		TestTrue(*FString::Printf(TEXT("rigid shafts follow the engine with no swing (%.0f %%, %.0f Nm)"), Rigid.Undershoot * 100.0, Rigid.Ring.Amplitude),
			Rigid.Undershoot < 0.1 && Rigid.Ring.Amplitude < 0.25 * Fitted.Ring.Amplitude);
	});

	It("hops on a launch with the shaft damping reduced, and not as fitted", [this]()
	{
		const FHop Fitted = Launch([](FDrivelineCar&) {});
		const FHop Soft = Launch([](FDrivelineCar& Car) { Car.SetShafts(Car.Sim->GetParams().Driveline.ShaftStiffness, 1.0); });
		const FHop Rigid = Launch([](FDrivelineCar& Car) { Car.SetShafts(0.0, 0.0); });
		auto Describe = [this](const TCHAR* Name, const FHop& L)
		{
			AddInfo(FString::Printf(TEXT("%s: %.1f km/h after 3 s, rear slip up to %.2f; winding rate rms %.3f rad/s, strongest line %.2f Hz at %.3f rad/s"),
				Name, L.Kmh, L.MaxSlip, L.Rms, L.Line.Hz, L.Line.Amplitude));
		};
		Describe(TEXT("fitted shafts"), Fitted);
		Describe(TEXT("1 N*m*s/rad"), Soft);
		Describe(TEXT("rigid shafts"), Rigid);
		TestTrue(TEXT("the launch spins the rear wheels"), Fitted.MaxSlip > 0.1);
		// A spinning wheel on its shaft: sqrt(k / I) is 13 Hz. Since Phase 5.1 the wheel also moves up and down on
		// its own mass, between the suspension's damper and the tyre: that mode takes part of the hop's energy and
		// pulls it lower, to about 10 Hz (13.75 Hz and 3+ rad/s on the massless wheel of Phase 4).
		TestTrue(*FString::Printf(TEXT("reduced damping: the wheels hop at 8-15 Hz (%.2f Hz, %.2f rad/s)"), Soft.Line.Hz, Soft.Line.Amplitude),
			Soft.Line.Hz >= 8.0 && Soft.Line.Hz <= 15.0 && Soft.Line.Amplitude > 0.5 && Soft.Rms > 2.0 * Fitted.Rms);
		TestTrue(*FString::Printf(TEXT("as fitted: no hop (%.3f rad/s at its strongest line, rms %.3f rad/s)"), Fitted.Line.Amplitude, Fitted.Rms),
			Fitted.Line.Amplitude < 0.4 * Soft.Line.Amplitude && Fitted.Rms < 1.5);
		TestTrue(TEXT("rigid shafts cannot wind up"), Rigid.Rms == 0.0);
		TestTrue(*FString::Printf(TEXT("the shafts cost the launch nothing (%.1f against %.1f km/h)"), Fitted.Kmh, Rigid.Kmh), FMath::Abs(Fitted.Kmh / Rigid.Kmh - 1.0) < 0.02);
	});

	It("tucks in further when the pedal comes up in a corner in gear than in neutral", [this]()
	{
		const FTuckIn Gear = LiftInCorner(false);
		const FTuckIn Neutral = LiftInCorner(true);
		auto Describe = [this](const TCHAR* Name, const FTuckIn& T)
		{
			AddInfo(FString::Printf(TEXT("%s: %.0f km/h at %.2f g on a %.0f m circle; tightest after the lift %.0f m (%+.1f %% curvature), %.0f Nm on the rear shafts"),
				Name, T.Kmh, T.LatG, 1.0 / FMath::Max(T.Before, 1e-6), 1.0 / FMath::Max(T.Peak, 1e-6), (T.Peak / T.Before - 1.0) * 100.0, T.RearTorque));
		};
		Describe(TEXT("in gear"), Gear);
		Describe(TEXT("in neutral"), Neutral);
		TestTrue(TEXT("engine braking reaches the rear wheels in gear only"), Gear.RearTorque < -50.0 && FMath::Abs(Neutral.RearTorque) < 20.0);
		TestTrue(*FString::Printf(TEXT("a steady corner inside the limit (%.2f g)"), Gear.LatG), Gear.LatG > 0.4 && Gear.LatG < 0.85);
		TestTrue(TEXT("the lift alone tightens the line: the weight goes forward"), Neutral.Peak > 1.02 * Neutral.Before);
		TestTrue(*FString::Printf(TEXT("engine braking on the rear tyres tightens it further (%+.1f %% against %+.1f %%)"),
			(Gear.Peak / Gear.Before - 1.0) * 100.0, (Neutral.Peak / Neutral.Before - 1.0) * 100.0), Gear.Peak / Gear.Before > Neutral.Peak / Neutral.Before + 0.05);
	});
}
