#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Sim/DSUnits.h"
#include "Testing/DSTestDriver.h"
#include "Vehicle/DSVehiclePawn.h"

#include <algorithm>
#include <vector>

// Phase 3.4 in the world: the hero car's tyre temperatures, pressure and punctures (Plans/PhasePlans/Phase-03).

namespace
{
	using namespace DS;

	constexpr double FrameDt = 1.0 / 60.0;

	FVec3d BodyForward(const FDSVehicleState& S) { return S.Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 }); }
	double Forward(const FDSVehicleState& S, const FVec3d& V) { return Dot(V, BodyForward(S)); }
	double Lateral(const FDSVehicleState& S, const FVec3d& V) { return Dot(V, S.Chassis.Rotation.Rotate({ 0.0, 1.0, 0.0 })); }

	template <typename F>
	void Drive(DS::Test::FTestWorld& TW, ADSVehiclePawn* Car, double Seconds, F&& Fn)
	{
		const int32 Frames = FMath::CeilToInt32(Seconds / FrameDt);
		for (int32 i = 0; i < Frames; ++i)
		{
			Car->GetSim()->SetDriverInputs(Fn(Car->GetSim()->GetState()));
			TW.Tick(FrameDt);
		}
	}

	// Throttle and brake that hold a forward speed, m/s.
	FDSVehicleInputs HoldSpeed(const FDSVehicleState& S, double Target, double Steer)
	{
		const double Err = Target - Forward(S, S.Chassis.LinearVelocity);
		FDSVehicleInputs In;
		In.Throttle = FMath::Clamp(0.08 + 0.15 * Err, 0.0, 1.0);
		In.Brake = FMath::Clamp(-0.1 * Err, 0.0, 1.0);
		In.Steer = Steer;
		return In;
	}

	double MeanGrip(const FDSVehicleState& S)
	{
		double G = 0.0;
		for (const FDSWheelState& W : S.Wheels) { G += W.TyreGrip / NumWheels; }
		return G;
	}

	struct FLimitRun
	{
		double PeakAy = 0.0;   // m/s^2, 1 s average
		double GripAtPeak = 0.0;
		double SurfaceAtPeak = 0.0;
		bool bPastPeak = false; // the peak is behind the end of the run: the tyres saturated
		FString Trace;         // every 2 s: speed km/h / ay g / yaw rate deg/s / front, rear slip angle deg
	};

	// Fixed steer and a steadily rising speed: the lateral acceleration climbs to what the tyres can give, then falls
	// away as the front slides. The temperatures are held (the tread would otherwise warm within seconds at the limit),
	// so the two runs differ only in the grip the curve gives them.
	FLimitRun RunLimit(bool bWarm)
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		DS::Test::SpawnGround(World);
		FDSVehicleParams P = GetDefault<ADSVehiclePawn>()->GetSim()->GetParams();
		P.TyreThermal.bSimulateHeat = false;
		const FTransform Spawn(FVector(0.0, 0.0, DS::Units::MToCm(DS::Test::FullExtensionHeight(P))));
		ADSVehiclePawn* Car = World->SpawnActorDeferred<ADSVehiclePawn>(ADSVehiclePawn::StaticClass(), Spawn);
		Car->GetSim()->SetParams(P);
		Car->bKeyboardDriving = false;
		Car->GetSim()->bRecordHistory = true;
		Car->FinishSpawning(Spawn);
		Drive(*TW, Car, 1.0, [](const FDSVehicleState&) { return FDSVehicleInputs(); });
		if (bWarm)
		{
			// Tread and carcass at the grip optimum; the gas stays cold, so the pressure (and stiffness) match the cold run.
			for (int w = 0; w < NumWheels; ++w)
			{
				FDSTyreEdit E;
				E.Wheel = w;
				E.bSetThermal = true;
				E.Thermal = Car->GetSim()->GetState().Wheels[w].TyreThermal;
				E.Thermal.Surface = E.Thermal.Carcass = Car->GetSim()->GetParams().TyreThermal.OptimumTemperature;
				Car->GetSim()->EditTyre(E);
			}
		}
		const double Steer = 0.15;
		double Target = 8.0;
		Drive(*TW, Car, 6.0, [&](const FDSVehicleState& S) { return HoldSpeed(S, Target, Steer); });
		const int64 FromStep = Car->GetSim()->GetState().StepIndex;
		Drive(*TW, Car, 60.0, [&](const FDSVehicleState& S)
		{
			Target += 0.5 * FrameDt; // 1.8 km/h per second, past the limit
			return HoldSpeed(S, Target, Steer);
		});

		FLimitRun R;
		const TArray<FDSVehicleState>& H = Car->GetSim()->GetHistory();
		constexpr int32 Window = 500; // 1 s of steps
		double Sum = 0.0;
		int32 First = H.IndexOfByPredicate([&](const FDSVehicleState& S) { return S.StepIndex >= FromStep; });
		for (int32 i = FMath::Max(First, 0); i < H.Num(); ++i)
		{
			Sum += std::abs(Lateral(H[i], H[i].ChassisAcceleration));
			if (i - First >= Window) { Sum -= std::abs(Lateral(H[i - Window], H[i - Window].ChassisAcceleration)); }
			if (i - First >= Window && Sum / Window > R.PeakAy)
			{
				R.PeakAy = Sum / Window;
				R.bPastPeak = H.Num() - i > 2 * Window;
				R.GripAtPeak = MeanGrip(H[i]);
				R.SurfaceAtPeak = 0.0;
				for (const FDSWheelState& W : H[i].Wheels) { R.SurfaceAtPeak += (W.TyreThermal.Surface - CelsiusZero) / NumWheels; }
			}
			if ((i - First) % 1000 == 0)
			{
				const FDSVehicleState& S = H[i];
				R.Trace += FString::Printf(TEXT(" %.0f/%.2f/%.0f/%.1f,%.1f"), Forward(S, S.Chassis.LinearVelocity) * 3.6, Lateral(S, S.ChassisAcceleration) / 9.81,
					FMath::RadiansToDegrees(Dot(S.Chassis.AngularVelocity, S.Chassis.Rotation.Rotate({ 0.0, 0.0, 1.0 }))),
					FMath::RadiansToDegrees(S.Wheels[FL].SlipAngle), FMath::RadiansToDegrees(S.Wheels[RL].SlipAngle));
			}
		}
		return R;
	}

	struct FStraightRun
	{
		double LateralDrift = 0.0; // m, + = to the right of the start line
		double Heading = 0.0;      // rad, + = turned right
		double PressureAfter5s = 0.0;
		double PredictedAfter5s = 0.0; // the orifice law integrated at the starting gas temperature
		double PressureEnd = 0.0;
		bool bOnRim = false;
		FNewtons LeftFz = 0.0, LeftFx = 0.0; // the front-left tyre at the end
		FMetres LeftDeflection = 0.0;
	};

	// 60 km/h with the wheel held straight; optionally a 6 mm hole in the front-left tyre after 2 s.
	FStraightRun RunStraight(bool bPuncture)
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get(), 1500.0, 0.0, 4000.0, 400.0);
		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), 0.0);
		Car->GetSim()->bRecordHistory = false;
		const double V = 60.0 / 3.6;
		Drive(*TW, Car, 12.0, [&](const FDSVehicleState& S) { return HoldSpeed(S, V, 0.0); });
		const FDSVehicleState Start = Car->GetSim()->GetState();
		if (bPuncture)
		{
			FDSTyreEdit E;
			E.Wheel = FL;
			E.bSetDamage = true;
			E.Damage.LeakArea = 0.25 * UE_DOUBLE_PI * 0.006 * 0.006;
			Car->GetSim()->EditTyre(E);
		}
		FStraightRun R;
		if (bPuncture)
		{
			const FDSTyreGeometry G = MakeTyreGeometry(Car->GetSim()->GetParams().TyreMF[0]);
			const FDSTyreThermalParams& TP = Car->GetSim()->GetParams().TyreThermal;
			const double A = 0.25 * UE_DOUBLE_PI * 0.006 * 0.006, Tg = Start.Wheels[FL].TyreThermal.Gas;
			double Mass = Start.Wheels[FL].TyreThermal.GasMass;
			for (int i = 0; i < 5 * 500; ++i)
			{
				const double Dp = std::max(Mass * AirGasConstant * Tg / G.GasVolume - AtmosphericPressure, 0.0);
				Mass -= TP.LeakDischargeCoefficient * A * std::sqrt(2.0 * Mass / G.GasVolume * Dp) / 500.0;
			}
			R.PredictedAfter5s = std::max(Mass * AirGasConstant * Tg / G.GasVolume - AtmosphericPressure, 0.0);
		}
		Drive(*TW, Car, 5.0, [&](const FDSVehicleState& S) { return HoldSpeed(S, V, 0.0); });
		R.PressureAfter5s = Car->GetSim()->GetState().Wheels[FL].TyrePressure;
		Drive(*TW, Car, 20.0, [&](const FDSVehicleState& S) { return HoldSpeed(S, V, 0.0); });
		const FDSVehicleState& End = Car->GetSim()->GetState();
		const FVec3d Fwd0 = BodyForward(Start);
		const FVec3d Right0 = Start.Chassis.Rotation.Rotate({ 0.0, 1.0, 0.0 });
		R.LateralDrift = Dot(End.Chassis.Position - Start.Chassis.Position, Right0);
		const FVec3d Fwd1 = BodyForward(End);
		R.Heading = std::atan2(Dot(Fwd1, Right0), Dot(Fwd1, Fwd0));
		R.PressureEnd = End.Wheels[FL].TyrePressure;
		R.bOnRim = End.Wheels[FL].bOnRim;
		R.LeftFz = End.Wheels[FL].Fz;
		R.LeftFx = End.Wheels[FL].Fx;
		R.LeftDeflection = End.Wheels[FL].TyreDeflection;
		return R;
	}
}

BEGIN_DEFINE_SPEC(FDSTyreThermalSpec, "DriveSim.Sim.TyreThermal", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSTyreThermalSpec)

void FDSTyreThermalSpec::Define()
{
	It("warms up over 10 laps of the oval and settles, with the pressure following the gas", [this]()
	{
		using namespace DS::Robot;
		FManoeuvre M;
		FString Err;
		if (!TestTrue(*FString::Printf(TEXT("load the oval: %s"), *Err), UDSTestDriver::LoadManoeuvre(TEXT("oval"), M, Err))) { return; }
		if (!TestTrue(TEXT("oval has its run phase"), M.Phases.size() >= 2)) { return; }
		const double Laps = 10.0;
		M.Phases[1].UntilDistance = Laps * M.Path.Length();
		M.MaxDuration = 1500.0;

		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get(), 1700.0, 1200.0, 1200.0, 1200.0);
		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), 0.0);
		Car->GetSim()->bRecordHistory = false;
		UDSTestDriver* Driver = NewObject<UDSTestDriver>(Car, TEXT("Robot"));
		Driver->bShowStatus = false;
		Driver->RegisterComponent();
		TW->TickFixed(0.2, FrameDt);
		const FDSVehicleState Cold = Car->GetSim()->GetState();
		Driver->Start(M, true);

		// Mean carcass temperature every 10 s of the run phase.
		std::vector<double> Times, Carcass;
		double MaxSurface = 0.0, NextSample = 0.0;
		FDSVehicleState Last = Cold;
		for (double T = 0.0; T < M.MaxDuration + 5.0 && Driver->GetRunner() && !Driver->GetRunner()->GetResult().bDone; T += FrameDt)
		{
			TW->Tick(FrameDt);
			const FDSVehicleState& S = Car->GetSim()->GetState();
			const bool bRunning = Forward(S, S.Chassis.LinearVelocity) > 30.0;
			if (!bRunning) { continue; }
			Last = S;
			for (const FDSWheelState& W : S.Wheels) { MaxSurface = std::max(MaxSurface, W.TyreThermal.Surface - CelsiusZero); }
			if (S.SimTime >= NextSample)
			{
				double C = 0.0;
				for (const FDSWheelState& W : S.Wheels) { C += (W.TyreThermal.Carcass - CelsiusZero) / NumWheels; }
				Times.push_back(S.SimTime);
				Carcass.push_back(C);
				NextSample = S.SimTime + 10.0;
			}
		}
		const FResult R = Driver->GetRunner() ? Driver->GetRunner()->GetResult() : FResult();
		if (!TestTrue(*FString::Printf(TEXT("the robot drove the 10 laps (%hs)"), R.Failure.c_str()), R.bDone && R.bPassed && Carcass.size() > 20)) { return; }

		const size_t N = Carcass.size();
		const double RateEnd = (Carcass[N - 1] - Carcass[N - 7]) / (Times[N - 1] - Times[N - 7]) * 60.0;
		const double RateStart = (Carcass[6] - Carcass[0]) / (Times[6] - Times[0]) * 60.0;
		const FDSWheelState& W = Last.Wheels[RL];
		AddInfo(FString::Printf(TEXT("%.0f s at %.0f km/h top: carcass %.1f -> %.1f C, warming %.2f K/min at the start, %.2f K/min at the end; max surface %.1f C"),
			Times[N - 1] - Times[0], R.MaxSpeedKmh, Carcass[0], Carcass[N - 1], RateStart, RateEnd, MaxSurface));
		AddInfo(FString::Printf(TEXT("RL at the end: %.1f / %.1f / %.1f C, %.1f kPa (cold %.1f kPa), grip %.3f"), W.TyreThermal.Surface - CelsiusZero,
			W.TyreThermal.Carcass - CelsiusZero, W.TyreThermal.Gas - CelsiusZero, W.TyrePressure * 1e-3, Cold.Wheels[RL].TyrePressure * 1e-3, W.TyreGrip));
		TestTrue(TEXT("the tyres warmed (carcass up > 3 K)"), Carcass[N - 1] - Carcass[0] > 3.0);
		TestTrue(*FString::Printf(TEXT("settled: warming %.2f K/min at the end, under a fifth of the start's %.2f"), RateEnd, RateStart),
			RateEnd < 0.2 * RateStart && RateEnd < 0.5);
		TestTrue(TEXT("no runaway: surface under 100 C"), MaxSurface < 100.0);
		for (int w = 0; w < NumWheels; ++w)
		{
			const double Ratio = (Last.Wheels[w].TyrePressure + AtmosphericPressure) / (Cold.Wheels[w].TyrePressure + AtmosphericPressure);
			TestNearlyEqual(TEXT("absolute pressure rises with the gas temperature"), Ratio, Last.Wheels[w].TyreThermal.Gas / Cold.Wheels[w].TyreThermal.Gas, 1e-9);
		}
	});

	It("grips less on cold tyres than warm, by the configured temperature curve", [this]()
	{
		const FLimitRun Cold = RunLimit(false);
		const FLimitRun Warm = RunLimit(true);
		const double Measured = Cold.PeakAy / Warm.PeakAy;
		const double Predicted = Cold.GripAtPeak / Warm.GripAtPeak;
		AddInfo(FString::Printf(TEXT("peak lateral: cold %.3f g (grip %.3f, tread %.0f C), warm %.3f g (grip %.3f, tread %.0f C); ratio %.3f, curve says %.3f"),
			Cold.PeakAy / 9.81, Cold.GripAtPeak, Cold.SurfaceAtPeak, Warm.PeakAy / 9.81, Warm.GripAtPeak, Warm.SurfaceAtPeak, Measured, Predicted));
		AddInfo(TEXT("cold:") + Cold.Trace);
		AddInfo(TEXT("warm:") + Warm.Trace);
		TestTrue(TEXT("both runs went past the limit (> 0.8 g, peak over 2 s before the end)"), Cold.PeakAy > 0.8 * 9.81 && Warm.PeakAy > 0.8 * 9.81
			&& Cold.bPastPeak && Warm.bPastPeak);
		TestTrue(TEXT("cold tyres grip less"), Cold.PeakAy < Warm.PeakAy);
		TestTrue(TEXT("the held temperatures give the curve's grip: 20 C cold, the optimum warm"), std::abs(Cold.GripAtPeak - 0.911) < 0.002
			&& std::abs(Warm.GripAtPeak - 1.0) < 0.002);
		TestTrue(*FString::Printf(TEXT("the loss matches the curve within 3 %% (%.3f vs %.3f)"), Measured, Predicted), std::abs(Measured - Predicted) < 0.03);
	});

	It("loses air through a puncture: the flat tyre sinks and drags", [this]()
	{
		const FStraightRun Base = RunStraight(false);
		const FStraightRun Flat = RunStraight(true);
		AddInfo(FString::Printf(TEXT("no puncture: drift %+.2f m, heading %+.2f deg; FL punctured: %.0f kPa after 5 s, %.0f kPa at the end%s, drift %+.2f m, heading %+.2f deg"),
			Base.LateralDrift, FMath::RadiansToDegrees(Base.Heading), Flat.PressureAfter5s * 1e-3, Flat.PressureEnd * 1e-3,
			Flat.bOnRim ? TEXT(" (on the rim)") : TEXT(""), Flat.LateralDrift, FMath::RadiansToDegrees(Flat.Heading)));
		AddInfo(FString::Printf(TEXT("front-left at the end: healthy %.0f N load, %.0f N drag, %.1f mm deflection; flat %.0f N, %.0f N, %.1f mm"),
			Base.LeftFz, -Base.LeftFx, Base.LeftDeflection * 1e3, Flat.LeftFz, -Flat.LeftFx, Flat.LeftDeflection * 1e3));
		TestTrue(TEXT("the healthy car runs nearly straight (under 3 m in 25 s)"), std::abs(Base.LateralDrift) < 3.0);
		TestTrue(TEXT("a 6 mm hole empties the tyre within 25 s"), Flat.PressureEnd < 10e3);
		TestTrue(*FString::Printf(TEXT("drains at the orifice rate: %.0f kPa after 5 s, the law says %.0f (within 10 kPa)"), Flat.PressureAfter5s * 1e-3,
			Flat.PredictedAfter5s * 1e-3), std::abs(Flat.PressureAfter5s - Flat.PredictedAfter5s) < 10e3);
		TestTrue(TEXT("the flat tyre deflects over twice as far"), Flat.LeftDeflection > 2.0 * Base.LeftDeflection);
		TestTrue(TEXT("and drags harder for less load"), -Flat.LeftFx / Flat.LeftFz > 1.3 * -Base.LeftFx / Base.LeftFz);
		// Which way the car then drifts is a balance of a few tens of newtons across the axles: with the anti-roll bars
		// (Phase 5.1) shifting load off the flat corner, the flat tyre's drag no longer settles it. A flat's sidewall
		// losses are larger than the Magic Formula's pressure term carries on to; Phase 8 models a run-flat tyre.
		});
}
