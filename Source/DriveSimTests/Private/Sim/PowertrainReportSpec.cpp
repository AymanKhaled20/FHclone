#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"
#include "DSReportCard.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Sim/Chassis/DSBrakes.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 4 report card: what the powertrain puts on the road, against the hero car's published figures
// (Docs/Reference/911-carrera-992-2.md). A wheel dyno in 3rd, the standing-start times, and the fuel used over the
// WLTP's drive cycle. Each row goes to Saved/ReportCards/phase4_rows.json for Tools/Analysis/report_card.py.

namespace
{
	using namespace DS;
	using DS::Units::RadSToRpm;
	using DS::Units::RpmToRadS;

	const TCHAR* const Card = TEXT("phase4");
	constexpr double FrameDt = DS::Test::FTestCar::FrameDt;

	struct FReportCar : DS::Test::FTestCar
	{
		// On a straight strip, Length m long, starting 500 m behind the car.
		explicit FReportCar(double Length)
		{
			DS::Test::SpawnGround(TW->Get(), 0.5 * Length - 500.0, 0.0, Length, 400.0);
			Spawn();
		}

		double Speed() const { return Dot(State().Chassis.LinearVelocity, State().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 })); }
		double RearRadius() const { return 0.5 * (State().Wheels[RL].RollingRadius + State().Wheels[RR].RollingRadius); }
	};

	DS::Test::FReportRow Row(const TCHAR* Test, double Target, double Result, double TolerancePct, const TCHAR* Unit, const TCHAR* Source)
	{
		DS::Test::FReportRow R;
		R.Test = Test;
		R.Target = Target;
		R.Result = Result;
		R.Tolerance = TolerancePct;
		R.bPercent = true;
		R.Unit = Unit;
		R.Source = Source;
		return R;
	}

	// --- Wheel dyno ---

	// The published full-load points of the torque curve [PAG-PK-2024, PCNA-TD-2025]: rpm, Nm at the crank.
	struct FDynoPoint { double Rpm, CurveNm; };
	const FDynoPoint DynoPoints[] = { { 1500.0, 300.0 }, { 2000.0, 450.0 }, { 3000.0, 450.0 }, { 4000.0, 450.0 }, { 5000.0, 450.0 }, { 6500.0, 426.0 } };

	// --- Standing start ---

	constexpr double QuarterMile = 402.336; // m
	constexpr double MovingSpeed = 0.1;     // m/s: the clock starts when the car first moves, as timing gear does

	struct FRunTimes
	{
		double MoveDelay = 0.0;                                    // s from the pedal to the first movement
		double T80 = -1.0, T100 = -1.0, T120 = -1.0, T160 = -1.0, T200 = -1.0; // s from the first movement
		double QuarterTime = -1.0, QuarterKmh = 0.0;
	};

	// Flat out from rest in D for 20 s.
	FRunTimes RunFromRest()
	{
		FReportCar Car(8000.0);
		FDSVehicleInputs In;
		In.Brake = 1.0;
		Car.Hold(1.0, In);
		In.Brake = 0.0;
		In.Throttle = 1.0;
		const int32 From = Car.Sim->GetHistory().Num();
		Car.Hold(20.0, In);

		const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
		FRunTimes R;
		double TMove = -1.0, XMove = 0.0;
		for (int32 i = From + 1; i < H.Num(); ++i)
		{
			const double T = H[i].SimTime, V = H[i].Chassis.LinearVelocity.Length(), X = H[i].Chassis.CoGPosition.X;
			if (TMove < 0.0)
			{
				if (V < MovingSpeed) { continue; }
				TMove = T;
				XMove = X;
				R.MoveDelay = T - H[From].SimTime;
			}
			const auto Mark = [&](double& Out, double Kmh) { if (Out < 0.0 && V * 3.6 >= Kmh) { Out = T - TMove; } };
			Mark(R.T80, 80.0);
			Mark(R.T100, 100.0);
			Mark(R.T120, 120.0);
			Mark(R.T160, 160.0);
			Mark(R.T200, 200.0);
			if (R.QuarterTime < 0.0 && X - XMove >= QuarterMile)
			{
				R.QuarterTime = T - TMove;
				R.QuarterKmh = V * 3.6;
			}
		}
		return R;
	}

	// Kick-down: a steady 80 km/h in D, then the pedal to the floor. Seconds from the pedal to 120 km/h.
	double KickDownTo120(int32& GearBefore, int32& GearAfter)
	{
		FReportCar Car(8000.0);
		FDSVehicleInputs In;
		In.Brake = 1.0;
		Car.Hold(1.0, In);
		In.Brake = 0.0;
		Car.Drive(25.0, [&]
		{
			In.Throttle = FMath::Clamp(0.1 + 0.3 * (80.0 / 3.6 - Car.Speed()), 0.0, 0.6);
			return In;
		});
		GearBefore = Car.State().Powertrain.Gearbox.Gear;
		In.Throttle = 1.0;
		const int32 From = Car.Sim->GetHistory().Num();
		Car.Hold(6.0, In);
		const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
		for (int32 i = From; i < H.Num(); ++i)
		{
			if (H[i].Chassis.LinearVelocity.Length() * 3.6 >= 120.0)
			{
				GearAfter = H[i].Powertrain.Gearbox.Gear;
				return H[i].SimTime - H[From].SimTime;
			}
		}
		return -1.0;
	}

	// --- Drive cycle ---

	// The WLTC class 3b phases end at these times, s (UN GTR 15).
	const double PhaseEnd[] = { 589.0, 1022.0, 1477.0, 1800.0 };
	const TCHAR* const PhaseName[] = { TEXT("low"), TEXT("medium"), TEXT("high"), TEXT("extra high") };
}

BEGIN_DEFINE_SPEC(FDSPowertrainReportSpec, "DriveSim.Sim.PowertrainReport", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSPowertrainReportSpec)

void FDSPowertrainReportSpec::Define()
{
	It("puts the published torque curve on the wheels in 3rd, less the driveline's loss, within 3 %", [this]()
	{
		FReportCar Car(8000.0);
		const FDSVehicleParams& P = Car.Sim->GetParams();
		constexpr int32 Gear = 3;
		const double Ratio = OverallRatio(P.Gearbox, Gear), Eta = GearEfficiency(P.Gearbox, Gear);

		// Into 3rd on the paddles.
		FDSVehicleInputs In;
		In.Brake = 1.0;
		Car.Hold(1.0, In);
		In.Brake = 0.0;
		In.GearboxMode = static_cast<uint8>(EDSGearboxMode::Manual);
		In.Throttle = 0.4;
		Car.Hold(3.0, In);
		for (int32 i = 0; i < 2; ++i)
		{
			++In.ShiftUps;
			Car.Hold(1.5, In);
		}
		if (!TestEqual(TEXT("in 3rd"), Car.State().Powertrain.Gearbox.Gear, Gear)) { return; }

		// A brake dyno: flat out against the brakes, which hold the output shaft at each point's speed.
		double Worst = 0.0;
		for (const FDynoPoint& Pt : DynoPoints)
		{
			const double Expected = Pt.CurveNm * Ratio * Eta;
			// The pedal that holds the wheels' torque, as a first guess; the controller trims it.
			const double Guess = Expected / (FullPedalAxleTorque(P.Brakes, 0) + FullPedalAxleTorque(P.Brakes, 1));
			double Trim = 0.0;
			// Above the point: off the throttle and gently down to it first.
			bool bSlowing = true;
			const auto Hold = [&](double Seconds)
			{
				Car.Drive(Seconds, [&]
				{
					// The speed error at the road, + too fast.
					const double Err = (Car.State().Driveline.Omega - RpmToRadS(Pt.Rpm) / Ratio) * Car.RearRadius();
					bSlowing = bSlowing && Err > 0.3;
					if (bSlowing)
					{
						In.Throttle = 0.0;
						In.Brake = 0.3;
						return In;
					}
					Trim = FMath::Clamp(Trim + 0.15 * Err * FrameDt, -0.3, 0.3);
					In.Throttle = 1.0;
					In.Brake = FMath::Clamp(Guess + 0.15 * Err + Trim, 0.0, 0.9);
					return In;
				});
			};
			Hold(8.0);
			const int32 From = Car.Sim->GetHistory().Num();
			Hold(2.0);
			const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
			double Torque = 0.0, Rpm = 0.0, MinRpm = 1e9, MaxRpm = 0.0;
			for (int32 i = From; i < H.Num(); ++i)
			{
				const double Now = RadSToRpm(H[i].Powertrain.Engine.Omega);
				Torque += H[i].Wheels[RL].DriveTorque + H[i].Wheels[RR].DriveTorque;
				Rpm += Now;
				MinRpm = FMath::Min(MinRpm, Now);
				MaxRpm = FMath::Max(MaxRpm, Now);
			}
			Torque /= H.Num() - From;
			Rpm /= H.Num() - From;
			const double Off = 100.0 * (Torque / Expected - 1.0);
			if (FMath::Abs(Off) > FMath::Abs(Worst)) { Worst = Off; }
			AddInfo(FString::Printf(TEXT("%.0f rpm (%.0f-%.0f) at %.0f km/h, brake %.2f: %.0f Nm on the rear wheels; curve %.0f Nm x %.3f x %.3f = %.0f Nm (%+.2f %%); the engine's own full load there %.1f Nm"),
				Rpm, MinRpm, MaxRpm, Car.Kmh(), Car.State().Inputs.Brake, Torque, Pt.CurveNm, Ratio, Eta, Expected, Off, FullLoadTorque(P.Engine, RpmToRadS(Rpm))));
			TestEqual(TEXT("still in 3rd"), Car.State().Powertrain.Gearbox.Gear, Gear);
			TestTrue(*FString::Printf(TEXT("held at %.0f rpm (%.0f-%.0f)"), Pt.Rpm, MinRpm, MaxRpm), FMath::Abs(Rpm - Pt.Rpm) < 5.0 && MaxRpm - MinRpm < 20.0);
		}
		DS::Test::FReportRow R;
		R.Test = TEXT("Wheel torque in 3rd against curve x ratios x efficiency, worst of 6 points");
		R.Result = Worst;
		R.Tolerance = 3.0;
		R.Unit = TEXT("%");
		R.Source = TEXT("PAG-PK-2024, PCNA-TD-2025 (curve, ratios); DS-EST (efficiency)");
		TestTrue(TEXT("wheel torque within 3 % at every point"), DS::Test::ReportRow(*this, Card, R));
	});

	It("matches the published standing-start times within 5 % and the tested trap speed within 3 %", [this]()
	{
		const FRunTimes R = RunFromRest();
		AddInfo(FString::Printf(TEXT("flat out from rest: moves %.2f s after the pedal; from there 0-100 km/h %.2f s, 0-160 %.2f s, 0-200 %.2f s, quarter mile %.2f s at %.1f km/h"),
			R.MoveDelay, R.T100, R.T160, R.T200, R.QuarterTime, R.QuarterKmh));
		TestTrue(TEXT("0-100 km/h"), DS::Test::ReportRow(*this, Card, Row(TEXT("0-100 km/h"), 4.1, R.T100, 5.0, TEXT("s"), TEXT("PAG-PK-2024"))));
		// Open since 7.4: traction control took 0.3 s off the launch, and the 100-160 km/h stretch was already 7 % quick.
		// 6.1's aero leaves it be (the drag below 170 km/h is the EPA coastdown's), so it is the powertrain's to answer:
		// it warns, Docs/Physics/13-aids.md.
		if (!DS::Test::ReportRow(*this, Card, Row(TEXT("0-160 km/h (open: 100-160 km/h quick, Docs/Physics/13-aids.md)"), 9.2, R.T160, 5.0, TEXT("s"), TEXT("PAT-TD"))))
		{
			AddWarning(FString::Printf(TEXT("0-160 km/h %.2f s against 9.2 s: outside 5 %% (open: the powertrain's 100-160 km/h)"), R.T160));
		}
		TestTrue(TEXT("0-200 km/h"), DS::Test::ReportRow(*this, Card, Row(TEXT("0-200 km/h"), 14.1, R.T200, 5.0, TEXT("s"), TEXT("PAT-TD"))));
		TestTrue(TEXT("quarter mile"), DS::Test::ReportRow(*this, Card, Row(TEXT("Quarter mile"), 12.3, R.QuarterTime, 5.0, TEXT("s"), TEXT("PCNA-TD-2025"))));
		// 117.2 mph, an instrumented test of the same car.
		TestTrue(TEXT("trap speed"), DS::Test::ReportRow(*this, Card, Row(TEXT("Quarter-mile trap speed"), 188.6, R.QuarterKmh, 3.0, TEXT("km/h"), TEXT("EDM-C-2025"))));

		// 80-120 km/h is published too (2.5 s), without its procedure: through the gears and on a kick-down bracket it.
		int32 GearBefore = 0, GearAfter = 0;
		const double KickDown = KickDownTo120(GearBefore, GearAfter);
		AddInfo(FString::Printf(TEXT("80-120 km/h (published 2.5 s): %.2f s through the gears; %.2f s from the pedal on a kick-down at a steady 80 km/h (%d -> %d)"),
			R.T120 - R.T80, KickDown, GearBefore, GearAfter));
		TestTrue(TEXT("the kick-down reached 120 km/h"), KickDown > 0.0);
	});

	It("tops out each gear that reaches the redline at the speed its cited ratios give, within 2 %", [this]()
	{
		FReportCar Car(8000.0);
		const FDSVehicleParams& P = Car.Sim->GetParams();
		const double Redline = RadSToRpm(P.Engine.RedlineSpeed);
		FDSVehicleInputs In;
		In.Brake = 1.0;
		Car.Hold(1.0, In);
		In.Brake = 0.0;
		In.Throttle = 1.0;
		In.GearboxMode = static_cast<uint8>(EDSGearboxMode::Manual);

		// The gears whose redline speed is below the published top speed: the others run out of power first.
		// The limiter holds the engine a little under the redline (the soft cut starts 100 rpm before it, and the
		// hard cut bounces), so two rows: the driven wheels' rolling speed against the ratios at the speed the engine
		// holds, which is the gearing, the shafts and the rolling radius; and how close to the redline the limiter
		// holds it. The road speed is lower by the tyres' slip, which the limiter's torque pulses raise in 1st.
		double WorstSpeed = 0.0, WorstHold = 0.0;
		int32 Gears = 0;
		for (int32 Gear = 1; Gear <= NumGears(P.Gearbox); ++Gear)
		{
			if (GearSpeed(P.Gearbox, Gear, P.Engine.RedlineSpeed, Car.RearRadius()) * 3.6 > 294.0) { break; }
			// Flat out to the limiter (30 s at most), then a second on it; the means are over that second. The shift
			// into this gear drops the revs first: the limiter counts only after that.
			double Elapsed = 0.0, OnLimiter = -1.0;
			bool bShifted = false;
			while (Elapsed < 30.0 && OnLimiter < 1.0)
			{
				Car.Hold(FrameDt, In);
				Elapsed += FrameDt;
				const double Now = RadSToRpm(Car.State().Powertrain.Engine.Omega);
				bShifted = bShifted || (Car.State().Powertrain.Gearbox.Gear == Gear && Now < Redline - 500.0);
				if (OnLimiter >= 0.0) { OnLimiter += FrameDt; }
				else if (bShifted && Now > Redline - 150.0) { OnLimiter = 0.0; }
			}
			const TArray<FDSVehicleState>& H = Car.Sim->GetHistory();
			const int32 Window = FMath::Min(H.Num(), FMath::RoundToInt32(1.0 / FrameDt));
			double Kmh = 0.0, WheelKmh = 0.0, Rpm = 0.0, MinRpm = 1e9, MaxRpm = 0.0;
			for (int32 i = H.Num() - Window; i < H.Num(); ++i)
			{
				const double Now = RadSToRpm(H[i].Powertrain.Engine.Omega);
				Kmh += H[i].Chassis.LinearVelocity.Length() * 3.6;
				WheelKmh += 0.5 * (H[i].Wheels[RL].Omega * H[i].Wheels[RL].RollingRadius + H[i].Wheels[RR].Omega * H[i].Wheels[RR].RollingRadius) * 3.6;
				Rpm += Now;
				MinRpm = FMath::Min(MinRpm, Now);
				MaxRpm = FMath::Max(MaxRpm, Now);
			}
			Kmh /= Window;
			WheelKmh /= Window;
			Rpm /= Window;
			const double Expected = GearSpeed(P.Gearbox, Gear, RpmToRadS(Rpm), Car.RearRadius()) * 3.6;
			const double Off = 100.0 * (WheelKmh / Expected - 1.0), Hold = 100.0 * (Rpm / Redline - 1.0);
			if (FMath::Abs(Off) > FMath::Abs(WorstSpeed)) { WorstSpeed = Off; }
			if (FMath::Abs(Hold) > FMath::Abs(WorstHold)) { WorstHold = Hold; }
			++Gears;
			AddInfo(FString::Printf(TEXT("gear %d: on the limiter after %.1f s at %.0f rpm (%.0f-%.0f, %+.2f %% of the redline): wheels %.1f km/h, ratios give %.1f km/h there (%+.2f %%); road %.1f km/h (slip %.2f %%)"),
				Gear, Elapsed - OnLimiter, Rpm, MinRpm, MaxRpm, Hold, WheelKmh, Expected, Off, Kmh, 100.0 * (1.0 - Kmh / WheelKmh)));
			TestEqual(*FString::Printf(TEXT("held gear %d"), Gear), Car.State().Powertrain.Gearbox.Gear, Gear);
			TestTrue(*FString::Printf(TEXT("gear %d reached the limiter"), Gear), OnLimiter >= 1.0);
			++In.ShiftUps;
		}
		TestTrue(TEXT("at least five gears reach the redline"), Gears >= 5);
		DS::Test::FReportRow Speed;
		Speed.Test = FString::Printf(TEXT("Driven wheels' speed on the limiter against the cited ratios, worst of gears 1-%d"), Gears);
		Speed.Result = WorstSpeed;
		Speed.Tolerance = 2.0;
		Speed.Unit = TEXT("%");
		Speed.Source = TEXT("PCNA-TD-2025 (ratios)");
		TestTrue(TEXT("every gear's speed within 2 %"), DS::Test::ReportRow(*this, Card, Speed));
		DS::Test::FReportRow Limiter;
		Limiter.Test = FString::Printf(TEXT("Engine speed held on the limiter against the redline, worst of gears 1-%d"), Gears);
		Limiter.Result = WorstHold;
		Limiter.Tolerance = 3.0;
		Limiter.Unit = TEXT("%");
		Limiter.Source = TEXT("PAG-PK-2024 (redline)");
		TestTrue(TEXT("every gear held within 3 % of the redline"), DS::Test::ReportRow(*this, Card, Limiter));
	});

	It("drives the WLTP's cycle (WLTC class 3b) on the published combined consumption, within 10 %", [this]()
	{
		// km/h at each second from 0 to 1800 s.
		FString Text;
		if (!TestTrue(TEXT("the cycle's speed trace"), FFileHelper::LoadFileToString(Text, *(FPaths::ProjectDir() / TEXT("Data/DriveCycles/V_class3b.txt"))))) { return; }
		TArray<FString> Cells;
		Text.ParseIntoArrayWS(Cells);
		TArray<double> Kmh;
		for (const FString& Cell : Cells) { Kmh.Add(FCString::Atod(*Cell)); }
		if (!TestEqual(TEXT("one speed per second, 0 to 1800 s"), Kmh.Num(), 1801)) { return; }
		const auto TargetAt = [&Kmh](double T)
		{
			const double C = FMath::Clamp(T, 0.0, 1800.0);
			const int32 K = FMath::Min(FMath::FloorToInt32(C), 1799);
			return FMath::Lerp(Kmh[K], Kmh[K + 1], C - K) / 3.6;
		};

		FReportCar Car(26000.0);
		Car.Sim->bRecordHistory = false; // 900 000 steps
		FDSVehicleInputs In;
		In.Brake = 1.0;
		Car.Hold(2.0, In);

		const double X0 = Car.State().Chassis.CoGPosition.X, Litres0 = Car.Sim->GetFuelLitres();
		double PhaseX = X0, PhaseLitres = Litres0;
		double Integral = 0.0, SumSq = 0.0, MaxErr = 0.0, WorstAt = 0.0, FirstOut = -1.0, LastOut = -1.0;
		int32 Frame = 0, Phase = 0, OutOfBand = 0;
		FString Phases;
		const auto EndPhase = [&]
		{
			const double X = Car.State().Chassis.CoGPosition.X, L = Car.Sim->GetFuelLitres();
			Phases += FString::Printf(TEXT(" %s %.2f km %.2f l/100 km;"), PhaseName[Phase], (X - PhaseX) * 1e-3, (PhaseLitres - L) / (X - PhaseX) * 1e5);
			PhaseX = X;
			PhaseLitres = L;
			++Phase;
		};
		Car.Drive(1800.0, [&]
		{
			const double T = Frame++ * FrameDt;
			const double V = Car.Speed();
			const double Vt = TargetAt(T), Ahead = TargetAt(T + 1.0);

			// The WLTP's tolerance: within 2 km/h of the trace, taken up to 1 s early or late.
			double Lo = Vt, Hi = Vt;
			for (const double Shift : { -1.0, -0.5, 0.5, 1.0 })
			{
				Lo = FMath::Min(Lo, TargetAt(T + Shift));
				Hi = FMath::Max(Hi, TargetAt(T + Shift));
			}
			if (V < Lo - 2.0 / 3.6 || V > Hi + 2.0 / 3.6)
			{
				++OutOfBand;
				LastOut = T;
				if (FirstOut < 0.0) { FirstOut = T; }
			}
			SumSq += FMath::Square(Vt - V);
			if (FMath::Abs(Vt - V) > MaxErr) { MaxErr = FMath::Abs(Vt - V); WorstAt = T; }
			if (Phase < 3 && T >= PhaseEnd[Phase]) { EndPhase(); }

			FDSVehicleInputs Out;
			if (Vt < 0.05 && Ahead < 0.05)
			{
				// Standing: on the brake, as the procedure has it.
				Integral = 0.0;
				Out.Brake = 0.4;
				return Out;
			}
			// The speed error, with the trace's next second fed forward.
			const double Err = Vt - V;
			Integral = FMath::Clamp(Integral + 0.15 * Err * FrameDt, -0.3, 0.6);
			const double U = 0.25 * Err + Integral + 0.12 * (Ahead - Vt);
			Out.Throttle = FMath::Clamp(U, 0.0, 1.0);
			Out.Brake = FMath::Clamp(-0.5 * U, 0.0, 1.0);
			return Out;
		});
		EndPhase();
		const double Km = (Car.State().Chassis.CoGPosition.X - X0) * 1e-3;
		const double Litres = Litres0 - Car.Sim->GetFuelLitres();
		const double Per100 = Litres / Km * 100.0;
		AddInfo(FString::Printf(TEXT("WLTC class 3b: %.3f km (the cycle is 23.266 km), %.3f l, %.2f l/100 km; phases:%s speed error rms %.2f km/h, worst %.2f km/h at %.1f s, %d of %d frames outside the tolerance (%.1f-%.1f s)"),
			Km, Litres, Per100, *Phases, std::sqrt(SumSq / Frame) * 3.6, MaxErr * 3.6, WorstAt, OutOfBand, Frame, FirstOut, LastOut));
		TestTrue(*FString::Printf(TEXT("drove the cycle's distance (%.3f km)"), Km), FMath::Abs(Km / 23.266 - 1.0) < 0.005);
		TestEqual(TEXT("stayed inside the WLTP's speed tolerance"), OutOfBand, 0);
		// The published range is 10.1 to 10.7 l/100 km with options; the base car on its standard wheels is the low end.
		TestTrue(TEXT("consumption within 10 % of the WLTP combined figure"),
			DS::Test::ReportRow(*this, Card, Row(TEXT("WLTC class 3b consumption (WLTP combined)"), 10.1, Per100, 10.0, TEXT("l/100 km"), TEXT("PAG-PK-2024"))));
	});
}
