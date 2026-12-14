#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"
#include "DSReportCard.h"

#include "Components/DSVehicleSimComponent.h"
#include "Sim/Chassis/DSBrakes.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>

// Phase 5.4 on the hero car: the stop from 60 mph against the tested distance, and fade over repeated hard stops.
// Docs/Physics/12-chassis.md. Rows go to Saved/ReportCards/phase5_rows.json.

namespace
{
	using namespace DS;

	const TCHAR* const Card = TEXT("phase5");
	constexpr double FrameDt = DS::Test::FTestCar::FrameDt;

	struct FBrakeCar : DS::Test::FTestCar
	{
		FBrakeCar()
		{
			DS::Test::SpawnGround(TW->Get(), 10000.0, 0.0, 22000.0, 400.0); // ten 200 km/h runs need ~8 km
			Spawn();
			Sim->bRecordHistory = false;
		}

		double Speed() const { return Dot(State().Chassis.LinearVelocity, State().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 })); }
		double X() const { return State().Chassis.CoGPosition.X; }

		// A driver holding the line y = 0 down the strip: ten runs cover several kilometres.
		double HoldLine() const
		{
			const FVec3d F = State().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 });
			return FMath::Clamp(-(2.0 * std::atan2(F.Y, F.X) + 0.005 * State().Chassis.CoGPosition.Y), -0.1, 0.1);
		}

		// Up to Kmh in D, and steady there for a second if bSettle (else straight on to the brakes, as a fade test does).
		void ReachSpeed(double Kmh, bool bSettle = true)
		{
			FDSVehicleInputs In;
			double Held = 0.0;
			for (int i = 0; i < 60 * 60 && Held < 1.0 && (bSettle || Speed() < Kmh / 3.6); ++i)
			{
				const double Err = Kmh / 3.6 - Speed();
				In.Throttle = FMath::Clamp(Err > 2.0 || !bSettle ? 1.0 : 0.15 + 0.4 * Err, 0.0, 1.0);
				In.Brake = 0.0;
				In.Steer = HoldLine();
				Hold(FrameDt, In);
				Held = FMath::Abs(Err) < 0.3 ? Held + FrameDt : 0.0;
			}
		}

		struct FStop { double Distance = 0.0; bool bLocked = false; double PeakDiscC = 0.0, StartDiscC = 0.0, StartKmh = 0.0, Seconds = 0.0, LockedSeconds = 0.0; int32 Dumps = 0; };

		// The pedal squeezed on over Squeeze seconds to a steady Pedal, the throttle shut, down to ToKmh: the distance
		// from the pedal, and whether any wheel locked above 5 km/h. Squeezing gives the nose time to dip and load the
		// fronts before they carry the full brake force, as a skilled driver does.
		FStop Stop(double Pedal, double ToKmh = 0.0, double Squeeze = 0.0, bool bABS = true)
		{
			FStop R;
			const double X0 = X();
			R.StartDiscC = State().Wheels[FL].DiscTemperature - 273.15;
			R.StartKmh = Speed() * 3.6;
			FDSVehicleInputs In;
			In.bABS = bABS;
			bool bWasDump = false;
			for (int i = 0; i < 60 * 30 && Speed() > FMath::Max(ToKmh / 3.6, 0.05); ++i)
			{
				In.Brake = Squeeze > 0.0 ? Pedal * FMath::Min((i + 1) * FrameDt / Squeeze, 1.0) : Pedal;
				In.Steer = HoldLine();
				Hold(FrameDt, In);
				R.Seconds += FrameDt;
				for (const FDSWheelState& W : State().Wheels)
				{
					R.bLocked = R.bLocked || (W.bLocked && Speed() > 5.0 / 3.6);
					R.PeakDiscC = FMath::Max(R.PeakDiscC, W.DiscTemperature - 273.15);
				}
				bool bAnyLocked = false;
				for (const FDSWheelState& W : State().Wheels) { bAnyLocked = bAnyLocked || (W.bLocked && Speed() > 5.0 / 3.6); }
				R.LockedSeconds += bAnyLocked ? FrameDt : 0.0;
				const bool bDump = State().ABS.Channels[FL].Phase == EDSABSPhase::Dump;
				R.Dumps += bDump && !bWasDump ? 1 : 0;
				bWasDump = bDump;
			}
			R.Distance = X() - X0;
			return R;
		}
	};
}

BEGIN_DEFINE_SPEC(FDSBrakesSpec, "DriveSim.Sim.Brakes", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSBrakesSpec)

void FDSBrakesSpec::Define()
{
	It("gives the hero car hydraulic brakes: line pressure, calipers, pads and discs", [this]()
	{
		const FDSVehicleParams& P = GetDefault<ADSVehiclePawn>()->GetSim()->GetParams();
		const FDSBrakeParams& B = P.Brakes;
		const double F = FullPedalAxleTorque(B, 0), R = FullPedalAxleTorque(B, 1);
		AddInfo(FString::Printf(TEXT("%.0f bar at full pedal; %.0f / %.0f N*m per axle (%.0f %% front); discs %.1f / %.1f kg; pads %.2f"),
			B.MaxLinePressure * 1e-5, F, R, 100.0 * F / (F + R), B.DiscMass[0], B.DiscMass[1], B.PadMu));
		TestTrue(TEXT("hydraulic brakes from the data"), HasHydraulicBrakes(B));
		// The rear carries 64 % of the weight: the front's share is under the usual front-engined 65-75 %.
		TestTrue(TEXT("biased to the front, 55-60 %"), F / (F + R) > 0.55 && F / (F + R) < 0.6);
	});

	It("stops from 60 mph on the tyres' grip, threshold braking without ABS (the tested distance is Phase 7's, with ABS)", [this]()
	{
		// A skilled driver without ABS squeezes the pedal on over 0.3 s to the firmest level that keeps every wheel
		// turning, found by halving the gap between a level that keeps them turning and one that locks one.
		double Best = 1e9, Lo = 0.2, Hi = 1.0;
		FString Runs;
		for (int32 k = 0; k < 8; ++k)
		{
			const double Mid = 0.5 * (Lo + Hi);
			FBrakeCar Car;
			Car.ReachSpeed(96.56); // 60 mph
			const FBrakeCar::FStop S = Car.Stop(Mid, 0.0, 0.3, false);
			Runs += FString::Printf(TEXT(" %.3f: %.2f m%s;"), Mid, S.Distance, S.bLocked ? TEXT(" (locked)") : TEXT(""));
			if (S.bLocked) { Hi = Mid; }
			else
			{
				Lo = Mid;
				Best = FMath::Min(Best, S.Distance);
			}
		}
		AddInfo(FString::Printf(TEXT("60-0 mph by pedal:%s best %.2f m at %.3f (%.2f g mean)"), *Runs, Best, Lo, 26.82 * 26.82 / (2.0 * Best) / 9.81));
		TestTrue(TEXT("some pedal locks a wheel: the brakes out-grip the tyres"), Hi < 1.0);
		const double MeanG = 26.82 * 26.82 / (2.0 * Best) / 9.81;
		TestTrue(*FString::Printf(TEXT("the tyres, not the brakes, set the stop: over 0.75 g on average (%.2f g)"), MeanG), MeanG > 0.75);
	});

	It("stops from 60 mph with ABS at full pedal: the wheels keep turning and the stop beats threshold braking", [this]()
	{
		FBrakeCar Car;
		Car.ReachSpeed(96.56);
		const FBrakeCar::FStop S = Car.Stop(1.0);
		const double MeanG = 26.82 * 26.82 / (2.0 * S.Distance) / 9.81;
		AddInfo(FString::Printf(TEXT("60-0 mph with ABS: %.2f m (%.2f g mean) in %.2f s; %d front-left dumps (%.1f Hz); locked %.2f s"),
			S.Distance, MeanG, S.Seconds, S.Dumps, S.Dumps / FMath::Max(S.Seconds, 0.1), S.LockedSeconds));
		TestTrue(*FString::Printf(TEXT("ABS cycles (%d dumps)"), S.Dumps), S.Dumps >= 3);
		TestTrue(*FString::Printf(TEXT("no wheel stays locked: under 0.1 s in all (%.2f s)"), S.LockedSeconds), S.LockedSeconds < 0.1);
		TestTrue(*FString::Printf(TEXT("a panic stop with ABS is near the tyres' limit: over 0.85 g (%.2f g)"), MeanG), MeanG > 0.85);
		DS::Test::FReportRow Row;
		// The tested 98 ft (1.23 g mean) is with ABS on a magazine's test tyres; the sim's longitudinal grip is the
		// .tir's. Docs/Physics/13-aids.md.
		Row.Test = TEXT("60-0 mph, ABS, full pedal (open: the tyre data, Docs/Physics/13-aids.md)");
		Row.Target = 29.87; // 98 ft
		Row.Result = S.Distance;
		Row.Tolerance = 5.0;
		Row.bPercent = true;
		Row.Unit = TEXT("m");
		Row.Source = TEXT("EDM-T-2025 (2025 Carrera T, proxy)");
		DS::Test::ReportRow(*this, Card, Row);
	});

	It("keeps steering while braking with ABS; locked, the front wheels do not", [this]()
	{
		// Full pedal and a quarter of the wheel from 100 km/h: the heading after 1.5 s.
		const auto Turned = [](bool bABS)
		{
			FBrakeCar Car;
			Car.ReachSpeed(100.0);
			const FVec3d F0 = Car.State().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 });
			FDSVehicleInputs In;
			In.Brake = 1.0;
			In.Steer = 0.25;
			In.bABS = bABS;
			for (int i = 0; i < 90; ++i) { Car.Hold(FrameDt, In); }
			const FVec3d F1 = Car.State().Chassis.Rotation.Rotate({ 1.0, 0.0, 0.0 });
			return FMath::RadiansToDegrees(std::atan2(F0.X * F1.Y - F0.Y * F1.X, Dot(F0, F1)));
		};
		const double WithABS = Turned(true), Without = Turned(false);
		AddInfo(FString::Printf(TEXT("heading change in 1.5 s at full pedal, quarter lock: %.1f deg with ABS, %.1f deg locked"), WithABS, Without));
		TestTrue(*FString::Printf(TEXT("ABS turns the car (%.1f deg)"), WithABS), std::abs(WithABS) > 10.0);
		TestTrue(TEXT("over twice what the locked fronts manage"), std::abs(WithABS) > 2.0 * std::abs(Without));
	});

	It("fades over ten hard stops from 200 to 50 km/h: the discs heat past the pads' window and the stops lengthen", [this]()
	{
		// A firm steady pedal that does not lock: what the pads give is what the car gets.
		FBrakeCar Car;
		TArray<double> Distance, Disc;
		FString Detail;
		for (int32 n = 0; n < 10; ++n)
		{
			Car.ReachSpeed(200.0, false);
			const FBrakeCar::FStop S = Car.Stop(0.32, 50.0);
			Distance.Add(S.Distance);
			Detail += FString::Printf(TEXT(" [%.0f km/h, %.0f->%.0f C, %.1f s, fuel %.1f l]"), S.StartKmh, S.StartDiscC, S.PeakDiscC, S.Seconds, Car.Sim->GetFuelLitres());
			Disc.Add(S.PeakDiscC);
			TestFalse(*FString::Printf(TEXT("stop %d kept the wheels turning"), n + 1), S.bLocked);
		}
		FString Log;
		for (int32 n = 0; n < Distance.Num(); ++n) { Log += FString::Printf(TEXT(" %.1f m (%.0f C);"), Distance[n], Disc[n]); }
		AddInfo(TEXT("200-50 km/h at 0.32 pedal:") + Log);
		AddInfo(TEXT("each stop:") + Detail);
		TestTrue(*FString::Printf(TEXT("the discs pass the pads' 500 C window (%.0f C)"), Disc.Last()), Disc.Last() > 500.0);
		// The first stop is long too, on cold pads; the fade is against the best stop, on pads in their window.
		const double Shortest = FMath::Min(Distance);
		TestTrue(*FString::Printf(TEXT("the last stop is over 5 %% longer than the best (%.1f m against %.1f m)"), Distance.Last(), Shortest),
			Distance.Last() > 1.05 * Shortest);
		DS::Test::FReportRow Row;
		Row.Test = TEXT("Fade: 10th stop 200-50 km/h against the best, 0.32 pedal");
		Row.Target = 1.0;
		Row.Result = Distance.Last() > 1.05 * Shortest ? 1.0 : 0.0;
		Row.Tolerance = 0.0;
		Row.Unit = TEXT("pass");
		Row.Source = TEXT("qualitative: longer as the pads fade");
		DS::Test::ReportRow(*this, Card, Row);
	});
}
