#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

#include <functional>

// Phase 4.4 in the car: the clutch held open on the brake, creep, upshift timing, each gear's limiter speed, the
// PDK's protection against a money shift (and the H-pattern's lack of it), and smooth coast-down shifts.

namespace
{
	constexpr double FrameDt = 1.0 / 60.0;

	struct FCar : DS::Test::FTestCar
	{
		// On an 8 km strip.
		FCar()
		{
			DS::Test::SpawnGround(TW->Get(), 3000.0, 0.0, 8000.0, 400.0);
			Spawn();
		}

		// The inputs each frame from the car's state, or held.
		void Drive(double Seconds, const std::function<DS::FDSVehicleInputs(const DS::FDSVehicleState&)>& Inputs)
		{
			FTestCar::Drive(Seconds, [&] { return Inputs(Sim->GetState()); });
		}
		void Drive(double Seconds, const DS::FDSVehicleInputs& In) { Hold(Seconds, In); }

		const DS::FDSGearboxState& Gearbox() const { return State().Powertrain.Gearbox; }
	};

	DS::FDSVehicleInputs Pedals(double Throttle, double Brake = 0.0)
	{
		DS::FDSVehicleInputs In;
		In.Throttle = Throttle;
		In.Brake = Brake;
		return In;
	}

	double Rpm(const DS::FDSVehicleState& S) { return DS::Units::RadSToRpm(S.Powertrain.Engine.Omega); }
}

BEGIN_DEFINE_SPEC(FDSGearboxSpec, "DriveSim.Sim.Gearbox", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSGearboxSpec)

void FDSGearboxSpec::Define()
{
	It("idles 60 s in D on the brake with the clutch open: no chatter, no creep", [this]()
	{
		FCar Car;
		Car.Drive(2.0, Pedals(0.0, 1.0));
		const int32 From = Car.Sim->GetHistory().Num();
		const DS::FVec3d P0 = Car.State().Chassis.Position;
		Car.Drive(60.0, Pedals(0.0, 1.0));
		const TArray<DS::FDSVehicleState>& H = Car.Sim->GetHistory();
		int32 Changes = 0;
		double MinRpm = 1e9, MaxRpm = 0.0, MaxClutch = 0.0;
		for (int32 i = From + 1; i < H.Num(); ++i)
		{
			const DS::FDSPowertrainState& P = H[i].Powertrain;
			Changes += P.Gearbox.Locked != H[i - 1].Powertrain.Gearbox.Locked ? 1 : 0;
			MinRpm = FMath::Min(MinRpm, Rpm(H[i]));
			MaxRpm = FMath::Max(MaxRpm, Rpm(H[i]));
			MaxClutch = FMath::Max(MaxClutch, FMath::Abs(P.ClutchTorque[0]) + FMath::Abs(P.ClutchTorque[1]));
		}
		const double Moved = (Car.State().Chassis.Position - P0).Length();
		AddInfo(FString::Printf(TEXT("60 s: gear %d, engine %.0f-%.0f rpm, clutch at most %.2f Nm, %d lock changes, moved %.1f mm"),
			Car.Gearbox().Gear, MinRpm, MaxRpm, MaxClutch, Changes, Moved * 1e3));
		TestEqual(TEXT("in 1st"), Car.Gearbox().Gear, 1);
		TestEqual(TEXT("no clutch chatter"), Changes, 0);
		TestTrue(*FString::Printf(TEXT("clutch open (%.2f Nm)"), MaxClutch), MaxClutch < 1.0);
		TestTrue(*FString::Printf(TEXT("steady idle (%.0f-%.0f rpm)"), MinRpm, MaxRpm), MinRpm > 700.0 && MaxRpm < 900.0);
		TestTrue(*FString::Printf(TEXT("held still (%.1f mm)"), Moved * 1e3), Moved < 0.01);
	});

	It("creeps in D off the brake and locks the clutch at idle speed", [this]()
	{
		FCar Car;
		Car.Drive(1.0, Pedals(0.0, 1.0));
		const int32 From = Car.Sim->GetHistory().Num();
		Car.Drive(10.0, Pedals(0.0));
		const TArray<DS::FDSVehicleState>& H = Car.Sim->GetHistory();
		int32 Changes = 0;
		for (int32 i = From + 1; i < H.Num(); ++i) { Changes += H[i].Powertrain.Gearbox.Locked != H[i - 1].Powertrain.Gearbox.Locked ? 1 : 0; }
		AddInfo(FString::Printf(TEXT("after 10 s: %.1f km/h in %d at %.0f rpm, clutch %s, %d lock changes"), Car.Kmh(), Car.Gearbox().Gear, Rpm(Car.State()),
			Car.Gearbox().Locked >= 0 ? TEXT("locked") : TEXT("slipping"), Changes));
		TestTrue(*FString::Printf(TEXT("walking pace (%.1f km/h)"), Car.Kmh()), Car.Kmh() > 4.0 && Car.Kmh() < 10.0);
		TestTrue(TEXT("locked at idle"), Car.Gearbox().Locked >= 0);
		TestTrue(*FString::Printf(TEXT("locks once, no chatter (%d changes)"), Changes), Changes <= 1);
	});

	It("upshifts flat out in the configured time", [this]()
	{
		FCar Car;
		Car.Drive(1.0, Pedals(0.0, 1.0));
		const DS::FDSGearboxParams& P = Car.Sim->GetParams().Gearbox;
		const int32 From = Car.Sim->GetHistory().Num();
		Car.Drive(20.0, Pedals(1.0));
		const TArray<DS::FDSVehicleState>& H = Car.Sim->GetHistory();
		FString Times;
		double Worst = 0.0, T100 = -1.0, T200 = -1.0;
		int32 Upshifts = 0;
		for (int32 i = From + 1; i < H.Num(); ++i)
		{
			const DS::FDSGearboxState& G = H[i].Powertrain.Gearbox;
			const double T = H[i].SimTime - H[From].SimTime;
			const double Kmh = H[i].Chassis.LinearVelocity.Length() * 3.6;
			if (T100 < 0.0 && Kmh >= 100.0) { T100 = T; }
			if (T200 < 0.0 && Kmh >= 200.0) { T200 = T; }
			if (G.Shifts == H[i - 1].Powertrain.Gearbox.Shifts) { continue; }
			++Upshifts;
			Times += FString::Printf(TEXT(" %d: %.0f ms"), G.Gear, G.LastShiftTime * 1e3);
			Worst = FMath::Max(Worst, FMath::Abs(G.LastShiftTime - P.UpshiftTime));
		}
		AddInfo(FString::Printf(TEXT("upshifts (request to lock, configured %.0f ms):%s"), P.UpshiftTime * 1e3, *Times));
		AddInfo(FString::Printf(TEXT("0-100 km/h %.2f s (published 4.1 s), 0-200 km/h %.2f s (14.1 s); %.0f km/h after 20 s"), T100, T200, Car.Kmh()));
		TestTrue(*FString::Printf(TEXT("up through 5th or further (%d shifts)"), Upshifts), Upshifts >= 4);
		TestTrue(*FString::Printf(TEXT("each within 10 ms of the configured time (worst %.1f ms off)"), Worst * 1e3), Worst <= 0.010);
	});

	It("reaches each gear's limiter speed on the paddles", [this]()
	{
		FCar Car;
		Car.Drive(1.0, Pedals(0.0, 1.0));
		const DS::FDSVehicleParams& P = Car.Sim->GetParams();
		DS::FDSVehicleInputs In = Pedals(1.0);
		In.GearboxMode = static_cast<uint8>(DS::EDSGearboxMode::Manual);
		for (int32 Gear = 1; Gear <= 3; ++Gear)
		{
			// Flat out until the limiter has held the speed for a second.
			Car.Drive(Gear == 1 ? 4.0 : 6.0, In);
			const DS::FDSVehicleState& S = Car.State();
			const double Re = 0.5 * (S.Wheels[DS::RL].RollingRadius + S.Wheels[DS::RR].RollingRadius);
			const double Expected = DS::GearSpeed(P.Gearbox, Gear, P.Engine.RedlineSpeed, Re) * 3.6;
			AddInfo(FString::Printf(TEXT("gear %d: %.1f km/h at %.0f rpm (formula %.1f km/h at the redline)"), S.Powertrain.Gearbox.Gear, Car.Kmh(), Rpm(S), Expected));
			TestEqual(TEXT("held the gear"), S.Powertrain.Gearbox.Gear, Gear);
			TestTrue(*FString::Printf(TEXT("gear %d limiter speed within 2 %% (%.1f vs %.1f km/h)"), Gear, Car.Kmh(), Expected), FMath::Abs(Car.Kmh() / Expected - 1.0) < 0.02);
			++In.ShiftUps;
		}
	});

	It("pulls from 1500 rpm in 3rd on the paddles with the clutch locked", [this]()
	{
		// Into 3rd, then gently down to 1500 rpm.
		FCar Car;
		Car.Drive(1.0, Pedals(0.0, 1.0));
		DS::FDSVehicleInputs In = Pedals(0.4);
		In.GearboxMode = static_cast<uint8>(DS::EDSGearboxMode::Manual);
		Car.Drive(3.0, In);
		for (int32 i = 0; i < 2; ++i)
		{
			++In.ShiftUps;
			Car.Drive(1.5, In);
		}
		In.Throttle = 0.0;
		In.Brake = 0.2;
		Car.Drive(10.0, [&In](const DS::FDSVehicleState& S)
		{
			if (Rpm(S) < 1500.0) { In.Brake = 0.0; In.Throttle = 1.0; }
			return In;
		});
		// (The loop above floors it at 1500 rpm and keeps it there for the rest of its 10 s.)
		const TArray<DS::FDSVehicleState>& H = Car.Sim->GetHistory();
		const double Ratio = DS::OverallRatio(Car.Sim->GetParams().Gearbox, 3);
		int32 Floored = INDEX_NONE;
		double MaxSlip = 0.0, FlooredRpm = 0.0;
		bool bLocked = true;
		for (int32 i = 0; i < H.Num(); ++i)
		{
			if (Floored == INDEX_NONE && H[i].Inputs.Throttle < 1.0) { continue; }
			if (Floored == INDEX_NONE) { Floored = i; FlooredRpm = Rpm(H[i]); }
			MaxSlip = FMath::Max(MaxSlip, FMath::Abs(DS::Units::RadSToRpm(H[i].Powertrain.Engine.Omega - Ratio * H[i].Driveline.Omega)));
			bLocked = bLocked && H[i].Powertrain.Gearbox.Locked == DS::ClutchFor(3) && H[i].Powertrain.Gearbox.Gear == 3;
		}
		AddInfo(FString::Printf(TEXT("3rd, floored at %.0f rpm: %.0f rpm and %.0f km/h %.1f s later; engine and gear at most %.1f rpm apart"),
			FlooredRpm, Rpm(Car.State()), Car.Kmh(), Floored == INDEX_NONE ? 0.0 : Car.State().SimTime - H[Floored].SimTime, MaxSlip));
		TestTrue(TEXT("reached 1500 rpm in 3rd and floored it"), Floored != INDEX_NONE && FlooredRpm < 1520.0 && FlooredRpm > 1400.0);
		TestTrue(TEXT("stays in 3rd with its clutch locked"), bLocked);
		TestTrue(*FString::Printf(TEXT("the engine never runs away from the gear (%.1f rpm)"), MaxSlip), MaxSlip < 5.0);
		TestTrue(*FString::Printf(TEXT("and pulls up through the revs (%.0f rpm)"), Rpm(Car.State())), Rpm(Car.State()) > 4000.0);
	});

	It("pulls from a 10 km/h roll in 1st in D with the clutch locked, about as fast as a launch passes it", [this]()
	{
		// 10.5 to 50 km/h flat out in 1st: from a steady roll (clutch locked, light throttle), and on the way
		// through in a standing start (clutch slipping at the pull-away speed). The roll has no gear to kick down to.
		struct FPull { double Seconds = -1.0, FromRpm = 0.0, MinRpm = 1e9; bool bLocked = true; };
		const auto Pull = [](double PedalBefore)
		{
			FCar Car;
			Car.Drive(1.0, Pedals(0.0, 1.0));
			FPull R;
			double T0 = -1.0;
			const int K = DS::ClutchFor(1);
			Car.Drive(25.0, [&](const DS::FDSVehicleState& S)
			{
				const bool bLocked = S.Powertrain.Gearbox.Locked == K && S.Powertrain.Gearbox.Gear == 1;
				if (T0 < 0.0 && Car.Kmh() >= 10.5 && (PedalBefore >= 1.0 || bLocked)) { T0 = S.SimTime; R.FromRpm = Rpm(S); }
				if (T0 >= 0.0 && R.Seconds < 0.0)
				{
					if (Car.Kmh() >= 50.0) { R.Seconds = S.SimTime - T0; }
					else { R.bLocked = R.bLocked && bLocked; R.MinRpm = FMath::Min(R.MinRpm, Rpm(S)); }
				}
				return Pedals(T0 >= 0.0 ? 1.0 : PedalBefore);
			});
			return R;
		};
		const FPull Roll = Pull(0.15);
		const FPull Launch = Pull(1.0);
		AddInfo(FString::Printf(TEXT("10.5-50 km/h in 1st: %.2f s from a roll (floored at %.0f rpm, never below %.0f rpm, clutch %s), %.2f s within a launch (at %.0f rpm)"),
			Roll.Seconds, Roll.FromRpm, Roll.MinRpm, Roll.bLocked ? TEXT("locked") : TEXT("slipped"), Launch.Seconds, Launch.FromRpm));
		TestTrue(TEXT("both reached 50 km/h"), Roll.Seconds > 0.0 && Launch.Seconds > 0.0);
		TestTrue(*FString::Printf(TEXT("floored between the slip speed and the launch speed (%.0f rpm)"), Roll.FromRpm), Roll.FromRpm > 950.0 && Roll.FromRpm < 2000.0);
		TestTrue(TEXT("the clutch stays locked in 1st"), Roll.bLocked);
		TestTrue(*FString::Printf(TEXT("the roll costs little against the launch (%.2f s against %.2f s)"), Roll.Seconds, Launch.Seconds), Roll.Seconds < Launch.Seconds + 0.5);
	});

	It("refuses a money shift on the paddles; the H-pattern makes one and grinds without the clutch", [this]()
	{
		// Up to 120 km/h in D, then two pulls on the down paddle: the second would over-rev.
		FCar Pdk;
		Pdk.Drive(1.0, Pedals(0.0, 1.0));
		Pdk.Drive(30.0, [](const DS::FDSVehicleState& S) { return Pedals(S.Chassis.LinearVelocity.Length() * 3.6 < 120.0 ? 1.0 : 0.15); });
		DS::FDSVehicleInputs In = Pedals(0.0);
		In.GearboxMode = static_cast<uint8>(DS::EDSGearboxMode::Manual);
		const int32 Start = Pdk.Gearbox().Gear;
		for (int32 i = 0; i < 4; ++i)
		{
			++In.ShiftDowns;
			Pdk.Drive(0.6, In);
		}
		AddInfo(FString::Printf(TEXT("PDK: %.0f km/h, 4 down pulls from %d -> %d, %.0f rpm, over-rev %.3f"), Pdk.Kmh(), Start, Pdk.Gearbox().Gear, Rpm(Pdk.State()),
			DS::OverRevSeverity(Pdk.Sim->GetParams().Engine, Pdk.State().Powertrain.Engine)));
		TestTrue(*FString::Printf(TEXT("stops at 3rd (%d)"), Pdk.Gearbox().Gear), Pdk.Gearbox().Gear == 3);
		TestEqual(TEXT("no over-rev"), DS::OverRevSeverity(Pdk.Sim->GetParams().Engine, Pdk.State().Powertrain.Engine), 0.0);

		// The same in the H-pattern: clutch in, 2nd, clutch out.
		FCar Manual;
		Manual.Drive(1.0, Pedals(0.0, 1.0));
		Manual.Drive(30.0, [](const DS::FDSVehicleState& S) { return Pedals(S.Chassis.LinearVelocity.Length() * 3.6 < 120.0 ? 1.0 : 0.15); });
		DS::FDSVehicleInputs H = Pedals(0.0);
		H.GearboxMode = static_cast<uint8>(DS::EDSGearboxMode::HPattern);
		H.Gear = Manual.Gearbox().Gear;
		Manual.Drive(0.5, H);
		// Into 3rd without the clutch: it grinds and stays in neutral.
		H.Gear = 3;
		Manual.Drive(0.3, H);
		TestTrue(*FString::Printf(TEXT("grinds out of gear (%d grinds, gear %d)"), Manual.Gearbox().Grinds, Manual.Gearbox().Gear), Manual.Gearbox().Grinds == 1 && Manual.Gearbox().Gear == 0);
		H.Clutch = 1.0;
		H.Gear = 2;
		Manual.Drive(0.3, H);
		// Dumping the clutch locks the rear wheels (the engine is far slower than 2nd's speed); the tyres then spin
		// the engine back up to road speed, past the redline, within about a second.
		H.Clutch = 0.0;
		Manual.Drive(1.5, H);
		const double Severity = DS::OverRevSeverity(Manual.Sim->GetParams().Engine, Manual.State().Powertrain.Engine);
		AddInfo(FString::Printf(TEXT("H-pattern: 2nd at %.0f km/h, peak %.0f rpm, over-rev %.3f"), Manual.Kmh(),
			DS::Units::RadSToRpm(Manual.State().Powertrain.Engine.PeakOverRev), Severity));
		TestEqual(TEXT("in 2nd"), Manual.Gearbox().Gear, 2);
		TestTrue(*FString::Printf(TEXT("money shift recorded (%.3f)"), Severity), Severity > 0.0);
	});

	It("coasts down to a stop through the gears without a jolt", [this]()
	{
		FCar Car;
		Car.Drive(1.0, Pedals(0.0, 1.0));
		Car.Drive(30.0, [](const DS::FDSVehicleState& S) { return Pedals(S.Chassis.LinearVelocity.Length() * 3.6 < 120.0 ? 1.0 : 0.15); });
		const int32 From = Car.Sim->GetHistory().Num();
		const int32 Gear0 = Car.Gearbox().Gear;
		const int32 Shifts0 = Car.Gearbox().Shifts;
		Car.Drive(25.0, [](const DS::FDSVehicleState& S) { return Pedals(0.0, S.Chassis.LinearVelocity.Length() > 0.3 ? 0.15 : 1.0); });
		const TArray<DS::FDSVehicleState>& H = Car.Sim->GetHistory();
		double MaxRise = 0.0;
		for (int32 i = From + 1; i < H.Num(); ++i)
		{
			const double V0 = H[i - 1].Chassis.LinearVelocity.Length(), V1 = H[i].Chassis.LinearVelocity.Length();
			if (V0 > 1.0) { MaxRise = FMath::Max(MaxRise, V1 - V0); }
		}
		AddInfo(FString::Printf(TEXT("from 120 km/h in %d: %d downshifts, stopped in %d at %.0f rpm; largest speed rise %.2e m/s in a step"),
			Gear0, Car.Gearbox().Shifts - Shifts0, Car.Gearbox().Gear, Rpm(Car.State()), MaxRise));
		TestTrue(*FString::Printf(TEXT("stopped (%.2f km/h)"), Car.Kmh()), Car.Kmh() < 1.0);
		TestEqual(TEXT("back in 1st"), Car.Gearbox().Gear, 1);
		TestTrue(TEXT("engine still running"), Car.State().Powertrain.Engine.bRunning);
		TestTrue(*FString::Printf(TEXT("never pushed forward by a shift (%.2e m/s)"), MaxRise), MaxRise < 1e-3);
	});

	It("starts again after a stall or running dry", [this]()
	{
		// H-pattern: dump the clutch in 1st with no throttle, then press it again.
		FCar Car;
		Car.Drive(1.0, Pedals(0.0, 1.0));
		DS::FDSVehicleInputs H = Pedals(0.0, 1.0);
		H.GearboxMode = static_cast<uint8>(DS::EDSGearboxMode::HPattern);
		H.Clutch = 1.0;
		H.Gear = 1;
		Car.Drive(0.5, H);
		H.Clutch = 0.0;
		Car.Drive(1.0, H);
		const bool bStalled = !Car.State().Powertrain.Engine.bRunning;
		H.Clutch = 1.0;
		Car.Drive(3.0, H);
		AddInfo(FString::Printf(TEXT("H-pattern: stalled %d, running again %d at %.0f rpm"), bStalled, Car.State().Powertrain.Engine.bRunning, Rpm(Car.State())));
		TestTrue(TEXT("dumping the clutch at a standstill stalls it"), bStalled);
		TestTrue(TEXT("it cranks and runs again with the clutch pressed"), Car.State().Powertrain.Engine.bRunning);

		// PDK: run the tank dry while driving, then refuel.
		FCar Pdk;
		Pdk.Drive(1.0, Pedals(0.0, 1.0));
		Pdk.Drive(3.0, Pedals(0.4));
		Pdk.Sim->SetFuelLitres(0.0);
		Pdk.Drive(4.0, Pedals(0.4));
		const bool bDead = !Pdk.State().Powertrain.Engine.bRunning;
		Pdk.Sim->SetFuelLitres(10.0);
		Pdk.Drive(3.0, Pedals(0.0, 1.0));
		AddInfo(FString::Printf(TEXT("PDK: dead when dry %d, running again %d at %.0f rpm in %d"), bDead, Pdk.State().Powertrain.Engine.bRunning, Rpm(Pdk.State()), Pdk.Gearbox().Gear));
		TestTrue(TEXT("dies when dry"), bDead);
		TestTrue(TEXT("restarts once refuelled"), Pdk.State().Powertrain.Engine.bRunning);
	});
}
