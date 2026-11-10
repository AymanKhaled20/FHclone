#include "Misc/AutomationTest.h"
#include "Sim/DSContact.h"
#include "Sim/DSForceAccumulator.h"
#include "Sim/DSTelemetry.h"
#include "Sim/DSUnits.h"
#include "Sim/DSVehicleModel.h"
#include "Sim/DSVehicleSpec.h"
#include "Sim/Powertrain/DSDifferential.h"
#include "Sim/Subsystems/DSWheelIntegrator.h"

#include <cmath>

using namespace DS;

// Phase 4.5: the differential's lock capacity, its locked-or-slipping solve and the driveline it makes with the
// wheels, without a car.

namespace
{
	constexpr double H = 0.0005;   // s, a wheel substep
	constexpr double Inertia = 1.5; // kg*m^2, a rear wheel

	// A wheel at Omega against a constant load torque: its speed after a substep is linear in its drive torque.
	FDSAxleResponse Wheel(double Omega, double Load)
	{
		FDSAxleResponse R;
		R.Omega0 = Omega - H * Load / Inertia;
		R.Gain = H / Inertia;
		return R;
	}

	double After(const FDSAxleResponse& R, double Torque) { return R.Omega0 + R.Gain * Torque; }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSDifferentialCapacityTest, "DriveSim.Unit.Differential.Capacity", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSDifferentialCapacityTest::RunTest(const FString&)
{
	const FDSDifferentialParams Lsd = MakeClutchPackDifferential(60.0, 0.22, 0.27);
	TestEqual(TEXT("clutch pack data is valid"), FString(CheckDifferentialParams(Lsd)), FString());
	TestTrue(TEXT("preload alone with no input torque"), std::abs(DifferentialLockCapacity(Lsd, 0.0, true) - 60.0) < 1e-12);
	TestTrue(TEXT("driving: 60 + 0.22 x 1000 = 280 Nm"), std::abs(DifferentialLockCapacity(Lsd, 1000.0, true) - 280.0) < 1e-9);
	TestTrue(TEXT("coasting: 60 + 0.27 x 1000 = 330 Nm"), std::abs(DifferentialLockCapacity(Lsd, -1000.0, false) - 330.0) < 1e-9);
	TestTrue(TEXT("an open differential holds nothing"), DifferentialLockCapacity(MakeOpenDifferential(), 1000.0, true) == 0.0);
	TestTrue(TEXT("a clutch pack with no preload or ramps is open"), IsOpenDifferential(MakeClutchPackDifferential(0.0, 0.0, 0.0)));
	TestTrue(TEXT("and is flagged: the data meant a limited-slip one"), *CheckDifferentialParams(MakeClutchPackDifferential(0.0, 0.0, 0.0)) != 0);
	TestTrue(TEXT("a locked one is not"), !IsOpenDifferential(MakeLockedDifferential()));

	// Ramps: 4 faces a side, friction 0.1, 45 mm clutch radius, 40 mm ramp radius.
	const double Ramp45 = RampLockValue(Units::DegToRad(45.0), 4, 0.1, 0.045, 0.040);
	const double Ramp30 = RampLockValue(Units::DegToRad(30.0), 4, 0.1, 0.045, 0.040);
	AddInfo(FString::Printf(TEXT("ramp locking values: 45 deg %.3f, 30 deg %.3f"), Ramp45, Ramp30));
	TestTrue(TEXT("45 deg ramps lock 0.45"), std::abs(Ramp45 - 0.45) < 1e-9);
	TestTrue(TEXT("a shallower ramp locks harder"), std::abs(Ramp30 - 0.45 * std::sqrt(3.0)) < 1e-9);

	const FDSDifferentialParams Torsen = MakeTorsenDifferential(3.0, 2.0);
	TestTrue(TEXT("a bias ratio of 3 is a locking value of 0.5"), std::abs(Torsen.PowerLock - 0.5) < 1e-12);
	TestTrue(TEXT("a bias ratio of 2 is a locking value of 1/3"), std::abs(Torsen.CoastLock - 1.0 / 3.0) < 1e-12);

	// An electronic lock holds what its controller commands, and nothing until then.
	TestTrue(TEXT("an electronic lock with no command is open"), IsOpenDifferential(MakeElectronicDifferential()));
	TestTrue(TEXT("commanded to 300 Nm it holds 300 Nm at any input torque"), DifferentialLockCapacity(MakeElectronicDifferential(300.0), 0.0, true) == 300.0
		&& DifferentialLockCapacity(MakeElectronicDifferential(300.0), -900.0, false) == 300.0);

	TestTrue(TEXT("the input shaft turns at the split's mean of its outputs"), std::abs(DifferentialInputSpeed(MakeOpenDifferential(0.4), 10.0, 20.0) - 16.0) < 1e-12);

	FDSDifferentialParams Bad = Lsd;
	Bad.PowerLock = 1.2;
	TestTrue(TEXT("a locking value over 1 is flagged"), *CheckDifferentialParams(Bad) != 0);
	Bad = Lsd;
	Bad.TorqueSplit = 1.5;
	TestTrue(TEXT("a torque split over 1 is flagged"), *CheckDifferentialParams(Bad) != 0);
	Bad = MakeViscousDifferential(100.0, 0.0);
	TestTrue(TEXT("a viscous exponent of 0 is flagged"), *CheckDifferentialParams(Bad) != 0);
	Bad = MakeElectronicDifferential(-50.0);
	TestTrue(TEXT("a negative commanded lock is flagged"), *CheckDifferentialParams(Bad) != 0);

	// The reference data's words.
	FDSDifferentialParams D;
	TestTrue(TEXT("no type is open"), MakeDifferentialParams("", 0.0, 0.0, 0.0, D) && D.Type == EDSDifferentialType::Open);
	TestTrue(TEXT("open"), MakeDifferentialParams("open", 0.0, 0.0, 0.0, D) && D.Type == EDSDifferentialType::Open);
	TestTrue(TEXT("locked"), MakeDifferentialParams("locked", 0.0, 0.0, 0.0, D) && D.Type == EDSDifferentialType::Locked);
	TestTrue(TEXT("clutch_pack"), MakeDifferentialParams("clutch_pack", 60.0, 0.22, 0.27, D) && D.Type == EDSDifferentialType::ClutchPack && D.CoastLock == 0.27);
	TestTrue(TEXT("torsen"), MakeDifferentialParams("torsen", 0.0, 0.5, 0.33, D) && D.Type == EDSDifferentialType::Torsen && D.PowerLock == 0.5);
	TestTrue(TEXT("an unknown type is refused"), !MakeDifferentialParams("welded", 0.0, 0.0, 0.0, D));

	// A car whose data names an unknown differential fails the parameter check.
	FDSVehicleParams P = FDSVehicleParams::MakeBoxCar();
	P.DifferentialError = "unknown differential type 'welded'";
	bool bFlagged = false;
	for (const std::string& Problem : CheckVehicleParams(P)) { bFlagged |= Problem.find("welded") != std::string::npos; }
	TestTrue(TEXT("the parameter check reports it"), bFlagged);
	P = FDSVehicleParams::MakeBoxCar();
	P.Wheels[RL].bDriven = false;
	bFlagged = false;
	for (const std::string& Problem : CheckVehicleParams(P)) { bFlagged |= Problem.find("both wheels or neither") != std::string::npos; }
	TestTrue(TEXT("and an axle driven on one side only"), bFlagged);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSDifferentialSolveTest, "DriveSim.Unit.Differential.Solve", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSDifferentialSolveTest::RunTest(const FString&)
{
	// Open: an even split, whatever the wheels do.
	{
		const FDSDifferentialResult R = SolveDifferential(MakeOpenDifferential(), 1000.0, true, Wheel(60.0, 50.0), Wheel(40.0, 500.0));
		TestTrue(TEXT("open: 500 Nm a side"), R.TorqueA == 500.0 && R.TorqueB == 500.0 && R.LockTorque == 0.0 && !R.bLocked);
	}
	// A centre differential's 40:60 split.
	{
		const FDSDifferentialResult R = SolveDifferential(MakeOpenDifferential(0.4), 1000.0, true, Wheel(40.0, 0.0), Wheel(40.0, 0.0));
		TestTrue(TEXT("open 40:60"), std::abs(R.TorqueA - 400.0) < 1e-9 && std::abs(R.TorqueB - 600.0) < 1e-9);
	}
	// Locked: both outputs leave at one speed and the torques still add up to the input.
	{
		const FDSAxleResponse A = Wheel(50.0, 300.0), B = Wheel(40.0, 300.0);
		const FDSDifferentialResult R = SolveDifferential(MakeLockedDifferential(), 1000.0, true, A, B);
		AddInfo(FString::Printf(TEXT("locked, 10 rad/s apart: %.0f and %.0f Nm"), R.TorqueA, R.TorqueB));
		TestTrue(TEXT("locked: one speed"), R.bLocked && std::abs(After(A, R.TorqueA) - After(B, R.TorqueB)) < 1e-9);
		TestTrue(TEXT("locked: torque conserved"), std::abs(R.TorqueA + R.TorqueB - 1000.0) < 1e-6);
	}

	const FDSDifferentialParams Lsd = MakeClutchPackDifferential(60.0, 0.22, 0.27);
	// Inside its capacity the clutch pack holds the wheels together.
	{
		const FDSAxleResponse A = Wheel(40.02, 500.0), B = Wheel(40.0, 500.0);
		const FDSDifferentialResult R = SolveDifferential(Lsd, 1000.0, true, A, B);
		AddInfo(FString::Printf(TEXT("clutch pack, 0.02 rad/s apart: lock %.1f Nm of 280"), R.LockTorque));
		TestTrue(TEXT("clutch pack locks inside its capacity"), R.bLocked && std::abs(R.LockTorque - 60.0) < 1e-6);
		TestTrue(TEXT("and the speeds meet"), std::abs(After(A, R.TorqueA) - After(B, R.TorqueB)) < 1e-9);
	}
	// One wheel on ice, spinning: the pack slips at its capacity and the slower wheel gets the difference.
	{
		const FDSAxleResponse Ice = Wheel(60.0, 50.0), Road = Wheel(40.0, 500.0);
		const FDSDifferentialResult R = SolveDifferential(Lsd, 1000.0, true, Ice, Road);
		AddInfo(FString::Printf(TEXT("clutch pack, one wheel spinning: %.0f Nm to it, %.0f Nm to the other"), R.TorqueA, R.TorqueB));
		TestTrue(TEXT("slips at 280 Nm driving"), !R.bLocked && std::abs(R.TorqueB - R.TorqueA - 280.0) < 1e-9 && std::abs(R.LockTorque - 280.0) < 1e-9);
		TestTrue(TEXT("torque conserved"), std::abs(R.TorqueA + R.TorqueB - 1000.0) < 1e-9);
		// The other way round, the torque goes the other way.
		const FDSDifferentialResult M = SolveDifferential(Lsd, 1000.0, true, Road, Ice);
		TestTrue(TEXT("mirrored"), std::abs(M.TorqueA - R.TorqueB) < 1e-9 && std::abs(M.LockTorque + 280.0) < 1e-9);
		// On the overrun the coast ramps hold more.
		const FDSDifferentialResult C = SolveDifferential(Lsd, -1000.0, false, Ice, Road);
		TestTrue(TEXT("slips at 330 Nm coasting"), !C.bLocked && std::abs(C.TorqueB - C.TorqueA - 330.0) < 1e-9);
	}
	// Torsen: the slower wheel carries the bias ratio times the faster one's torque, and nothing without it.
	{
		const FDSDifferentialResult R = SolveDifferential(MakeTorsenDifferential(3.0, 3.0), 1000.0, true, Wheel(60.0, 50.0), Wheel(40.0, 500.0));
		TestTrue(*FString::Printf(TEXT("Torsen holds its bias ratio (%.0f : %.0f)"), R.TorqueB, R.TorqueA), std::abs(R.TorqueB / R.TorqueA - 3.0) < 1e-9);
		const FDSDifferentialResult Z = SolveDifferential(MakeTorsenDifferential(3.0, 3.0), 0.0, true, Wheel(60.0, 0.0), Wheel(40.0, 0.0));
		TestTrue(TEXT("Torsen with no input torque moves none"), Z.LockTorque == 0.0);
		// Locked, it carries less than its bias ratio allows.
		const FDSDifferentialResult L = SolveDifferential(MakeTorsenDifferential(3.0, 3.0), 1000.0, true, Wheel(40.02, 500.0), Wheel(40.0, 500.0));
		TestTrue(*FString::Printf(TEXT("Torsen locked: bias %.2f, under 3"), L.TorqueB / L.TorqueA), L.bLocked && L.TorqueB / L.TorqueA < 3.0 && L.TorqueB > L.TorqueA);
	}
	// An electronic lock commanded to 300 Nm slips at 300 Nm.
	{
		const FDSDifferentialResult R = SolveDifferential(MakeElectronicDifferential(300.0), 1000.0, true, Wheel(60.0, 50.0), Wheel(40.0, 500.0));
		TestTrue(TEXT("electronic lock slips at its command"), !R.bLocked && std::abs(R.TorqueB - R.TorqueA - 300.0) < 1e-9);
	}
	// Viscous: the torque follows the speed difference that is left.
	{
		const FDSAxleResponse A = Wheel(60.0, 50.0), B = Wheel(40.0, 500.0);
		const FDSDifferentialResult R = SolveDifferential(MakeViscousDifferential(100.0), 1000.0, true, A, B);
		const double Delta = After(A, R.TorqueA) - After(B, R.TorqueB);
		AddInfo(FString::Printf(TEXT("viscous 100 Nm per rad/s: %.1f rad/s apart, %.0f Nm"), Delta, R.LockTorque));
		TestTrue(TEXT("viscous torque = rate x speed difference"), std::abs(R.LockTorque - 100.0 * Delta) < 1e-6 && Delta > 19.0);
		// With no friction to hold it, it is never "locked", even with its outputs at one speed.
		TestTrue(TEXT("viscous at one speed is not locked"), !SolveDifferential(MakeViscousDifferential(100.0), 1000.0, true, Wheel(40.0, 500.0), Wheel(40.0, 500.0)).bLocked);
		// A fluid that thins as it shears: rate x difference^0.5.
		const FDSDifferentialResult T = SolveDifferential(MakeViscousDifferential(100.0, 0.5), 1000.0, true, A, B);
		const double DeltaT = After(A, T.TorqueA) - After(B, T.TorqueB);
		AddInfo(FString::Printf(TEXT("viscous, exponent 0.5: %.2f rad/s apart, %.0f Nm"), DeltaT, T.LockTorque));
		TestTrue(TEXT("viscous torque = rate x speed difference^0.5"), std::abs(T.LockTorque - 100.0 * std::sqrt(DeltaT)) < 1e-6 && DeltaT > 19.0);
	}
	// Two wheels held by their brakes: nothing to solve, nothing breaks.
	{
		FDSAxleResponse Held;
		const FDSDifferentialResult R = SolveDifferential(MakeLockedDifferential(), 300.0, true, Held, Held);
		TestTrue(TEXT("both outputs held: an even split"), R.TorqueA == 150.0 && R.TorqueB == 150.0);
	}

	// Over time: the wheel with the lighter load runs away 5 rad/s ahead; the pack pulls it back, locks once and
	// then carries exactly the difference in the loads.
	{
		double Wa = 45.0, Wb = 40.0;
		int Changes = 0;
		bool bLocked = false;
		int LockedAt = -1;
		FDSDifferentialResult R;
		for (int i = 0; i < 4000; ++i)
		{
			const FDSAxleResponse A = Wheel(Wa, 400.0), B = Wheel(Wb, 500.0);
			R = SolveDifferential(Lsd, 1000.0, true, A, B);
			Wa = After(A, R.TorqueA);
			Wb = After(B, R.TorqueB);
			if (R.bLocked != bLocked) { ++Changes; bLocked = R.bLocked; LockedAt = i; }
		}
		AddInfo(FString::Printf(TEXT("5 rad/s apart: locked after %d substeps, %d change of state in 2 s, then %.1f Nm"), LockedAt, Changes, R.LockTorque));
		TestTrue(TEXT("locks once, no chatter"), Changes == 1 && bLocked);
		TestTrue(TEXT("the wheels stay together"), std::abs(Wa - Wb) < 1e-9);
		TestTrue(TEXT("carrying the 100 Nm difference in their loads"), std::abs(R.LockTorque - 100.0) < 1e-6);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSDifferentialNodeTest, "DriveSim.Unit.Differential.Node", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSDifferentialNodeTest::RunTest(const FString&)
{
	// Against real wheels: one stopped and held by its brake, the other rolling free. A spool has to break the
	// held wheel loose, which a single linearisation cannot see.
	int Calls = 0;
	auto Held = [&](double T) { ++Calls; return IntegrateWheelSpin(0.0, Inertia, H, T, 0.0, 0.0, 2000.0).Omega; };
	auto Free = [&](double T) { ++Calls; return IntegrateWheelSpin(5.0, Inertia, H, T, 0.0, 0.0, 0.0).Omega; };
	const FDSDifferentialResult R = SolveDifferentialNode(MakeLockedDifferential(), 0.0, true, Held, Free);
	AddInfo(FString::Printf(TEXT("spool, one wheel held by 2000 Nm: %.0f Nm across, both at %.3f rad/s"), R.TorqueA, Held(R.TorqueA)));
	TestTrue(TEXT("a spool brings a held wheel and a free one to one speed"), std::abs(Held(R.TorqueA) - Free(R.TorqueB)) < 1e-9);
	TestTrue(TEXT("with (5 I / h + 2000) / 2 = 8500 Nm"), std::abs(R.TorqueA - 8500.0) < 1e-6 && std::abs(R.TorqueB + 8500.0) < 1e-6);

	// A wheel held at rest by a weak brake, already pushed backwards, against one creeping forwards: the spool
	// takes the held wheel off its brake backwards, where a trial torque forwards would find it immovable.
	{
		auto Weak = [](double T) { return IntegrateWheelSpin(0.0, Inertia, H, T, 0.0, 0.0, 40.0).Omega; };
		auto Creep = [](double T) { return IntegrateWheelSpin(1.0 / 300.0, Inertia, H, T, 0.0, 0.0, 0.0).Omega; };
		const FDSDifferentialResult S = SolveDifferentialNode(MakeLockedDifferential(), -60.0, false, Weak, Creep);
		AddInfo(FString::Printf(TEXT("spool, one wheel held by 40 Nm, -60 Nm in: %.2f and %.2f Nm, %.5f and %.5f rad/s"), S.TorqueA, S.TorqueB, Weak(S.TorqueA), Creep(S.TorqueB)));
		TestTrue(TEXT("the held wheel breaks away backwards: -45 and -15 Nm"), std::abs(S.TorqueA + 45.0) < 1e-6 && std::abs(S.TorqueB + 15.0) < 1e-6);
		TestTrue(TEXT("and both leave at one speed"), std::abs(Weak(S.TorqueA) - Creep(S.TorqueB)) < 1e-9);
	}

	// A weak pack leaves the held wheel held: it slips at its preload.
	const FDSDifferentialResult W = SolveDifferentialNode(MakeClutchPackDifferential(60.0, 0.0, 0.0), 0.0, true, Held, Free);
	TestTrue(TEXT("a 60 Nm preload slips against it"), !W.bLocked && std::abs(W.TorqueA - 30.0) < 1e-9 && Held(W.TorqueA) == 0.0);

	// An open differential asks the wheels nothing.
	Calls = 0;
	const FDSDifferentialResult O = SolveDifferentialNode(MakeOpenDifferential(), 800.0, true, Held, Free);
	TestTrue(TEXT("open: an even split without a solve"), Calls == 0 && O.TorqueA == 400.0 && O.TorqueB == 400.0);
	return true;
}

// The driveline in the model: four driven wheels on the box car, through the two axle differentials and the centre.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSDifferentialDrivelineTest, "DriveSim.Unit.Differential.Driveline", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSDifferentialDrivelineTest::RunTest(const FString&)
{
	// One second at 10 m/s, turning at YawRate, on half throttle. The chassis is held: only the wheels move.
	auto Run = [](const FDSVehicleParams& P, double YawRate, double Throttle = 0.5)
	{
		FDSVehicleModel Car(P);
		const FDSFlatGround Flat(0.0);
		FDSForceAccumulator Acc;
		FDSChassisState Ch;
		Ch.Position = { 0.0, 0.0, -StaticGroundZ(P) };
		Ch.CoGPosition = Ch.Position + P.Chassis.CoGOffset;
		Ch.LinearVelocity = { 10.0, 0.0, 0.0 };
		Ch.AngularVelocity = { 0.0, 0.0, YawRate };
		FDSVehicleInputs In;
		In.Throttle = Throttle;
		for (int i = 0; i < 500; ++i)
		{
			Car.SetChassisState(Ch);
			Car.Step(0.002, In, Flat, Acc);
		}
		return Car.GetState();
	};
	FDSVehicleParams Awd = FDSVehicleParams::MakeBoxCar();
	for (FDSWheelParams& W : Awd.Wheels) { W.bDriven = true; }
	TestTrue(TEXT("the four-wheel-drive box car passes its checks"), CheckVehicleParams(Awd).empty());

	// All open: a quarter each.
	{
		const FDSVehicleState S = Run(Awd, 0.0);
		const double T = S.Wheels[FL].DriveTorque;
		AddInfo(FString::Printf(TEXT("open: %.1f Nm a wheel; front axle %.2f rad/s, rear %.2f"), T,
			0.5 * (S.Wheels[FL].Omega + S.Wheels[FR].Omega), 0.5 * (S.Wheels[RL].Omega + S.Wheels[RR].Omega)));
		TestTrue(TEXT("open: every wheel gets the same torque"), T > 100.0 && S.Wheels[FR].DriveTorque == T && S.Wheels[RL].DriveTorque == T && S.Wheels[RR].DriveTorque == T);
		TestTrue(TEXT("open: the smaller front wheels turn faster"), S.Wheels[FL].Omega > S.Wheels[RL].Omega * 1.03);
	}
	// A 30:70 centre split.
	{
		FDSVehicleParams P = Awd;
		P.Differential[DiffCentre] = MakeOpenDifferential(0.3);
		const FDSVehicleState S = Run(P, 0.0);
		TestTrue(*FString::Printf(TEXT("30:70 centre: %.1f Nm front wheels, %.1f Nm rear"), S.Wheels[FL].DriveTorque, S.Wheels[RL].DriveTorque),
			std::abs(S.Wheels[RL].DriveTorque / S.Wheels[FL].DriveTorque - 7.0 / 3.0) < 1e-9);
	}
	// A locked centre turns both axles at one speed, whatever their tyres' sizes.
	{
		FDSVehicleParams P = Awd;
		P.Differential[DiffCentre] = MakeLockedDifferential();
		const FDSVehicleState S = Run(P, 0.0);
		const double Front = 0.5 * (S.Wheels[FL].Omega + S.Wheels[FR].Omega), Rear = 0.5 * (S.Wheels[RL].Omega + S.Wheels[RR].Omega);
		AddInfo(FString::Printf(TEXT("locked centre: front axle %.4f rad/s, rear %.4f, %.0f Nm moved to the rear"), Front, Rear, S.DiffLockTorque[DiffCentre]));
		TestTrue(TEXT("locked centre: one axle speed"), S.bDiffLocked[DiffCentre] && std::abs(Front - Rear) < 1e-6);
		// Each differential has its own telemetry channel.
		FDSTelemetryFrame Frame;
		FillTelemetryFrame(S, Frame);
		TestTrue(TEXT("telemetry records the centre differential's lock torque"), S.DiffLockTorque[DiffCentre] != 0.0
			&& Frame.Values[static_cast<int>(EDSTel::DiffLockTorqueCentre)] == static_cast<float>(S.DiffLockTorque[DiffCentre])
			&& Frame.Values[static_cast<int>(EDSTel::DiffLockTorque)] == static_cast<float>(S.DiffLockTorque[DiffRear])
			&& Frame.Values[static_cast<int>(EDSTel::DiffLockTorqueFront)] == static_cast<float>(S.DiffLockTorque[DiffFront]));
	}
	// An on-demand coupling: everything to the rear axle until the lock is commanded, then the front axle is
	// brought in by as much as the rear wheels' slip lets it take. (Tyres of one size, as such a car has.)
	{
		FDSVehicleParams P = Awd;
		for (FDSWheelParams& W : P.Wheels) { W.Radius = Awd.Wheels[RL].Radius; }
		P.Differential[DiffCentre] = MakeElectronicDifferential(0.0, 0.0);
		const FDSVehicleState Off = Run(P, 0.0, 1.0);
		P.Differential[DiffCentre] = MakeElectronicDifferential(400.0, 0.0);
		const FDSVehicleState On = Run(P, 0.0, 1.0);
		AddInfo(FString::Printf(TEXT("on-demand coupling, flat out: off %.0f Nm front wheels, %.0f Nm rear; commanded to 400 Nm: %.0f and %.0f Nm"),
			Off.Wheels[FL].DriveTorque, Off.Wheels[RL].DriveTorque, On.Wheels[FL].DriveTorque, On.Wheels[RL].DriveTorque));
		TestTrue(TEXT("off: rear-wheel drive"), Off.Wheels[FL].DriveTorque == 0.0 && Off.Wheels[FR].DriveTorque == 0.0 && Off.Wheels[RL].DriveTorque > 500.0);
		TestTrue(TEXT("on: the front axle takes half the commanded difference, 100 Nm a wheel"), std::abs(On.Wheels[FL].DriveTorque - 100.0) < 1e-6);
		TestTrue(TEXT("on: the rear wheels give up what the front ones take"), std::abs(On.Wheels[RL].DriveTorque + On.Wheels[FL].DriveTorque - Off.Wheels[RL].DriveTorque) < 50.0);
	}
	// An axle with only one wheel marked as driven still drives both through its differential.
	{
		FDSVehicleParams P = FDSVehicleParams::MakeBoxCar();
		P.Wheels[RL].bDriven = false;
		const FDSVehicleState S = Run(P, 0.0);
		TestTrue(TEXT("one wheel marked: both rear wheels driven"), S.Wheels[RL].DriveTorque > 100.0 && S.Wheels[RL].DriveTorque == S.Wheels[RR].DriveTorque);
	}
	// In a turn the rear wheels run at different speeds; a locked rear differential does not let them.
	{
		const FDSVehicleState Open = Run(Awd, 0.5);
		FDSVehicleParams P = Awd;
		P.Differential[DiffRear] = MakeLockedDifferential();
		const FDSVehicleState Locked = Run(P, 0.5);
		AddInfo(FString::Printf(TEXT("turning at 0.5 rad/s: rear wheels %.2f rad/s apart open, %.2g locked (%.0f Nm across)"),
			Open.Wheels[RL].Omega - Open.Wheels[RR].Omega, Locked.Wheels[RL].Omega - Locked.Wheels[RR].Omega, Locked.DiffLockTorque[DiffRear]));
		TestTrue(TEXT("open: the outer rear wheel turns faster"), std::abs(Open.Wheels[RL].Omega - Open.Wheels[RR].Omega) > 1.0);
		TestTrue(TEXT("locked: both rear wheels at one speed"), Locked.bDiffLocked[DiffRear] && std::abs(Locked.Wheels[RL].Omega - Locked.Wheels[RR].Omega) < 1e-6);
		TestTrue(TEXT("the front differential stays open"), std::abs(Locked.Wheels[FL].Omega - Locked.Wheels[FR].Omega) > 1.0);
	}
	return true;
}
