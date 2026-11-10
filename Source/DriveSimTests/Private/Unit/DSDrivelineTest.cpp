#include "Misc/AutomationTest.h"

#include "Sim/DSContact.h"
#include "Sim/DSForceAccumulator.h"
#include "Sim/DSUnits.h"
#include "Sim/DSVehicleModel.h"
#include "Sim/DSVehicleSpec.h"
#include "Sim/Powertrain/DSClutch.h"
#include "Sim/Powertrain/DSDriveline.h"
#include "Sim/Powertrain/DSGearbox.h"

#include <cmath>
#include <vector>

// Phase 4.6: half-shaft compliance, the output shaft's and the gearbox's inertia, per-gear efficiency, and the
// coupled solve's energy balance and stability. Docs/Physics/10-driveline.md.

namespace
{
	using namespace DS;

	constexpr double H = 1.0 / 2000.0;
	constexpr double TwoPi = 6.283185307179586;

	// The 911's gearbox: ratios and the overall final drive (3.39 x 0.92).
	const std::vector<double> Ratios = { 4.89, 3.17, 2.15, 1.56, 1.18, 0.94, 0.76, 0.61 };
	constexpr double Reverse = 3.99, FinalDrive = 3.39 * 0.92;

	// A rear-drive driveline on its own: the engine, one clutch and gear, the output shaft, an open differential,
	// two half-shafts and two wheels, each tied to the road by a tyre that acts as a damper.
	struct FChain
	{
		FDSDrivelineParams P;
		FDSDifferentialParams Diffs[NumDifferentials];
		bool bDriven[2] = { false, true };
		double EngineInertia = 0.2;
		double InputShaftInertia = 0.0;
		double WheelInertia = 1.2;
		double TyreRate = 0.0;   // N*m per rad/s of wheel speed over the road's
		FRadPerSec RoadSpeed = 0.0;
		FDSClutchLink Links[2];  // the gear is on link 0; no capacity: clutch open
		int Locked = -1;
		FRadPerSec Engine = 0.0;
		FRadPerSec Wheel[NumWheels] = {};
		FDSDrivelineState S;
		FDSDrivelineResult Last;
		double EngineWork = 0.0; // J, from the engine's torque
		double DamperHeat = 0.0; // J, in the shafts' damping

		FChain()
		{
			P.ShaftStiffness = 8000.0;
			P.OutputInertia = 0.05;
		}

		double Inertia() const { return P.OutputInertia + InputShaftInertia * Links[0].Ratio * Links[0].Ratio; }

		// Everything turning at one speed with the clutch locked in a gear: the shaft at Omega.
		void SetRolling(FRadPerSec Omega, double Ratio)
		{
			Links[0] = { Ratio, 1e9, 1.0 };
			Locked = 0;
			Engine = Ratio * Omega;
			S = FDSDrivelineState();
			S.Omega = Omega;
			RoadSpeed = Omega;
			for (FRadPerSec& W : Wheel) { W = Omega; }
		}

		// One substep with the gearbox's torque given, no engine.
		void StepTorque(FNewtonMetres Torque)
		{
			Step([&](const FDSAxleResponse&) { return Torque; });
		}

		// One substep with the engine making EngineTorque.
		void StepEngine(FNewtonMetres EngineTorque)
		{
			const FRadPerSec Before = S.Omega, EngineBefore = Engine;
			FDSCouplingResult C;
			Step([&](const FDSAxleResponse& Output)
			{
				C = SolveClutchCoupling(Links, Locked, Engine, Before, EngineTorque, EngineInertia, Output, H);
				return C.AxleTorque;
			});
			Locked = FinishClutchCoupling(Links, C, EngineBefore, Before, S.Omega, EngineTorque, EngineInertia, H, Engine);
			EngineWork += EngineTorque * 0.5 * (EngineBefore + Engine) * H;
		}

		// Kinetic energy of everything that turns, plus the shafts' wind-up.
		double Energy() const
		{
			double E = 0.5 * EngineInertia * Engine * Engine + 0.5 * Inertia() * S.Omega * S.Omega;
			for (int i = RL; i <= RR; ++i) { E += 0.5 * WheelInertia * Wheel[i] * Wheel[i] + 0.5 * P.ShaftStiffness * S.ShaftTwist[i] * S.ShaftTwist[i]; }
			return E;
		}

	private:
		template <typename FTorque>
		void Step(FTorque&& GearboxTorque)
		{
			auto Spin = [&](int i, FNewtonMetres T)
			{
				return IntegrateWheelSpin(Wheel[i], WheelInertia, H, T, TyreRate * (Wheel[i] - RoadSpeed), TyreRate, 0.0);
			};
			const double TwistBefore[2] = { S.ShaftTwist[RL], S.ShaftTwist[RR] };
			Last = StepDriveline(P, Diffs, bDriven, Inertia() - P.OutputInertia, S, H, Spin, GearboxTorque);
			for (int i = RL; i <= RR; ++i)
			{
				Wheel[i] = Last.Result[i].Omega;
				const double Rate = (S.ShaftTwist[i] - TwistBefore[i - RL]) / H;
				DamperHeat += P.ShaftDamping * Rate * Rate * H;
			}
		}
	};

	// Spectral radius of a square matrix: the growth of its powers, by repeated squaring with the scale kept apart.
	double SpectralRadius(std::vector<double> A, int N)
	{
		double LogScale = 0.0;
		constexpr int Squarings = 30;
		for (int s = 0; s < Squarings; ++s)
		{
			std::vector<double> B(N * N, 0.0);
			for (int i = 0; i < N; ++i) { for (int k = 0; k < N; ++k) { for (int j = 0; j < N; ++j) { B[i * N + j] += A[i * N + k] * A[k * N + j]; } } }
			double Norm = 0.0;
			for (double V : B) { Norm += V * V; }
			Norm = std::sqrt(Norm);
			if (!(Norm > 0.0)) { return 0.0; }
			for (double& V : B) { V /= Norm; }
			LogScale = 2.0 * LogScale + std::log(Norm);
			A = B;
		}
		return std::exp(LogScale / std::pow(2.0, Squarings));
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSDrivelineEfficiencyTest, "DriveSim.Unit.Driveline.Efficiency", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSDrivelineEfficiencyTest::RunTest(const FString&)
{
	TestTrue(TEXT("a 1:1 pair is the reference"), std::abs(MeshLossFactor(1.0) - 1.0) < 1e-12);
	TestTrue(*FString::Printf(TEXT("4.89:1 rubs 1.77 times as much (%.3f)"), MeshLossFactor(4.89)), std::abs(MeshLossFactor(4.89) - 1.7736) < 1e-3);
	TestTrue(TEXT("an overdrive rubs as its inverse does"), std::abs(MeshLossFactor(0.5) - MeshLossFactor(2.0)) < 1e-12);

	const FDSGearboxParams G = MakeGearboxParams(Ratios, Reverse, FinalDrive, 0.90, 450.0);
	TestTrue(TEXT("usable"), !*CheckGearboxParams(G));
	FString Line;
	int Best = 1;
	for (int Gear = 1; Gear <= NumGears(G); ++Gear)
	{
		Line += FString::Printf(TEXT(" %.3f"), GearEfficiency(G, Gear));
		if (GearEfficiency(G, Gear) > GearEfficiency(G, Best)) { Best = Gear; }
	}
	AddInfo(FString::Printf(TEXT("crank to wheels, 1st to 8th:%s; reverse %.3f"), *Line, GearEfficiency(G, -1)));
	TestTrue(*FString::Printf(TEXT("the gear nearest 1:1 is the best (gear %d) and has the data's figure"), Best), Best == 6 && std::abs(GearEfficiency(G, 6) - 0.90) < 1e-12);
	TestTrue(TEXT("1st loses the most"), GearEfficiency(G, 1) < GearEfficiency(G, 2) && GearEfficiency(G, 2) < GearEfficiency(G, 3));
	TestTrue(*FString::Printf(TEXT("1st still within 85-90 %% (%.3f)"), GearEfficiency(G, 1)), GearEfficiency(G, 1) > 0.85 && GearEfficiency(G, 1) < 0.90);
	TestTrue(TEXT("the overdrives lose a little more than 6th"), GearEfficiency(G, 8) < GearEfficiency(G, 7) && GearEfficiency(G, 7) < GearEfficiency(G, 6));
	TestTrue(TEXT("neutral carries nothing"), GearEfficiency(G, 0) == 1.0);
	// A gearbox built by hand, without the per-gear list, has its one figure in every gear.
	FDSGearboxParams Plain;
	Plain.GearRatios = Ratios;
	Plain.Efficiency = 0.9;
	TestTrue(TEXT("one figure for every gear without the list"), GearEfficiency(Plain, 1) == 0.9 && GearEfficiency(Plain, -1) == 0.9);
	FDSGearboxParams Bad = G;
	Bad.GearEfficiency.pop_back();
	TestTrue(TEXT("a list that misses a gear is rejected"), *CheckGearboxParams(Bad) != 0);

	// Each clutch's torque reaches the axle through its own gear's efficiency; engine braking loses it the other way.
	FDSAxleResponse Axle;
	Axle.Omega0 = 30.0;
	Axle.Gain = H / 400.0;
	const FDSClutchLink Links[2] = { { 10.0, 100.0, 0.85 }, { 6.0, 50.0, 0.95 } };
	const FDSCouplingResult Drive = SolveClutchCoupling(Links, -1, 400.0, 30.0, 300.0, 0.2, Axle, H); // engine above both gears' speeds
	TestTrue(*FString::Printf(TEXT("driving: %.1f Nm at the axle"), Drive.AxleTorque), std::abs(Drive.AxleTorque - (10.0 * 100.0 * 0.85 + 6.0 * 50.0 * 0.95)) < 1e-9);
	const FDSCouplingResult Brake = SolveClutchCoupling(Links, -1, 100.0, 30.0, 0.0, 0.2, Axle, H); // engine below both
	TestTrue(*FString::Printf(TEXT("braking: %.1f Nm at the axle"), Brake.AxleTorque), std::abs(Brake.AxleTorque + (10.0 * 100.0 / 0.85 + 6.0 * 50.0 / 0.95)) < 1e-9);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSDrivelineShaftTest, "DriveSim.Unit.Driveline.Shaft", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSDrivelineShaftTest::RunTest(const FString&)
{
	// Parameter checks.
	{
		FDSDrivelineParams P;
		TestTrue(TEXT("rigid shafts with no inertia are usable"), !*CheckDrivelineParams(P) && !HasCompliantShafts(P));
		P.ShaftDamping = 10.0;
		TestTrue(TEXT("damping without a stiffness is rejected"), *CheckDrivelineParams(P) != 0);
		P.ShaftStiffness = -1.0;
		TestTrue(TEXT("a negative stiffness is rejected"), *CheckDrivelineParams(P) != 0);
	}
	// Wheels held by the road: a steady torque winds each shaft up to T / k and the output shaft stops.
	{
		FChain C;
		C.P.ShaftDamping = 30.0;
		C.TyreRate = 1e9;
		for (int i = 0; i < 2000; ++i) { C.StepTorque(1000.0); }
		TestTrue(*FString::Printf(TEXT("each shaft carries half (%.2f, %.2f Nm)"), C.Last.Wheel[RL], C.Last.Wheel[RR]),
			std::abs(C.Last.Wheel[RL] - 500.0) < 1e-6 && std::abs(C.Last.Wheel[RR] - 500.0) < 1e-6);
		TestTrue(*FString::Printf(TEXT("wound up 500 Nm / 8000 Nm/rad = 0.0625 rad (%.6f)"), C.S.ShaftTwist[RL]), std::abs(C.S.ShaftTwist[RL] - 0.0625) < 1e-6);
		TestTrue(*FString::Printf(TEXT("the output shaft has stopped (%.2e rad/s)"), C.S.Omega), std::abs(C.S.Omega) < 1e-6);
		TestTrue(TEXT("the undriven wheels' shafts stay unwound"), C.S.ShaftTwist[FL] == 0.0 && C.S.ShaftTwist[FR] == 0.0);
	}
	// Rigid shafts: the output shaft turns with the wheels, and its inertia adds to theirs: a = T / (J + 2 I).
	{
		FChain C;
		C.P.ShaftStiffness = 0.0;
		C.P.OutputInertia = 3.0;
		for (int i = 0; i < 2000; ++i) { C.StepTorque(540.0); }
		const double Expected = 540.0 / (3.0 + 2.0 * 1.2) * 1.0;
		TestTrue(*FString::Printf(TEXT("rigid: %.4f rad/s after 1 s (%.4f)"), C.S.Omega, Expected), std::abs(C.S.Omega / Expected - 1.0) < 1e-9);
		TestTrue(TEXT("rigid: the wheels at the shaft's speed, nothing wound up"),
			std::abs(C.Wheel[RL] - C.S.Omega) < 1e-9 && std::abs(C.Wheel[RR] - C.S.Omega) < 1e-9 && C.S.ShaftTwist[RL] == 0.0);
	}
	// Compliant, the same push: the same speed in the end, with the shafts wound up by the torque they carry.
	{
		FChain C;
		C.P.OutputInertia = 3.0;
		C.P.ShaftDamping = 30.0;
		for (int i = 0; i < 2000; ++i) { C.StepTorque(540.0); }
		const double Mean = (3.0 * C.S.Omega + 1.2 * (C.Wheel[RL] + C.Wheel[RR])) / 5.4; // angular momentum over the inertia
		TestTrue(*FString::Printf(TEXT("compliant: the same momentum (%.4f rad/s)"), Mean), std::abs(Mean / 100.0 - 1.0) < 1e-9);
		// Each wheel needs I a = 1.2 x 100 = 120 Nm.
		TestTrue(*FString::Printf(TEXT("each shaft carries what its wheel's inertia takes (%.2f Nm)"), C.Last.Wheel[RL]), std::abs(C.Last.Wheel[RL] - 120.0) < 0.5);
	}
	// Free vibration: the output shaft (J) against the two wheels (I each) on their shafts, w^2 = 2k/J + k/I.
	auto Ring = [](double Damping, double& Frequency, double& EnergyLeft, bool& bGrew)
	{
		FChain C;
		C.P.OutputInertia = 2.0;
		C.P.ShaftDamping = Damping;
		C.S.ShaftTwist[RL] = C.S.ShaftTwist[RR] = 0.1;
		const double E0 = C.Energy();
		double Prev = 0.0, PrevEnergy = E0, First = -1.0, LastCross = 0.0;
		int Crossings = 0;
		bGrew = false;
		for (int i = 1; i <= 500; ++i) // 0.25 s
		{
			C.StepTorque(0.0);
			const double W = C.Wheel[RL];
			if (i > 1 && Prev * W < 0.0)
			{
				const double T = (i - 1 + Prev / (Prev - W)) * H;
				if (First < 0.0) { First = T; }
				LastCross = T;
				++Crossings;
			}
			Prev = W;
			if (C.Energy() > PrevEnergy * (1.0 + 1e-12)) { bGrew = true; }
			PrevEnergy = C.Energy();
		}
		Frequency = Crossings > 1 ? 0.5 * (Crossings - 1) / (LastCross - First) : 0.0;
		EnergyLeft = C.Energy() / E0;
	};
	const double Expected = std::sqrt(2.0 * 8000.0 / 2.0 + 8000.0 / 1.2) / TwoPi;
	double Frequency = 0.0, Left = 0.0;
	bool bGrew = false;
	Ring(0.0, Frequency, Left, bGrew);
	TestTrue(*FString::Printf(TEXT("undamped: rings at %.2f Hz (%.2f Hz)"), Frequency, Expected), std::abs(Frequency / Expected - 1.0) < 0.01);
	TestTrue(TEXT("undamped: its energy never grows"), !bGrew);
	// Backward Euler takes w h / 2 = 3 % of critical of its own at this frequency.
	TestTrue(*FString::Printf(TEXT("undamped: %.0f %% of the energy left after 0.25 s, the solver's own damping"), Left * 100.0), Left > 0.10 && Left < 0.25);
	Ring(30.0, Frequency, Left, bGrew);
	TestTrue(*FString::Printf(TEXT("damped: %.1e of the energy left after 0.25 s"), Left), Left < 1e-4 && !bGrew);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSDrivelineEnergyTest, "DriveSim.Unit.Driveline.Energy", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSDrivelineEnergyTest::RunTest(const FString&)
{
	// No losses and no tyre slip: each wheel carries half the car's mass at its radius, the gear is lossless, and
	// the engine's torque comes in over 0.3 s. Then the turning parts' energy is the engine's work.
	auto Run = [this](double Damping, const TCHAR* Name)
	{
		FChain C;
		C.P.ShaftDamping = Damping;
		C.InputShaftInertia = 0.008;
		C.WheelInertia = 1.2 + 0.5 * 1595.0 * 0.34 * 0.34;
		const double Ratio = Ratios[1] * FinalDrive;
		C.SetRolling(10.0, Ratio);
		const double E0 = C.Energy();
		double MaxTwist = 0.0;
		for (int i = 0; i < 6000; ++i) // 3 s
		{
			C.StepEngine(400.0 * FMath::Min(i * H / 0.3, 1.0));
			MaxTwist = FMath::Max(MaxTwist, C.S.ShaftTwist[RL]);
		}
		const double Gained = C.Energy() - E0;
		const double Error = (Gained + C.DamperHeat - C.EngineWork) / C.EngineWork;
		AddInfo(FString::Printf(TEXT("%s: engine work %.1f kJ, energy gained %.1f kJ, damper heat %.2f J, balance %+.3f %%; shafts wound up to %.1f deg, %.1f rad/s at the end"),
			Name, C.EngineWork * 1e-3, Gained * 1e-3, C.DamperHeat, Error * 100.0, FMath::RadiansToDegrees(MaxTwist), C.S.Omega));
		TestTrue(*FString::Printf(TEXT("%s: the clutch stayed locked"), Name), C.Locked == 0);
		TestTrue(*FString::Printf(TEXT("%s: energy balance within 0.5 %% (%+.3f %%)"), Name, Error * 100.0), std::abs(Error) < 0.005);
		// What is missing went into the solver's own damping, never the other way.
		TestTrue(*FString::Printf(TEXT("%s: nothing gained from nowhere"), Name), Error <= 1e-9);
	};
	Run(0.0, TEXT("no damping"));
	Run(30.0, TEXT("30 N*m*s/rad"));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSDrivelineStabilityTest, "DriveSim.Unit.Driveline.Stability", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSDrivelineStabilityTest::RunTest(const FString&)
{
	// One substep is a linear map of (shaft speed, wheel speeds, shaft wind-ups) about steady rolling. Stable at
	// 2 kHz means no eigenvalue outside the unit circle: in every gear, clutch locked or open, with the tyres
	// loose, firm or rigid on the road, and with or without shaft damping.
	constexpr int N = 5;
	double Worst = 0.0;
	FString WorstCase;
	int Cases = 0;
	for (int Gear = -1; Gear <= static_cast<int>(Ratios.size()); ++Gear)
	{
		if (Gear == 0) { continue; }
		const double Ratio = (Gear < 0 ? -Reverse : Ratios[Gear - 1]) * FinalDrive;
		for (bool bLocked : { true, false })
		{
			for (double TyreRate : { 0.0, 300.0, 30000.0, 1e7 })
			{
				for (double Damping : { 0.0, 30.0, 300.0 })
				{
					for (double Stiffness : { 8000.0, 80000.0 })
					{
						FChain Base;
						Base.P.ShaftStiffness = Stiffness;
						Base.P.ShaftDamping = Damping;
						Base.InputShaftInertia = 0.008;
						Base.TyreRate = TyreRate;
						Base.SetRolling(200.0 / Ratio, Ratio);
						if (!bLocked) { Base.Links[0].Capacity = 0.0; Base.Locked = -1; }
						auto Advance = [&](const double* X, double* Out)
						{
							FChain C = Base;
							C.S.Omega += X[0];
							if (bLocked) { C.Engine = Ratio * C.S.Omega; }
							C.Wheel[RL] += X[1];
							C.Wheel[RR] += X[2];
							C.S.ShaftTwist[RL] += X[3];
							C.S.ShaftTwist[RR] += X[4];
							C.StepEngine(0.0);
							Out[0] = C.S.Omega - Base.S.Omega;
							Out[1] = C.Wheel[RL] - Base.Wheel[RL];
							Out[2] = C.Wheel[RR] - Base.Wheel[RR];
							Out[3] = C.S.ShaftTwist[RL];
							Out[4] = C.S.ShaftTwist[RR];
						};
						std::vector<double> A(N * N);
						for (int j = 0; j < N; ++j)
						{
							double X[N] = {}, Y[N];
							X[j] = 1e-3;
							Advance(X, Y);
							for (int i = 0; i < N; ++i) { A[i * N + j] = Y[i] / 1e-3; }
						}
						// The map really is linear: a mixed kick lands where the matrix says.
						if (Cases == 0)
						{
							const double X[N] = { 2e-3, -1e-3, 3e-3, 1e-4, -2e-4 };
							double Y[N];
							Advance(X, Y);
							double Off = 0.0;
							for (int i = 0; i < N; ++i)
							{
								double Sum = 0.0;
								for (int j = 0; j < N; ++j) { Sum += A[i * N + j] * X[j]; }
								Off = FMath::Max(Off, FMath::Abs(Sum - Y[i]));
							}
							TestTrue(*FString::Printf(TEXT("one substep is a linear map (off by %.1e)"), Off), Off < 1e-9);
						}
						const double Radius = SpectralRadius(A, N);
						++Cases;
						if (Radius > Worst)
						{
							Worst = Radius;
							WorstCase = FString::Printf(TEXT("gear %d, clutch %s, tyre %.0f, damping %.0f, stiffness %.0f"), Gear, bLocked ? TEXT("locked") : TEXT("open"), TyreRate, Damping, Stiffness);
						}
					}
				}
			}
		}
	}
	AddInfo(FString::Printf(TEXT("%d cases; largest spectral radius %.9f (%s)"), Cases, Worst, *WorstCase));
	TestTrue(*FString::Printf(TEXT("no eigenvalue outside the unit circle (%.9f)"), Worst), Worst <= 1.0 + 1e-7);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSDrivelineModelTest, "DriveSim.Unit.Driveline.Model", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FDSDrivelineModelTest::RunTest(const FString&)
{
	// The box car with all four wheels driven, at 10 m/s on half throttle with the chassis held: only the driveline moves.
	auto Advance = [](FDSVehicleModel& Car, int Steps)
	{
		const FDSVehicleParams& P = Car.GetParams();
		const FDSFlatGround Flat(0.0);
		FDSForceAccumulator Acc;
		FDSChassisState Ch;
		Ch.Position = { 0.0, 0.0, -StaticGroundZ(P) };
		Ch.CoGPosition = Ch.Position + P.Chassis.CoGOffset;
		Ch.LinearVelocity = { 10.0, 0.0, 0.0 };
		FDSVehicleInputs In;
		In.Throttle = 0.5;
		for (int i = 0; i < Steps; ++i)
		{
			Car.SetChassisState(Ch);
			Car.Step(0.002, In, Flat, Acc);
		}
	};
	FDSVehicleParams Rigid = FDSVehicleParams::MakeBoxCar();
	for (FDSWheelParams& W : Rigid.Wheels) { W.bDriven = true; }
	FDSVehicleParams Soft = Rigid;
	Soft.Driveline.ShaftStiffness = 8000.0;
	Soft.Driveline.ShaftDamping = 30.0;
	Soft.Driveline.OutputInertia = 0.05;
	TestTrue(TEXT("the four-wheel-drive box car on compliant shafts passes its checks"), CheckVehicleParams(Soft).empty());

	// Settled, compliant shafts carry what rigid ones do, each wound up by its torque; open and with the centre locked.
	for (bool bLockedCentre : { false, true })
	{
		if (bLockedCentre) { Rigid.Differential[DiffCentre] = Soft.Differential[DiffCentre] = MakeLockedDifferential(); }
		FDSVehicleModel A(Rigid), B(Soft);
		Advance(A, 1000);
		Advance(B, 1000);
		const FDSVehicleState& Sa = A.GetState();
		const FDSVehicleState& Sb = B.GetState();
		double WorstTorque = 0.0, WorstTwist = 0.0, WorstSpeed = 0.0;
		for (int i = 0; i < NumWheels; ++i)
		{
			WorstTorque = FMath::Max(WorstTorque, FMath::Abs(Sb.Wheels[i].DriveTorque / Sa.Wheels[i].DriveTorque - 1.0));
			WorstTwist = FMath::Max(WorstTwist, FMath::Abs(Sb.Driveline.ShaftTwist[i] * 8000.0 / Sb.Wheels[i].DriveTorque - 1.0));
			WorstSpeed = FMath::Max(WorstSpeed, FMath::Abs(Sb.Wheels[i].Omega / Sa.Wheels[i].Omega - 1.0));
		}
		const TCHAR* Name = bLockedCentre ? TEXT("locked centre") : TEXT("all open");
		AddInfo(FString::Printf(TEXT("%s: front %.1f Nm a wheel wound %.2f deg, rear %.1f Nm wound %.2f deg; output shaft %.2f rad/s"), Name, Sb.Wheels[FL].DriveTorque,
			FMath::RadiansToDegrees(Sb.Driveline.ShaftTwist[FL]), Sb.Wheels[RL].DriveTorque, FMath::RadiansToDegrees(Sb.Driveline.ShaftTwist[RL]), Sb.Driveline.Omega));
		// (Locked, the centre drags the smaller front wheels back to the rear axle's speed: their torque is negative.)
		TestTrue(*FString::Printf(TEXT("%s: every shaft carries torque"), Name), FMath::Abs(Sa.Wheels[FL].DriveTorque) > 50.0 && Sa.Wheels[RL].DriveTorque > 50.0);
		TestTrue(*FString::Printf(TEXT("%s: the torques of rigid shafts (%.2e off)"), Name, WorstTorque), WorstTorque < 0.01);
		TestTrue(*FString::Printf(TEXT("%s: the wheel speeds of rigid shafts (%.2e off)"), Name, WorstSpeed), WorstSpeed < 0.005);
		TestTrue(*FString::Printf(TEXT("%s: each shaft wound up by T / k (%.2e off)"), Name, WorstTwist), WorstTwist < 0.01);
		if (bLockedCentre)
		{
			const double Front = 0.5 * (Sb.Wheels[FL].Omega + Sb.Wheels[FR].Omega), Rear = 0.5 * (Sb.Wheels[RL].Omega + Sb.Wheels[RR].Omega);
			TestTrue(*FString::Printf(TEXT("locked centre: both axles at the output shaft's speed (%.4f, %.4f, %.4f rad/s)"), Front, Rear, Sb.Driveline.Omega),
				FMath::Abs(Front - Rear) < 1e-3 && FMath::Abs(Front - Sb.Driveline.Omega) < 1e-3);
		}
	}

	// Swapping the shafts under load keeps the torque they carry: stiffer, then rigid, then compliant again.
	{
		Soft.Differential[DiffCentre] = FDSDifferentialParams();
		FDSVehicleModel Car(Soft);
		Advance(Car, 1000);
		const double Before = Car.GetState().Wheels[RL].DriveTorque;
		FDSDrivelineParams Stiff = Soft.Driveline;
		Stiff.ShaftStiffness = 20000.0;
		Car.ApplyDrivelineEdit(Stiff);
		Advance(Car, 1);
		const double Stiffer = Car.GetState().Wheels[RL].DriveTorque;
		TestTrue(*FString::Printf(TEXT("2.5 times stiffer: %.1f Nm, as before (%.1f Nm)"), Stiffer, Before), FMath::Abs(Stiffer / Before - 1.0) < 0.02);
		TestTrue(TEXT("and wound up by T / k at the new stiffness"), FMath::Abs(Car.GetState().Driveline.ShaftTwist[RL] * 20000.0 / Stiffer - 1.0) < 0.02);
		Car.ApplyDrivelineEdit(FDSDrivelineParams());
		Advance(Car, 1);
		const double OnRigid = Car.GetState().Wheels[RL].DriveTorque;
		TestTrue(*FString::Printf(TEXT("rigid: %.1f Nm and nothing wound up"), OnRigid), FMath::Abs(OnRigid / Before - 1.0) < 0.02 && Car.GetState().Driveline.ShaftTwist[RL] == 0.0);
		Car.ApplyDrivelineEdit(Soft.Driveline);
		Advance(Car, 1);
		const double Again = Car.GetState().Wheels[RL].DriveTorque;
		TestTrue(*FString::Printf(TEXT("compliant again: %.1f Nm, with no dip"), Again), FMath::Abs(Again / Before - 1.0) < 0.02);
	}
	return true;
}
