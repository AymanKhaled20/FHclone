#include "Sim/Powertrain/DSGearbox.h"

#include "Sim/DSUnits.h"
#include "Sim/Powertrain/DSEngine.h"

#include <algorithm>
#include <cmath>

namespace DS
{
	using Units::RadSToRpm;
	using Units::RpmToRadS;

	FDSGearboxParams MakeGearboxParams(const std::vector<double>& GearRatios, double ReverseRatio, double FinalDrive, double Efficiency,
		FNewtonMetres PeakEngineTorque)
	{
		FDSGearboxParams P;
		P.GearRatios = GearRatios;
		P.ReverseRatio = ReverseRatio;
		P.FinalDrive = FinalDrive;
		P.Efficiency = Efficiency;
		// Estimates. A third of the best gear's loss is the final drive's (a hypoid pair and the differential's
		// bearings: 4 % of a 12 % total). Of the gearbox's own loss in that gear, half is tooth friction, which
		// grows with the gear pair's tooth ratio (MeshLossFactor); the other half (bearings, seals, oil churning,
		// the clutches' pump) is taken as the same in every gear.
		constexpr double FinalDriveLossShare = 1.0 / 3.0;
		constexpr double MeshLossShare = 0.5;
		const double FinalDriveEfficiency = 1.0 - FinalDriveLossShare * (1.0 - Efficiency);
		const double BestLoss = 1.0 - Efficiency / FinalDriveEfficiency;
		double BestMesh = 1e9;
		for (double R : GearRatios) { BestMesh = std::min(BestMesh, MeshLossFactor(R)); }
		auto Overall = [&](double Ratio)
		{
			return (1.0 - BestLoss * (1.0 - MeshLossShare + MeshLossShare * MeshLossFactor(Ratio) / BestMesh)) * FinalDriveEfficiency;
		};
		for (double R : GearRatios) { P.GearEfficiency.push_back(Overall(R)); }
		if (!GearRatios.empty()) { P.ReverseEfficiency = Overall(ReverseRatio); }
		// Estimate: an input shaft with its clutch's inner plates and its gears.
		P.InputShaftInertia = 0.008;
		// Estimate: each wet clutch holds 1.6x the engine's peak torque, so it never slips once locked and the
		// shift control, not the clutch, sets the shift's feel.
		P.Clutch.Capacity = 1.6 * PeakEngineTorque;
		return P;
	}

	const char* CheckGearboxParams(const FDSGearboxParams& P)
	{
		if (P.GearRatios.empty() || !(P.FinalDrive > 0.0)) { return "a gearbox needs gear ratios and a final drive"; }
		for (size_t i = 0; i < P.GearRatios.size(); ++i)
		{
			if (!(P.GearRatios[i] > 0.0) || (i > 0 && !(P.GearRatios[i] < P.GearRatios[i - 1]))) { return "gear ratios must be positive and fall from 1st upwards"; }
		}
		if (!(P.ReverseRatio > 0.0)) { return "reverse ratio must be positive"; }
		if (!(P.Efficiency > 0.5 && P.Efficiency <= 1.0)) { return "driveline efficiency must be 0.5-1"; }
		if (!P.GearEfficiency.empty() && P.GearEfficiency.size() != P.GearRatios.size()) { return "each gear needs its efficiency"; }
		for (double E : P.GearEfficiency) { if (!(E > 0.5 && E <= 1.0)) { return "each gear's efficiency must be 0.5-1"; } }
		if (!(P.ReverseEfficiency == 0.0 || (P.ReverseEfficiency > 0.5 && P.ReverseEfficiency <= 1.0))) { return "reverse's efficiency must be 0.5-1"; }
		if (!(P.InputShaftInertia >= 0.0)) { return "the input shafts' inertia cannot be negative"; }
		if (!(P.Clutch.Capacity > 0.0 && P.Clutch.HeatCapacity > 0.0 && P.Clutch.Cooling > 0.0)) { return "clutch capacity, heat capacity and cooling must be positive"; }
		if (!(P.UpshiftTime > 0.0 && P.DownshiftTime > 0.0 && P.BlipHorizon > 0.0 && P.MinShiftInterval >= 0.0 && P.ManualHoldTime >= 0.0)) { return "shift times must be positive"; }
		if (!(P.TorquePhaseShare > 0.0 && P.TorquePhaseShare < 1.0 && P.ReleaseShare > 0.0 && P.ReleaseShare < 1.0 && P.UpshiftSparkCut >= 0.0 && P.UpshiftSparkCut <= 1.0))
		{
			return "shift phase shares and the spark cut must be 0-1";
		}
		if (!(P.CreepTorque >= 0.0 && P.CreepBrake > 0.0 && P.PullAwayGain > 0.0 && P.DownshiftDrag >= 0.0)) { return "creep brake and pull-away gain must be positive"; }
		// A gear that falls to the anti-lug speed shifts down; were the clutch to slip first, it would hold the gear.
		if (!(P.PullAwayBelowRpm > 0.0 && P.PullAwayBelowRpm <= P.DownRpmLight)) { return "the clutch must start to slip below the anti-lug speed, not above it"; }
		if (!(P.ParkSpeed > 0.0 && P.ParkLockTorque > 0.0)) { return "the park pawl needs a speed and a lock torque"; }
		if (!(P.BiteStart > P.BiteEnd)) { return "the clutch pedal must bite before it is fully home"; }
		if (!(P.UpRpmLight > P.DownRpmLight && P.UpRpmFull > P.DownRpmFull)) { return "upshift speeds must be above downshift speeds"; }
		return "";
	}

	namespace
	{
		// Engine rpm a gear asks for at this axle speed.
		double RpmIn(const FDSGearboxParams& P, int Gear, FRadPerSec AxleSpeed) { return RadSToRpm(std::abs(OverallRatio(P, Gear) * AxleSpeed)); }

		FDSGearboxCommand StepHPattern(const FDSGearboxParams& P, FDSGearboxState& S, const FDSGearboxInputs& In)
		{
			FDSGearboxCommand C;
			const int Want = std::clamp(In.Selector, -1, NumGears(P));
			if (Want != S.Gear)
			{
				// Out of gear needs no clutch; into one does: without it the gear grinds and stays out.
				if (Want == 0 || In.ClutchPedal >= P.BiteStart) { S.Gear = Want; S.bGrinding = false; }
				else
				{
					S.Gear = 0;
					if (!S.bGrinding) { ++S.Grinds; C.bGrind = true; }
					S.bGrinding = true;
				}
			}
			else { S.bGrinding = false; }
			const double Engage = Clamp((P.BiteStart - In.ClutchPedal) / (P.BiteStart - P.BiteEnd), 0.0, 1.0);
			if (S.Gear != 0) { C.Links[0] = { OverallRatio(P, S.Gear), ClutchCapacity(P.Clutch, S.Clutch[0], Engage * Engage), GearEfficiency(P, S.Gear) }; }
			return C;
		}
	}

	FDSGearboxCommand StepGearbox(const FDSGearboxParams& P, const FDSEngineParams& Engine, FDSGearboxState& S,
		const FDSGearboxInputs& In, FSeconds Dt)
	{
		const FRadPerSec Wa = In.AxleSpeed;
		// (The first step has no previous speed: a car spawned moving must not read as a huge acceleration.)
		if (!S.bHasPrevAxle) { S.PrevAxleSpeed = Wa; S.bHasPrevAxle = true; }
		S.AxleAccel += ((Wa - S.PrevAxleSpeed) / Dt - S.AxleAccel) * std::min(1.0, Dt / 0.02);
		S.PrevAxleSpeed = Wa;
		S.SinceShift += Dt;
		S.ManualHold = std::max(S.ManualHold - Dt, 0.0);
		// Paddle presses not yet acted on. A press during a shift waits for it to finish, so a double tap takes two
		// gears; presses with no gear to shift (park, neutral, reverse, the H-pattern) are dropped.
		const int Ups = In.ShiftUps - S.ShiftUps;
		const int Downs = In.ShiftDowns - S.ShiftDowns;
		auto DropPresses = [&] { S.ShiftUps = In.ShiftUps; S.ShiftDowns = In.ShiftDowns; };
		if (In.Mode != S.Mode)
		{
			S.Mode = In.Mode;
			S.NextGear = 0;
			S.ManualHold = 0.0;
		}
		// (Only the in-gear clutch control below keeps this set.)
		const bool bWasPullingAway = S.bPullingAway;
		S.bPullingAway = false;
		if (In.Mode == EDSGearboxMode::HPattern) { DropPresses(); return StepHPattern(P, S, In); }

		FDSGearboxCommand C;
		const int N = NumGears(P);
		const double Cmax = P.Clutch.Capacity;
		const FRadPerSec Idle = Engine.IdleSpeed;
		const double Up = UpshiftRpm(P, In.Pedal);
		const double Down = DownshiftRpm(P, In.Pedal);
		const double Limit = RadSToRpm(Engine.RedlineSpeed) + P.ProtectRpm;

		// Park, neutral and reverse; drive picks up in the gear that suits the speed.
		S.bParked = In.bPark && (S.bParked || std::abs(In.Speed) < P.ParkSpeed);
		if (In.bPark || In.Selector == 0)
		{
			DropPresses();
			S.Gear = S.NextGear = 0;
			C.bParkLock = S.bParked;
			return C;
		}
		if (In.Selector < 0)
		{
			if (S.Gear >= 0) { S.NextGear = 0; S.Gear = In.Speed < 1.0 ? -1 : 0; }
		}
		else if (S.Gear <= 0)
		{
			S.NextGear = 0;
			S.Gear = 0;
			if (In.Speed > -1.0)
			{
				S.Gear = 1;
				while (S.Gear < N && RpmIn(P, S.Gear, Wa) > P.DownTargetShare * Up) { ++S.Gear; }
			}
		}
		if (S.Gear <= 0) { DropPresses(); }
		if (S.Gear == 0) { return C; }

		// A shift is done when the on-coming clutch locks.
		if (S.NextGear != 0 && S.ShiftClock > 0.0 && S.Locked == ClutchFor(S.NextGear))
		{
			S.LastShiftTime = S.ShiftClock;
			S.Gear = S.NextGear;
			S.NextGear = 0;
			S.SinceShift = 0.0;
			++S.Shifts;
		}

		// Shift requests: the paddles, else the shift map.
		if (S.Gear > 0 && S.NextGear == 0)
		{
			const double Rpm = RpmIn(P, S.Gear, Wa);
			int Target = 0;
			if (Ups > 0 || Downs > 0)
			{
				// One press at a time, ups first; the rest wait for this shift to finish.
				if (Ups > 0) { ++S.ShiftUps; } else { ++S.ShiftDowns; }
				if (In.Mode == EDSGearboxMode::Auto) { S.ManualHold = P.ManualHoldTime; }
				const int Want = std::clamp(S.Gear + (Ups > 0 ? 1 : -1), 1, N);
				// Protection: a downshift that would over-rev the engine is refused, and so is an upshift that would
				// lug it below the anti-lug speed (it would only shift straight back down).
				const double WantRpm = RpmIn(P, Want, Wa);
				if (Want != S.Gear && WantRpm <= Limit && (Want < S.Gear || WantRpm >= P.DownRpmLight)) { Target = Want; }
			}
			else if (In.Mode == EDSGearboxMode::Auto && S.ManualHold <= 0.0)
			{
				if (S.SinceShift >= P.MinShiftInterval)
				{
					const bool bCornerHold = std::abs(In.LateralAccel) > P.CornerHoldAccel && Rpm < RadSToRpm(Engine.RedlineSpeed) - 300.0;
					if (S.Gear < N && Rpm >= Up && !bCornerHold && RpmIn(P, S.Gear + 1, Wa) > Down) { Target = S.Gear + 1; }
					else if (S.Gear > 1 && Rpm < Down)
					{
						// Down to the lowest gear that stays under the map's share of the upshift speed (kick-down
						// skips gears); a gear on the same shaft is not pre-selected, so stop one above it.
						int G = S.Gear - 1;
						while (G > 1 && RpmIn(P, G - 1, Wa) <= P.DownTargetShare * Up) { --G; }
						if ((S.Gear - G) % 2 == 0) { ++G; }
						if (RpmIn(P, G, Wa) < std::min(Up, Limit)) { Target = G; }
					}
				}
			}
			else if (S.Gear > 1 && Rpm < P.DownRpmLight && RpmIn(P, S.Gear - 1, Wa) <= Limit)
			{
				// Manual: no automatic upshifts, but never lug the engine towards a stall.
				Target = S.Gear - 1;
			}
			if (Target != 0)
			{
				S.NextGear = Target;
				S.ShiftClock = 0.0;
			}
		}

		const int K1 = ClutchFor(S.Gear);
		const double R1 = OverallRatio(P, S.Gear);
		const FNewtonMetres Te = In.EngineTorque;
		// Anti-stall: a stopped or stalling engine gets its clutch opened, and a shift in progress is abandoned.
		const bool bStalling = !In.bEngineRunning || In.EngineSpeed < 0.85 * Idle;
		if (bStalling) { S.NextGear = 0; }
		auto Link = [&](int K, int Gear, FNewtonMetres T)
		{
			C.Links[K] = { OverallRatio(P, Gear), std::clamp(T, 0.0, Cmax) * ClutchFade(P.Clutch, S.Clutch[K]), GearEfficiency(P, Gear) };
		};

		if (S.NextGear == 0)
		{
			// In gear: full clamp, except while pulling away. That starts when the gear is too slow to carry the
			// engine (below idle off the throttle, a little above it on the throttle) and lasts until the clutch
			// locks or the gear reaches the pull-away speed; a locked clutch above that stays locked however low
			// the engine pulls from. Pulling away, the clutch slips under control: holding the engine at the
			// pull-away speed on the throttle, creeping off it, open on the brake. It opens before the engine stalls.
			// (A lift lowers the pull-away speed, so it ends pulling away too: the clutch closes, and stays closed.)
			const FRadPerSec PullAway = Idle + Clamp(In.Pedal, 0.0, 1.0) * (RpmToRadS(P.PullAwayRpmFull) - Idle);
			const FRadPerSec SlipsBelow = std::min(PullAway, std::max(Idle, RpmToRadS(P.PullAwayBelowRpm)));
			S.bPullingAway = !bStalling && (R1 * Wa < SlipsBelow || (bWasPullingAway && S.Locked != K1 && R1 * Wa < PullAway));
			double T = Cmax;
			if (bStalling) { T = 0.0; }
			else if (S.bPullingAway)
			{
				// Creep fades out as the brake goes on, so a car held on the brake has its clutch open.
				if (In.Pedal < 0.02) { T = P.CreepTorque * Clamp(1.0 - In.Brake / P.CreepBrake, 0.0, 1.0); }
				else { T = Te + P.PullAwayGain * (In.EngineSpeed - PullAway); }
			}
			Link(K1, S.Gear, T);
			return C;
		}

		// Shifting.
		const int K2 = ClutchFor(S.NextGear);
		const double R2 = OverallRatio(P, S.NextGear);
		const bool bUp = S.NextGear > S.Gear;
		const FSeconds Time = bUp ? P.UpshiftTime : P.DownshiftTime;
		const FSeconds T0 = S.ShiftClock;
		S.ShiftClock += Dt;
		const double Slip = In.EngineSpeed - R2 * Wa;
		const bool bSynced = Slip * (bUp ? 1.0 : -1.0) < RpmToRadS(30.0);
		double T1 = 0.0, T2 = 0.0;
		if (bUp)
		{
			// Torque phase: the on-coming clutch takes the engine's torque as the off-going one lets go.
			const FSeconds Handover = P.TorquePhaseShare * Time;
			if (T0 < Handover)
			{
				const double X = T0 / Handover;
				T1 = (1.0 - X) * Cmax;
				T2 = X * std::abs(Te);
			}
			else
			{
				// Inertia phase: the engine acceleration that brings it to the new gear's speed as the shift time
				// runs out, and the clutch torque that gives it, with the ignition cut softening the kick.
				const double Want = R2 * S.AxleAccel - Slip / std::max(Time - T0, Dt);
				T2 = std::max(Te - Engine.Inertia * Want, 5.0);
				if (In.Pedal > 0.02) { C.SparkCut = P.UpshiftSparkCut; }
			}
		}
		else
		{
			// The off-going clutch lets go and a throttle blip lifts the engine to the new gear's speed. The on-coming
			// clutch drags it up only a little: a big drag would brake the car through the shift.
			const FSeconds Release = P.ReleaseShare * Time;
			T1 = T0 < Release ? (1.0 - T0 / Release) * std::abs(Te) : 0.0;
			const double Want = R2 * S.AxleAccel - Slip / std::max(Time - T0, P.BlipHorizon);
			// (Enough to overcome engine braking, so a lift during the shift cannot leave it hanging short.)
			T2 = Clamp(Engine.Inertia * Want - Te, 5.0, P.DownshiftDrag + std::max(-Te, 0.0));
			const double Friction = FrictionTorque(Engine, In.EngineSpeed);
			C.MinPedal = Clamp((Engine.Inertia * Want + Friction) / std::max(FullLoadTorque(Engine, In.EngineSpeed) + Friction, 1.0), 0.0, 1.0);
		}
		// At (or past) the new speed, or very late: clamp it so it locks.
		if (bSynced || T0 > Time + 0.6) { T2 = Cmax; }
		Link(K1, S.Gear, T1);
		Link(K2, S.NextGear, T2);
		return C;
	}
}
