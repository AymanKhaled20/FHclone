#include "Sim/DSVehicleSpec.h"
#include "Sim/DSUnits.h"

#include <algorithm>

#include <cmath>
#include <cstdio>

namespace DS
{
	namespace
	{
		constexpr double G = 9.80665;

		double FrontAxleX(const FDSVehicleParams& P) { return 0.5 * (P.Wheels[FL].Hardpoint.X + P.Wheels[FR].Hardpoint.X); }
		double RearAxleX(const FDSVehicleParams& P) { return 0.5 * (P.Wheels[RL].Hardpoint.X + P.Wheels[RR].Hardpoint.X); }

		template <typename... Args>
		void Fail(std::vector<std::string>& Out, const char* Fmt, Args... A)
		{
			char Buf[256];
			std::snprintf(Buf, sizeof(Buf), Fmt, A...);
			Out.emplace_back(Buf);
		}

		void Fail(std::vector<std::string>& Out, const char* Msg) { Out.emplace_back(Msg); }
	}

	double FrontAxleShare(const FDSVehicleParams& P)
	{
		const double Front = FrontAxleX(P), Rear = RearAxleX(P);
		return (P.Chassis.CoGOffset.X - Rear) / (Front - Rear);
	}

	double StaticGroundZ(const FDSVehicleParams& P)
	{
		const double FrontShare = FrontAxleShare(P);
		double Sum = 0.0;
		for (int i = 0; i < NumWheels; ++i)
		{
			const double AxleShare = i < 2 ? FrontShare : 1.0 - FrontShare;
			const double Fz = P.Chassis.Mass * G * AxleShare * 0.5;
			// The spring carries the corner's load less its wheel's own weight.
			const FDSSuspensionParams& S = P.Suspension[i / 2];
			const double Sag = (Fz - S.UnsprungMass * G) / S.SpringRate;
			const double WheelCentreZ = P.Wheels[i].Hardpoint.Z - (S.RestLength - Sag);
			Sum += WheelCentreZ - LoadedRadius(P.Wheels[i].Radius, Fz / P.TyreVertical.Stiffness);
		}
		return Sum / NumWheels;
	}

	FDSVehicleParams MakeVehicleParams(const FDSVehicleSpec& S)
	{
		FDSVehicleParams P = FDSVehicleParams::MakeBoxCar();
		P.Chassis.Mass = S.Mass;
		P.Chassis.InertiaDiag = S.InertiaDiag;

		const double HalfWb = 0.5 * S.Wheelbase;
		const double HalfTrack[2] = { 0.5 * S.TrackFront, 0.5 * S.TrackRear };
		for (int i = 0; i < NumWheels; ++i)
		{
			const bool bFront = i < 2;
			const bool bLeft = i == FL || i == RL; // +Y is right
			FDSWheelParams& W = P.Wheels[i];
			W.Hardpoint = { bFront ? HalfWb : -HalfWb, (bLeft ? -1.0 : 1.0) * HalfTrack[bFront ? 0 : 1], W.Hardpoint.Z };
			W.Radius = bFront ? S.TyreRadiusFront : S.TyreRadiusRear;
			W.Width = bFront ? S.TyreWidthFront : S.TyreWidthRear;
		}

		// The suspension first: the ride height below depends on it.
		for (int a = 0; a < 2; ++a)
		{
			if (!(S.WheelRate[a] > 0.0)) { continue; }
			FDSSuspensionParams& Su = P.Suspension[a];
			Su.SpringRate = S.WheelRate[a];
			Su.UnsprungMass = S.UnsprungMass[a];
			Su.BumpSlow = S.DamperBump[a];
			Su.ReboundSlow = S.DamperRebound[a];
			Su.BumpFast = S.DamperBump[a] * S.DamperHighSpeedRatio;
			Su.ReboundFast = S.DamperRebound[a] * S.DamperHighSpeedRatio;
			Su.DamperKnee = S.DamperKnee;
			Su.MaxCompression = S.BumpStopGap[a];
			Su.BumpStopRate = S.BumpStopRate;
			Su.BumpStopCubic = S.BumpStopProgression > 0.0 ? S.BumpStopRate / (S.BumpStopProgression * S.BumpStopProgression) : 0.0;
			Su.AntiRollRate = S.AntiRollRate[a];
		}
		if (S.BrakePistonArea[0] > 0.0 && S.BrakePistonArea[1] > 0.0)
		{
			FDSBrakeParams& B = P.Brakes;
			for (int a = 0; a < 2; ++a)
			{
				B.PistonArea[a] = S.BrakePistonArea[a];
				B.EffectiveRadius[a] = S.BrakeRadius[a];
				B.DiscMass[a] = S.BrakeDiscMass[a];
				B.CoolingArea[a] = S.BrakeCoolingArea;
			}
			B.PadMu = S.BrakePadMu;
			B.MaxLinePressure = S.BrakeMaxPressure;
		}
		// CoG height is measured from the ground, which depends on how far the springs sag under the load split
		// the CoG's x position sets; that split does not depend on z, so x first, then z.
		P.Chassis.CoGOffset = { S.CoGX, 0.0, 0.0 };
		P.Chassis.CoGOffset.Z = StaticGroundZ(P) + S.CoGHeight;

		P.Drive.MaxWheelTorque = S.MaxWheelTorque;
		P.Drive.MaxPower = S.MaxWheelPower;
		P.Steering.MaxWheelAngle = S.MaxSteerAngle;
		P.Aero.DragArea = S.DragArea;
		for (int a = 0; a < 2; ++a)
		{
			P.Aero.LiftArea[a] = S.LiftArea[a];
			P.Aero.SpoilerSpeed[a] = S.SpoilerSpeed[a];
			// Stage 0 is retracted: the baseline.
			P.Aero.SpoilerLiftAreaRear[a + 1] = S.SpoilerLiftAreaRear[a];
			P.Aero.SpoilerDragArea[a + 1] = S.SpoilerDragArea[a];
		}
		P.Aero.CentreHeight = S.AeroCentreHeight;
		P.Tyre.RollingResistance = S.RollingResistance;
		P.Fuel.TankLitres = S.FuelTankLitres;
		if (!S.EngineCurveRpm.empty())
		{
			FDSEngineSpec E;
			E.CurveRpm = S.EngineCurveRpm;
			E.CurveNm = S.EngineCurveNm;
			E.DisplacementM3 = S.EngineDisplacement;
			E.MaxRpm = S.EngineMaxRpm;
			P.Engine = MakeEngineParams(E);
			if (!S.BoostCurveRpm.empty()) { P.Turbo = MakeTurboParams(S.BoostCurveRpm, S.BoostCurveBar); }
			// (An empty torque curve gives no clutch capacity, which the checks report.)
			P.Gearbox = MakeGearboxParams(S.GearRatios, S.ReverseRatio, S.FinalDrive, S.DrivelineEfficiency,
				S.EngineCurveNm.empty() ? 0.0 : *std::max_element(S.EngineCurveNm.begin(), S.EngineCurveNm.end()));
			P.Driveline.OutputInertia = TypicalOutputInertia;
		}
		P.Driveline.ShaftStiffness = S.HalfShaftStiffness;
		P.Driveline.ShaftDamping = S.HalfShaftDamping;
		{
			FDSDifferentialParams D;
			if (!MakeDifferentialParams(S.DifferentialType, S.DifferentialPreload, S.DifferentialLockPower, S.DifferentialLockCoast, D))
			{
				P.DifferentialError = "unknown differential type '" + S.DifferentialType + "'";
			}
			for (int a = 0; a < 2; ++a) { if (P.IsAxleDriven(a)) { P.Differential[a] = D; } }
		}
		// Estimate: the 992's tank sits under the front luggage floor; no published position, so centred on the front axle
		// line, 0.30 m above the ground.
		P.Fuel.TankPosition = { FrontAxleX(P), 0.0, StaticGroundZ(P) + 0.30 };

		if (!S.TyreTirFront.empty() || !S.TyreTirRear.empty())
		{
			const std::string* Text[2] = { &S.TyreTirFront, &S.TyreTirRear };
			const char* Axle[2] = { "front", "rear" };
			bool bOk = true;
			for (int a = 0; a < 2 && bOk; ++a)
			{
				const FDSTirParseResult R = ParseTir(*Text[a], P.TyreMF[a]);
				if (!R.bOk) { P.TyreError = std::string(Axle[a]) + " tyre: " + R.Error; bOk = false; }
			}
			if (bOk) { P.TyreModel = EDSTyreModel::MagicFormula; }
		}
		return P;
	}

	std::vector<std::string> CheckVehicleParams(const FDSVehicleParams& P)
	{
		std::vector<std::string> E;
		const FDSChassisParams& C = P.Chassis;
		if (!(C.Mass > 300.0 && C.Mass < 10000.0)) { Fail(E, "mass %.1f kg outside 300-10000 kg", C.Mass); }

		const FVec3d& I = C.InertiaDiag;
		if (!(I.X > 0.0 && I.Y > 0.0 && I.Z > 0.0)) { Fail(E, "inertia must be positive (%.1f, %.1f, %.1f)", I.X, I.Y, I.Z); }
		// A real body's principal moments obey the triangle inequality.
		else if (I.X + I.Y < I.Z || I.Y + I.Z < I.X || I.Z + I.X < I.Y) { Fail(E, "inertia (%.1f, %.1f, %.1f) violates the triangle inequality", I.X, I.Y, I.Z); }

		const double Front = FrontAxleX(P), Rear = RearAxleX(P);
		if (!(Front > Rear)) { Fail(E, "front axle x %.3f m is not ahead of rear axle x %.3f m", Front, Rear); }
		for (int Axle = 0; Axle < 2; ++Axle)
		{
			const FDSWheelParams& L = P.Wheels[Axle * 2];
			const FDSWheelParams& R = P.Wheels[Axle * 2 + 1];
			if (!(L.Hardpoint.Y < 0.0 && R.Hardpoint.Y > 0.0)) { Fail(E, "axle %d: left wheel must be at -Y and right at +Y", Axle); }
			if (std::abs(L.Hardpoint.Y + R.Hardpoint.Y) > 1e-6 || std::abs(L.Hardpoint.X - R.Hardpoint.X) > 1e-6) { Fail(E, "axle %d is not symmetric", Axle); }
			if (std::abs(L.BrakeShare + R.BrakeShare - 1.0) > 1e-6) { Fail(E, "axle %d brake shares sum to %.3f, not 1", Axle, L.BrakeShare + R.BrakeShare); }
			if (L.bDriven != R.bDriven) { Fail(E, "axle %d: drive goes to both wheels or neither", Axle); }
		}

		int Driven = 0, Steered = 0;
		for (int i = 0; i < NumWheels; ++i)
		{
			const FDSWheelParams& W = P.Wheels[i];
			if (!(W.Radius > 0.15 && W.Radius < 0.6)) { Fail(E, "wheel %d radius %.3f m outside 0.15-0.6 m", i, W.Radius); }
			if (!(W.Width > 0.1 && W.Width < 0.45)) { Fail(E, "wheel %d width %.3f m outside 0.1-0.45 m", i, W.Width); }
			if (!(W.Inertia > 0.0)) { Fail(E, "wheel %d inertia must be positive", i); }
			Driven += W.bDriven ? 1 : 0;
			Steered += W.bSteered ? 1 : 0;
		}
		if (Driven == 0) { Fail(E, "no driven wheels"); }
		if (Steered == 0) { Fail(E, "no steered wheels"); }

		for (int a = 0; a < 2; ++a)
		{
			const FDSSuspensionParams& S = P.Suspension[a];
			const char* Axle = a == 0 ? "front" : "rear";
			if (!(S.SpringRate > 0.0)) { Fail(E, "%s suspension: the wheel rate must be positive", Axle); }
			if (!(S.BumpSlow >= 0.0 && S.BumpFast >= 0.0 && S.ReboundSlow >= 0.0 && S.ReboundFast >= 0.0 && S.DamperKnee > 0.0))
			{
				Fail(E, "%s suspension: damping rates must not be negative, and the knee must be positive", Axle);
			}
			if (!(S.RestLength > 0.0 && S.MaxCompression > 0.0 && S.BumpStopRate >= 0.0 && S.BumpStopCubic >= 0.0))
			{
				Fail(E, "%s suspension: travel and bump stop must be positive", Axle);
			}
			if (!(S.AntiRollRate >= 0.0 && S.UnsprungMass >= 0.0)) { Fail(E, "%s suspension: anti-roll rate and unsprung mass must not be negative", Axle); }
			if (S.UnsprungMass > 0.0 && !(S.UnsprungMass * 4.0 < P.Chassis.Mass * 0.5)) { Fail(E, "%s suspension: unsprung mass %.1f kg too large", Axle, S.UnsprungMass); }
			if (Front > Rear && S.SpringRate > 0.0)
			{
				const double Share = a == 0 ? FrontAxleShare(P) : 1.0 - FrontAxleShare(P);
				const double Sag = (P.Chassis.Mass * G * Share * 0.5 - S.UnsprungMass * G) / S.SpringRate;
				if (!(Sag > 0.0 && Sag < S.MaxCompression)) { Fail(E, "%s suspension: static sag %.3f m is not inside the bump-stop gap %.3f m", Axle, Sag, S.MaxCompression); }
			}
		}
		{
			const FDSBrakeParams& B = P.Brakes;
			if (B.PistonArea[0] > 0.0 || B.PistonArea[1] > 0.0)
			{
				for (int a = 0; a < 2; ++a)
				{
					if (!(B.PistonArea[a] > 0.0 && B.EffectiveRadius[a] > 0.05 && B.DiscMass[a] > 0.0 && B.CoolingArea[a] > 0.0))
					{
						Fail(E, "%s brakes: piston area, radius, disc mass and cooling area must be positive", a == 0 ? "front" : "rear");
					}
				}
				if (!(B.PadMu > 0.1 && B.PadMu < 1.0 && B.MaxLinePressure > 0.0 && B.PressureLag >= 0.0 && B.DiscHeatCapacity > 0.0))
				{
					Fail(E, "brakes: pad friction %.2f outside 0.1-1, or line pressure, lag or heat capacity not positive", B.PadMu);
				}
				if (B.PadCurveC.size() != B.PadCurveShare.size() || B.PadCurveC.empty() || !std::is_sorted(B.PadCurveC.begin(), B.PadCurveC.end()))
				{
					Fail(E, "brakes: the pad curve needs as many shares as temperatures, rising");
				}
			}
		}
		if (!(P.TyreVertical.Stiffness > 0.0 && P.TyreVertical.Damping >= 0.0)) { Fail(E, "tyre vertical rates must be positive"); }
		else if (Front > Rear)
		{
			const double Share = FrontAxleShare(P);
			if (!(Share > 0.2 && Share < 0.8)) { Fail(E, "front axle share %.3f outside 0.2-0.8 (CoG x %.3f m)", Share, C.CoGOffset.X); }
			const double CoGHeight = C.CoGOffset.Z - StaticGroundZ(P);
			if (!(CoGHeight > 0.2 && CoGHeight < 1.2)) { Fail(E, "CoG height %.3f m above ground outside 0.2-1.2 m", CoGHeight); }
		}
		if (std::abs(C.CoGOffset.Y) > 0.05) { Fail(E, "CoG is %.3f m off the centreline", C.CoGOffset.Y); }

		if (!(P.Drive.MaxWheelTorque > 0.0 && P.Drive.MaxPower > 0.0)) { Fail(E, "drive torque and power must be positive"); }
		if (!(P.Steering.MaxWheelAngle > 0.1 && P.Steering.MaxWheelAngle < 1.0)) { Fail(E, "steering lock %.3f rad outside 0.1-1.0 rad", P.Steering.MaxWheelAngle); }
		if (!(P.Aero.DragArea > 0.1 && P.Aero.DragArea < 3.0)) { Fail(E, "drag area %.3f m^2 outside 0.1-3.0", P.Aero.DragArea); }
		if (!(P.Tyre.RollingResistance >= 0.0 && P.Tyre.RollingResistance < 0.05)) { Fail(E, "rolling resistance %.4f outside 0-0.05", P.Tyre.RollingResistance); }
		if (!(P.Tyre.Mu > 0.0)) { Fail(E, "tyre friction must be positive"); }
		if (!P.TyreError.empty()) { Fail(E, P.TyreError.c_str()); }
		if (P.TyreModel == EDSTyreModel::MagicFormula)
		{
			for (int a = 0; a < 2; ++a)
			{
				const FDSMagicFormulaParams& T = P.TyreMF[a];
				const double R = P.Wheels[a * 2].Radius;
				if (!(T.FNOMIN > 0.0 && T.NOMPRES > 0.0 && T.LONGVL > 0.0)) { Fail(E, "axle %d tyre: FNOMIN, NOMPRES and LONGVL must be positive", a); }
				if (std::abs(T.UNLOADED_RADIUS - R) > 0.01) { Fail(E, "axle %d tyre: .tir radius %.4f m does not match the wheel's %.4f m", a, T.UNLOADED_RADIUS, R); }
			}
		}
		if (const char* Fuel = CheckFuelParams(P.Fuel); *Fuel) { Fail(E, "fuel: %s", Fuel); }
		static const char* const DiffName[NumDifferentials] = { "front", "rear", "centre" };
		for (int d = 0; d < NumDifferentials; ++d)
		{
			if (const char* Diff = CheckDifferentialParams(P.Differential[d]); *Diff) { Fail(E, "%s differential: %s", DiffName[d], Diff); }
		}
		if (!P.DifferentialError.empty()) { Fail(E, P.DifferentialError.c_str()); }
		if (const char* Driveline = CheckDrivelineParams(P.Driveline); *Driveline) { Fail(E, "driveline: %s", Driveline); }
		if (!P.Engine.CurveSpeed.empty())
		{
			if (const char* Engine = CheckEngineParams(P.Engine); *Engine) { Fail(E, "engine: %s", Engine); }
			if (const char* Turbo = CheckTurboParams(P.Turbo); *Turbo) { Fail(E, "turbo: %s", Turbo); }
			if (const char* Gearbox = CheckGearboxParams(P.Gearbox); *Gearbox) { Fail(E, "gearbox: %s", Gearbox); }
			// (The clutch starts to slip below idle at the latest; a gear must shift down before that.)
			if (!(Units::RadSToRpm(P.Engine.IdleSpeed) < P.Gearbox.DownRpmLight)) { Fail(E, "gearbox: the anti-lug speed (%.0f rpm) must be above the engine's idle", P.Gearbox.DownRpmLight); }
		}
		return E;
	}
}
