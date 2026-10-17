#include "Testing/DSRobotControl.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace DS::Robot
{
	namespace
	{
		constexpr double Pi = 3.14159265358979323846;
		double KmhToMs(double V) { return V / 3.6; }
		double Clamp(double V, double Lo, double Hi) { return std::min(Hi, std::max(Lo, V)); }
	}

	// ---------------------------------------------------------------- path

	FPath::FPath(std::vector<FVec2> InPoints, bool bInClosed) : Points(std::move(InPoints)), bClosed(bInClosed)
	{
		if (bClosed && Points.size() >= 2)
		{
			Points.push_back(Points.front());
		}
		Cum.assign(Points.size(), 0.0);
		for (size_t i = 1; i < Points.size(); ++i)
		{
			Cum[i] = Cum[i - 1] + std::hypot(Points[i].X - Points[i - 1].X, Points[i].Y - Points[i - 1].Y);
		}
	}

	double FPath::Wrap(double S) const
	{
		if (!bClosed || Length() <= 0.0) { return S; }
		S = std::fmod(S, Length());
		return S < 0.0 ? S + Length() : S;
	}

	int FPath::SegmentAt(double S) const
	{
		const int Last = static_cast<int>(Points.size()) - 2;
		if (S <= 0.0) { return 0; }
		if (S >= Length()) { return Last; }
		const auto It = std::upper_bound(Cum.begin(), Cum.end(), S);
		return std::clamp(static_cast<int>(It - Cum.begin()) - 1, 0, Last);
	}

	FVec2 FPath::PointAt(double S) const
	{
		S = Wrap(S);
		const int i = SegmentAt(S);
		const FVec2& A = Points[i];
		const FVec2& B = Points[i + 1];
		const double Len = Cum[i + 1] - Cum[i];
		const double T = Len > 0.0 ? (S - Cum[i]) / Len : 0.0; // may run past 0..1 on an open path's ends
		return { A.X + (B.X - A.X) * T, A.Y + (B.Y - A.Y) * T };
	}

	double FPath::HeadingAt(double S) const
	{
		const int i = SegmentAt(Wrap(S));
		return std::atan2(Points[i + 1].Y - Points[i].Y, Points[i + 1].X - Points[i].X);
	}

	FPath::FProjection FPath::Project(FVec2 P, double HintS, double Window) const
	{
		FProjection Best;
		double BestD2 = 1e300;
		for (size_t i = 0; i + 1 < Points.size(); ++i)
		{
			if (Window > 0.0)
			{
				double Gap = std::abs(Cum[i] - HintS);
				if (bClosed) { Gap = std::min(Gap, Length() - Gap); }
				if (Gap > Window + (Cum[i + 1] - Cum[i])) { continue; }
			}
			const FVec2& A = Points[i];
			const FVec2& B = Points[i + 1];
			const double Dx = B.X - A.X, Dy = B.Y - A.Y;
			const double Len2 = Dx * Dx + Dy * Dy;
			if (Len2 <= 0.0) { continue; }
			const double T = Clamp(((P.X - A.X) * Dx + (P.Y - A.Y) * Dy) / Len2, 0.0, 1.0);
			const double Cx = A.X + Dx * T, Cy = A.Y + Dy * T;
			const double D2 = (P.X - Cx) * (P.X - Cx) + (P.Y - Cy) * (P.Y - Cy);
			if (D2 < BestD2)
			{
				BestD2 = D2;
				const double Len = std::sqrt(Len2);
				Best.S = Cum[i] + T * Len;
				// Right of direction (Dx, Dy) is (-Dy, Dx) with +Y to the right of +X.
				Best.Lateral = ((P.X - Cx) * -Dy + (P.Y - Cy) * Dx) / Len;
			}
		}
		return Best;
	}

	// ---------------------------------------------------------------- control primitives

	double FPid::Update(double Error, double Dt)
	{
		const double Deriv = (bHasPrev && Dt > 0.0) ? (Error - Prev) / Dt : 0.0;
		Prev = Error;
		bHasPrev = true;
		// Anti-windup: stop integrating while the output is saturated in the direction the error pushes.
		const double Unintegrated = Kp * Error + Ki * Integral + Kd * Deriv;
		const bool bSaturated = (Unintegrated >= OutputMax && Error > 0.0) || (Unintegrated <= OutputMin && Error < 0.0);
		if (!bSaturated)
		{
			Integral += Error * Dt;
		}
		if (Ki > 0.0)
		{
			const double Max = IntegralLimit / Ki;
			Integral = Clamp(Integral, -Max, Max);
		}
		return Kp * Error + Ki * Integral + Kd * Deriv;
	}

	double PurePursuitAngle(FVec2 RearAxle, double Yaw, FVec2 Target, double Wheelbase)
	{
		const double Dx = Target.X - RearAxle.X, Dy = Target.Y - RearAxle.Y;
		const double Lx = std::cos(Yaw) * Dx + std::sin(Yaw) * Dy;
		const double Ly = -std::sin(Yaw) * Dx + std::cos(Yaw) * Dy; // + = right
		const double Ld = std::hypot(Lx, Ly);
		if (Ld < 1e-6) { return 0.0; }
		const double Alpha = std::atan2(Ly, Lx);
		return std::atan2(2.0 * Wheelbase * std::sin(Alpha), Ld);
	}

	double FSteerPattern::Eval(double T) const
	{
		if (T < 0.0) { return 0.0; }
		switch (Type)
		{
		case EType::Step:
			return Amplitude * (RiseTime > 0.0 ? std::min(1.0, T / RiseTime) : 1.0);
		case EType::SineDwell:
		{
			// FMVSS 126: sine at FreqHz to the second peak (3/4 period), hold it for Dwell, finish the period, then 0.
			const double W = 2.0 * Pi * FreqHz;
			const double TPeak = 0.75 / FreqHz;
			if (T < TPeak) { return Amplitude * std::sin(W * T); }
			if (T < TPeak + Dwell) { return -Amplitude; }
			if (T < 1.0 / FreqHz + Dwell) { return Amplitude * std::sin(W * (T - Dwell)); }
			return 0.0;
		}
		}
		return 0.0;
	}

	// ---------------------------------------------------------------- runner

	FManoeuvreRunner::FManoeuvreRunner(FManoeuvre InManoeuvre, double InWheelbase, double InMaxSteerAngle, FRobotTuning InTuning)
		: M(std::move(InManoeuvre)), Wheelbase(InWheelbase), MaxSteerAngle(InMaxSteerAngle), Tuning(InTuning)
	{
	}

	const char* FManoeuvreRunner::PhaseName() const
	{
		return Phase < static_cast<int>(M.Phases.size()) ? M.Phases[Phase].Name.c_str() : "done";
	}

	double FManoeuvreRunner::Slew(double From, double To, double MaxDelta)
	{
		return From + Clamp(To - From, -MaxDelta, MaxDelta);
	}

	void FManoeuvreRunner::Finish(bool bPassed, const std::string& Failure)
	{
		Result.bDone = true;
		Result.bPassed = bPassed;
		Result.Failure = Failure;
	}

	bool FManoeuvreRunner::PhaseEnded(const FPhase& P, const FVehicleSample& S) const
	{
		const double Kmh = S.Speed * 3.6;
		if (P.UntilTime >= 0.0 && S.Time - PhaseStart >= P.UntilTime) { return true; }
		if (P.UntilSpeedAboveKmh >= 0.0 && Kmh >= P.UntilSpeedAboveKmh) { return true; }
		if (P.UntilSpeedBelowKmh >= 0.0 && Kmh <= P.UntilSpeedBelowKmh) { return true; }
		if (P.UntilDistance >= 0.0 && Result.Progress >= P.UntilDistance) { return true; }
		if (P.UntilLaps >= 0.0 && M.Path.Length() > 0.0 && Result.Progress / M.Path.Length() >= P.UntilLaps) { return true; }
		return false;
	}

	double FManoeuvreRunner::PathSteer(const FVehicleSample& S, double Dt)
	{
		const FVec2 Fwd = { std::cos(S.Yaw), std::sin(S.Yaw) };
		const FVec2 Rear = { S.Position.X - Fwd.X * Wheelbase * 0.5, S.Position.Y - Fwd.Y * Wheelbase * 0.5 };
		const double Lookahead = Tuning.LookaheadBase + Tuning.LookaheadPerMs * std::max(0.0, S.Speed);
		const FVec2 Target = M.Path.PointAt(PathS + Lookahead);
		// Pure pursuit for the path's curvature, plus PI on lateral error for slip and understeer. The car's lateral
		// response to steer grows with speed squared, so the correction is scheduled down above GainScheduleSpeed.
		const double V = std::max(S.Speed, 1.0);
		const double Schedule = std::min(1.0, (Tuning.GainScheduleSpeed / V) * (Tuning.GainScheduleSpeed / V));
		const double Pursuit = PurePursuitAngle(Rear, S.Yaw, Target, Wheelbase);
		// Yaw-rate damping against the rate the pursuit arc asks for: holds a car that is directionally unstable at
		// speed (the oversteering placeholder tyres above ~110 km/h), the way a steering robot's yaw loop does.
		// The instability grows with speed, so the damping does too above YawDampingSpeed.
		const double YawRateError = YawRate - S.Speed * std::tan(Pursuit) / Wheelbase;
		const double YawGain = Tuning.YawDamping * std::max(1.0, V / Tuning.YawDampingSpeed);
		const double Angle = Pursuit - Schedule * Tuning.Lateral.Update(LastLateralError, Dt) - YawGain * YawRateError;
		return Clamp(Angle / MaxSteerAngle, -1.0, 1.0);
	}

	FDSVehicleInputs FManoeuvreRunner::Step(const FVehicleSample& S)
	{
		FDSVehicleInputs In;
		In.Gear = 1;
		if (Result.bDone || M.Phases.empty() || M.Path.IsEmpty())
		{
			if (!Result.bDone) { Finish(false, "manoeuvre has no phases or path"); }
			In.Brake = 1.0;
			return In;
		}

		if (!bStarted)
		{
			bStarted = true;
			StartTime = PhaseStart = LastTime = S.Time;
			PathS = M.Path.Project(S.Position, 0.0, 0.0).S;
		}
		const double Dt = std::max(0.0, S.Time - LastTime);
		LastTime = S.Time;
		Result.Duration = S.Time - StartTime;
		YawRate = (Dt > 0.0 && bHasPrevYaw) ? std::remainder(S.Yaw - PrevYaw, 2.0 * Pi) / Dt : 0.0;
		PrevYaw = S.Yaw;
		bHasPrevYaw = true;
		Result.MaxSpeedKmh = std::max(Result.MaxSpeedKmh, S.Speed * 3.6);

		// Track progress along the path (unwrapped across laps).
		const FPath::FProjection Proj = M.Path.Project(S.Position, PathS, 30.0);
		double Delta = Proj.S - PathS;
		if (M.Path.IsClosed())
		{
			const double L = M.Path.Length();
			Delta = std::fmod(Delta + 1.5 * L, L) - 0.5 * L;
		}
		Result.Progress += Delta;
		PathS = Proj.S;
		LastLateralError = Proj.Lateral;

		// Advance through any phases whose end condition is met.
		while (Phase < static_cast<int>(M.Phases.size()) && PhaseEnded(M.Phases[Phase], S))
		{
			++Phase;
			PhaseStart = S.Time;
			Tuning.Speed.Reset();
		}
		if (Phase >= static_cast<int>(M.Phases.size()))
		{
			Result.RmsLateral = Result.MeasuredSamples > 0 ? std::sqrt(SumSq / Result.MeasuredSamples) : 0.0;
			if (M.MaxRmsLateralError >= 0.0 && Result.RmsLateral > M.MaxRmsLateralError)
			{
				char Buf[128];
				std::snprintf(Buf, sizeof(Buf), "RMS lateral error %.3f m above %.3f m", Result.RmsLateral, M.MaxRmsLateralError);
				Finish(false, Buf);
			}
			else
			{
				Finish(true, "");
			}
			In.Brake = 1.0;
			return In;
		}

		const FPhase& P = M.Phases[Phase];
		if (Result.Duration > M.MaxDuration)
		{
			Finish(false, "timed out in phase '" + P.Name + "'");
			In.Brake = 1.0;
			return In;
		}
		if (M.bHasBounds && (S.Position.X < M.BoundsMin.X || S.Position.X > M.BoundsMax.X || S.Position.Y < M.BoundsMin.Y || S.Position.Y > M.BoundsMax.Y))
		{
			Finish(false, "left the course area in phase '" + P.Name + "'");
			In.Brake = 1.0;
			return In;
		}

		// Steering.
		if (P.Steer == FPhase::ESteer::Path)
		{
			Result.MaxLateral = std::max(Result.MaxLateral, std::abs(Proj.Lateral));
			if (std::abs(Proj.Lateral) > M.MaxLateralError)
			{
				char Buf[160];
				std::snprintf(Buf, sizeof(Buf), "lateral error %.2f m above %.2f m in phase '%s'", Proj.Lateral, M.MaxLateralError, P.Name.c_str());
				Finish(false, Buf);
				In.Brake = 1.0;
				return In;
			}
			if (P.bMeasure)
			{
				SumSq += Proj.Lateral * Proj.Lateral;
				++Result.MeasuredSamples;
			}
			Steer = Slew(Steer, PathSteer(S, Dt), Tuning.SteerRate * Dt);
		}
		else if (P.Steer == FPhase::ESteer::Pattern)
		{
			Steer = Clamp(P.Pattern.Eval(S.Time - PhaseStart), -1.0, 1.0);
		}
		else
		{
			Steer = Slew(Steer, 0.0, Tuning.SteerRate * Dt);
		}

		// Pedals.
		double ThrottleTarget = 0.0, BrakeTarget = 0.0;
		switch (P.Drive)
		{
		case FPhase::EDrive::HoldSpeed:
		{
			const double Out = Tuning.Speed.Update(KmhToMs(P.DriveValue) - S.Speed, Dt);
			ThrottleTarget = Clamp(Out, 0.0, 1.0);
			BrakeTarget = Clamp(-Out, 0.0, 1.0);
			break;
		}
		case FPhase::EDrive::Throttle: ThrottleTarget = P.DriveValue; break;
		case FPhase::EDrive::Brake: BrakeTarget = P.DriveValue; break;
		case FPhase::EDrive::Coast: break;
		case FPhase::EDrive::KeepThrottle: ThrottleTarget = Throttle; BrakeTarget = Brake; break;
		}
		Throttle = Slew(Throttle, ThrottleTarget, Tuning.ThrottleRate * Dt);
		Brake = BrakeTarget;

		In.Steer = Steer;
		In.Throttle = Throttle;
		In.Brake = Brake;
		return In;
	}
}
