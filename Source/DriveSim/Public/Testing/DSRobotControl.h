#pragma once

// Robot drivers for the proving ground: path following, speed hold and steer patterns, run as a list of
// phases (Tools/Tests/manoeuvres/*.json, written by Tools/Tests/make_manoeuvres.py). Pure C++ so the control
// logic is unit-testable without a world; UDSTestDriver feeds it the vehicle state and applies its inputs.
// Map frame, UE axes: +X forward, +Y right, yaw positive from +X toward +Y. Steer +1 is full right lock.

#include "Sim/DSVehicleInputs.h"

#include <string>
#include <vector>

namespace DS::Robot
{
	struct FVec2
	{
		double X = 0.0, Y = 0.0;
	};

	// Polyline path, open or closed, parametrised by arc length S.
	class DRIVESIM_API FPath
	{
	public:
		FPath() = default;
		FPath(std::vector<FVec2> InPoints, bool bInClosed);

		double Length() const { return Cum.empty() ? 0.0 : Cum.back(); }
		bool IsClosed() const { return bClosed; }
		bool IsEmpty() const { return Points.size() < 2; }

		// Point at arc length S: wraps on a closed path, extends along the end segments on an open one.
		FVec2 PointAt(double S) const;
		double HeadingAt(double S) const; // rad

		struct FProjection
		{
			double S = 0.0;       // arc length of the closest point
			double Lateral = 0.0; // signed distance, + = right of the path's direction
		};
		// Closest point, searched within +-Window metres of HintS (whole path if Window <= 0).
		FProjection Project(FVec2 P, double HintS, double Window) const;

	private:
		int SegmentAt(double S) const;
		double Wrap(double S) const;

		std::vector<FVec2> Points; // closed paths repeat the first point at the end
		std::vector<double> Cum;
		bool bClosed = false;
	};

	struct DRIVESIM_API FPid
	{
		double Kp = 0.0, Ki = 0.0, Kd = 0.0;
		double IntegralLimit = 1e9; // clamp on Ki * integral
		double OutputMin = -1e9, OutputMax = 1e9; // the actuator's range; the integral holds while the output is beyond it
		double Integral = 0.0, Prev = 0.0;
		bool bHasPrev = false;

		double Update(double Error, double Dt);
		void Reset() { Integral = 0.0; bHasPrev = false; }
	};

	// Front-wheel angle (rad, + right) that drives a kinematic bicycle of the given wheelbase through Target.
	DRIVESIM_API double PurePursuitAngle(FVec2 RearAxle, double Yaw, FVec2 Target, double Wheelbase);

	struct DRIVESIM_API FSteerPattern
	{
		enum class EType { Step, SineDwell };
		EType Type = EType::Step;
		double Amplitude = 0.0; // normalised steer; the sine's first half-wave goes this way
		double RiseTime = 0.1;  // step: linear ramp time
		double FreqHz = 0.7;    // sine with dwell (FMVSS 126)
		double Dwell = 0.5;     // s held at the second peak

		// Normalised steer at T seconds after the pattern starts.
		double Eval(double T) const;
	};

	struct FPhase
	{
		std::string Name;

		enum class ESteer { Path, Pattern, Zero };
		ESteer Steer = ESteer::Path;
		FSteerPattern Pattern;

		enum class EDrive { HoldSpeed, Throttle, Brake, Coast, KeepThrottle };
		EDrive Drive = EDrive::Coast;
		double DriveValue = 0.0; // km/h for HoldSpeed, pedal 0..1 for Throttle/Brake

		// The phase ends when any set condition is met (negative = unset).
		double UntilTime = -1.0, UntilSpeedAboveKmh = -1.0, UntilSpeedBelowKmh = -1.0, UntilDistance = -1.0, UntilLaps = -1.0;
		bool bMeasure = false; // lateral error RMS is accumulated over measured phases
	};

	struct FManoeuvre
	{
		std::string Name;
		std::string Description;
		FVec2 Start;
		double StartYaw = 0.0; // rad
		FPath Path;
		std::vector<FPhase> Phases;
		double MaxLateralError = 1.0;     // m, checked while following the path
		double MaxRmsLateralError = -1.0; // m over measured phases (negative = unchecked)
		double MaxDuration = 120.0;       // s
		bool bHasBounds = false;
		FVec2 BoundsMin, BoundsMax;
	};

	struct FVehicleSample
	{
		double Time = 0.0;  // s, any monotonic clock
		FVec2 Position;     // body origin
		double Yaw = 0.0;   // rad
		double Speed = 0.0; // forward, m/s
	};

	struct FResult
	{
		bool bDone = false;
		bool bPassed = false;
		std::string Failure;
		double Duration = 0.0;
		double Progress = 0.0;      // path distance covered, m (unwrapped on closed paths)
		double MaxLateral = 0.0;    // m, over path-following phases
		double RmsLateral = 0.0;    // m, over measured phases
		double MaxSpeedKmh = 0.0;
		int MeasuredSamples = 0;
	};

	struct FRobotTuning
	{
		double LookaheadBase = 3.0;  // m
		double LookaheadPerMs = 0.4; // s: lookahead grows with speed
		double GainScheduleSpeed = 12.0; // m/s: lateral correction falls with 1/v^2 above this
		double YawDamping = 0.04;    // rad of steer per rad/s of yaw-rate error
		double YawDampingSpeed = 33.0; // m/s: above this the yaw damping grows with speed
		double SteerRate = 2.5;      // normalised units per second
		double ThrottleRate = 2.0;   // per second
		FPid Lateral = { 0.04, 0.02, 0.0, 0.05 };  // rad per m of lateral error
		FPid Speed = { 0.12, 0.04, 0.0, 0.5, -1.0, 1.0 }; // pedal per m/s of speed error; brake is negative
	};

	class DRIVESIM_API FManoeuvreRunner
	{
	public:
		FManoeuvreRunner(FManoeuvre InManoeuvre, double InWheelbase, double InMaxSteerAngle, FRobotTuning InTuning = {});

		// One control update. Returns the inputs to apply until the next update.
		FDSVehicleInputs Step(const FVehicleSample& Sample);

		const FResult& GetResult() const { return Result; }
		const FManoeuvre& GetManoeuvre() const { return M; }
		int PhaseIndex() const { return Phase; }
		const char* PhaseName() const;
		double LastLateral() const { return LastLateralError; }

	private:
		void Finish(bool bPassed, const std::string& Failure);
		bool PhaseEnded(const FPhase& P, const FVehicleSample& S) const;
		double PathSteer(const FVehicleSample& S, double Dt);
		static double Slew(double From, double To, double MaxDelta);

		FManoeuvre M;
		double Wheelbase;
		double MaxSteerAngle;
		FRobotTuning Tuning;

		FResult Result;
		int Phase = 0;
		bool bStarted = false;
		double StartTime = 0.0, PhaseStart = 0.0, LastTime = 0.0;
		double PathS = 0.0;             // latest projection, wrapped
		double LastLateralError = 0.0;
		double PrevYaw = 0.0, YawRate = 0.0;
		bool bHasPrevYaw = false;
		double SumSq = 0.0;
		double Steer = 0.0, Throttle = 0.0, Brake = 0.0;
	};
}
