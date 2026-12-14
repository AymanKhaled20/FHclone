#include "Sim/DSTelemetry.h"

#include "Sim/DSUnits.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace DS
{
	namespace
	{
		const char* const ChannelNames[] = {
#define DS_TEL(Name, Unit) #Name,
#define DS_TEL_WHEEL(Name, Unit) #Name "_FL", #Name "_FR", #Name "_RL", #Name "_RR",
#include "Sim/DSTelemetryChannels.def"
#undef DS_TEL
#undef DS_TEL_WHEEL
		};

		const char* const ChannelUnits[] = {
#define DS_TEL(Name, Unit) Unit,
#define DS_TEL_WHEEL(Name, Unit) Unit, Unit, Unit, Unit,
#include "Sim/DSTelemetryChannels.def"
#undef DS_TEL
#undef DS_TEL_WHEEL
		};

		static_assert(sizeof(ChannelNames) / sizeof(ChannelNames[0]) == NumTelemetryChannels, "channel name table");
		static_assert(sizeof(FDSTelemetryFrame) == sizeof(float) * NumTelemetryChannels, "frames are written raw");
		static_assert(sizeof(ChannelUnits) / sizeof(ChannelUnits[0]) == NumTelemetryChannels, "channel unit table");

		float F(double V) { return static_cast<float>(V); }
		float Deg(double Rad) { return static_cast<float>(Units::RadToDeg(Rad)); }

		void AppendU16String(std::vector<std::uint8_t>& Out, const std::string& S)
		{
			const std::uint16_t Len = static_cast<std::uint16_t>(std::min<std::size_t>(S.size(), 0xFFFF));
			Out.push_back(static_cast<std::uint8_t>(Len & 0xFF));
			Out.push_back(static_cast<std::uint8_t>(Len >> 8));
			Out.insert(Out.end(), S.begin(), S.begin() + Len);
		}

		void AppendU32(std::vector<std::uint8_t>& Out, std::uint32_t V)
		{
			for (int i = 0; i < 4; ++i) { Out.push_back(static_cast<std::uint8_t>((V >> (8 * i)) & 0xFF)); }
		}
	}

	const char* GetTelemetryChannelName(int Channel)
	{
		return (Channel >= 0 && Channel < NumTelemetryChannels) ? ChannelNames[Channel] : "";
	}

	const char* GetTelemetryChannelUnit(int Channel)
	{
		return (Channel >= 0 && Channel < NumTelemetryChannels) ? ChannelUnits[Channel] : "";
	}

	void FillTelemetryFrame(const FDSVehicleState& S, FDSTelemetryFrame& Out)
	{
		using E = EDSTel;
		const FDSChassisState& C = S.Chassis;
		const FVec3d Fwd = C.Rotation.Rotate({ 1.0, 0.0, 0.0 });
		const FVec3d Right = C.Rotation.Rotate({ 0.0, 1.0, 0.0 });
		const FVec3d Up = C.Rotation.Rotate({ 0.0, 0.0, 1.0 });
		const FVec3d VBody = C.Rotation.Unrotate(C.LinearVelocity);
		const FVec3d ABody = C.Rotation.Unrotate(S.ChassisAcceleration) * (1.0 / Units::StandardGravity);
		const FVec3d WBody = C.Rotation.Unrotate(C.AngularVelocity);

		Out[E::Time] = F(S.SimTime);
		Out[E::Step] = F(static_cast<double>(S.StepIndex));

		Out[E::PosX] = F(C.Position.X);
		Out[E::PosY] = F(C.Position.Y);
		Out[E::PosZ] = F(C.Position.Z);
		Out[E::VelX] = F(C.LinearVelocity.X);
		Out[E::VelY] = F(C.LinearVelocity.Y);
		Out[E::VelZ] = F(C.LinearVelocity.Z);
		Out[E::Vx] = F(VBody.X);
		Out[E::Vy] = F(VBody.Y);
		Out[E::Vz] = F(VBody.Z);
		Out[E::Speed] = F(Units::MsToKmh(C.LinearVelocity.Length()));
		Out[E::Ax] = F(ABody.X);
		Out[E::Ay] = F(ABody.Y);
		Out[E::Az] = F(ABody.Z);
		// Angles and rates share signs: Pitch + nose up, Roll + right side down, Yaw + turning right.
		// In Unreal's frame a positive rotation about +Y lowers the nose and one about +X lifts the right side.
		Out[E::Yaw] = Deg(std::atan2(Fwd.Y, Fwd.X));
		Out[E::Pitch] = Deg(std::asin(Clamp(Fwd.Z, -1.0, 1.0)));
		Out[E::Roll] = Deg(std::atan2(-Right.Z, Up.Z));
		Out[E::RollRate] = Deg(-WBody.X);
		Out[E::PitchRate] = Deg(-WBody.Y);
		Out[E::YawRate] = Deg(WBody.Z);

		Out[E::Throttle] = F(S.Inputs.Throttle);
		Out[E::Brake] = F(S.Inputs.Brake);
		Out[E::Clutch] = F(S.Inputs.Clutch);
		Out[E::Steer] = F(S.Inputs.Steer);
		Out[E::Handbrake] = F(S.Inputs.Handbrake);
		Out[E::Gear] = F(S.Powertrain.Gearbox.Gear);

		double DriveTorqueSum = 0.0;
		for (int w = 0; w < NumWheels; ++w)
		{
			const FDSWheelState& W = S.Wheels[w];
			Out[TelWheel(E::Omega_FL, w)] = F(W.Omega);
			Out[TelWheel(E::SlipRatio_FL, w)] = F(W.SlipRatio);
			Out[TelWheel(E::SlipAngle_FL, w)] = Deg(W.SlipAngle);
			Out[TelWheel(E::Fz_FL, w)] = F(W.Fz);
			Out[TelWheel(E::Fx_FL, w)] = F(W.Fx);
			Out[TelWheel(E::Fy_FL, w)] = F(W.Fy);
			Out[TelWheel(E::Mz_FL, w)] = F(W.Mz);
			Out[TelWheel(E::PatchDeflX_FL, w)] = F(W.PatchDeflectionX);
			Out[TelWheel(E::PatchDeflY_FL, w)] = F(W.PatchDeflectionY);
			Out[TelWheel(E::SteerAngle_FL, w)] = Deg(W.SteerAngle);
			Out[TelWheel(E::Travel_FL, w)] = F(W.Compression);
			Out[TelWheel(E::DamperVel_FL, w)] = F(W.CompressionVelocity);
			Out[TelWheel(E::TyreDeflection_FL, w)] = F(W.TyreDeflection);
			if (W.TyreThermal.GasMass > 0.0)
			{
				Out[TelWheel(E::TyreTempSurface_FL, w)] = F(W.TyreThermal.Surface - CelsiusZero);
				Out[TelWheel(E::TyreTempCarcass_FL, w)] = F(W.TyreThermal.Carcass - CelsiusZero);
				Out[TelWheel(E::TyreTempGas_FL, w)] = F(W.TyreThermal.Gas - CelsiusZero);
			}
			Out[TelWheel(E::TyrePressure_FL, w)] = F(W.TyrePressure * 1e-3);
			Out[TelWheel(E::TyreGrip_FL, w)] = F(W.TyreGrip);
			Out[TelWheel(E::TreadDepth_FL, w)] = F(W.TreadDepth * 1e3);
			Out[TelWheel(E::Surface_FL, w)] = F(W.SurfaceId);
			Out[TelWheel(E::Wetness_FL, w)] = F(W.Wetness);
			Out[TelWheel(E::WaterDepth_FL, w)] = F(W.WaterDepth * 1e3);
			Out[TelWheel(E::SurfaceGrip_FL, w)] = F(W.SurfaceGrip);
			Out[TelWheel(E::RoadShare_FL, w)] = F(W.RoadShare);
			Out[TelWheel(E::SlipPower_FL, w)] = F(W.SlipPower * 1e-3);
			Out[TelWheel(E::DriveTorque_FL, w)] = F(W.DriveTorque);
			Out[TelWheel(E::BrakeTorque_FL, w)] = F(W.BrakeTorque);
			Out[TelWheel(E::BrakePressure_FL, w)] = F(W.BrakePressure * 1e-5);
			Out[TelWheel(E::DiscTemp_FL, w)] = F(W.DiscTemperature - 273.15);
			Out[TelWheel(E::Contact_FL, w)] = W.bContact ? 1.0f : 0.0f;
			Out[TelWheel(E::Locked_FL, w)] = W.bLocked ? 1.0f : 0.0f;
			DriveTorqueSum += W.DriveTorque;
		}

		// Cars on the placeholder drive have no engine: their total wheel torque is the closest analogue.
		const bool bEngine = S.Powertrain.bHasEngine;
		Out[E::EngineTorque] = F(bEngine ? S.Powertrain.EngineTorque : DriveTorqueSum);
		Out[E::ThrottlePos] = F(bEngine ? S.Powertrain.Pedal : S.Inputs.Throttle);
		Out[E::EngineRpm] = F(S.Powertrain.Engine.Omega * 60.0 / (2.0 * 3.14159265358979323846));
		Out[E::Boost] = F(S.Powertrain.Turbo.Boost);
		// The clutch carrying the drive: the locked one, else the one slipping hardest.
		{
			const FDSPowertrainState& PT = S.Powertrain;
			const int K = PT.Gearbox.Locked >= 0 ? PT.Gearbox.Locked : (std::abs(PT.ClutchTorque[0]) >= std::abs(PT.ClutchTorque[1]) ? 0 : 1);
			Out[E::ClutchSlip] = F(PT.Gearbox.Locked >= 0 ? 0.0 : PT.ClutchSlip[K]);
		}
		// The torque difference each differential's lock adds: the rear one's, + towards the right wheel, then the
		// front one's and the centre one's (+ towards the rear axle).
		Out[E::DiffLockTorque] = F(S.DiffLockTorque[DiffRear]);
		Out[E::DiffLockTorqueFront] = F(S.DiffLockTorque[DiffFront]);
		Out[E::DiffLockTorqueCentre] = F(S.DiffLockTorque[DiffCentre]);
		// The gearbox's output after the final drive: against the driven wheels' speeds it shows the half-shafts winding up.
		Out[E::DrivelineSpeed] = F(S.Driveline.Omega);

		Out[E::AeroDrag] = F(S.AeroForce.Length());
		Out[E::AeroLiftFront] = F(S.AeroLift[0]);
		Out[E::AeroLiftRear] = F(S.AeroLift[1]);
		Out[E::SpoilerStage] = F(S.SpoilerStage);
		Out[E::FuelMass] = F(S.FuelMassKg);
		Out[E::FuelRate] = F(S.FuelFlow * 1e3);
		Out[E::AbsActive] = S.ABS.bActive ? 1.0f : 0.0f;
		Out[E::TcsActive] = S.TCS.bActive ? 1.0f : 0.0f;
		Out[E::RefSpeed] = F(Units::MsToKmh(S.Estimate.RefSpeed));
		Out[E::MuEstimate] = F(S.Estimate.Mu);
		for (int w = 0; w < NumWheels; ++w) { Out[TelWheel(E::SlipEstimate_FL, w)] = F(S.Estimate.Slip[w]); }
	}

	FDSTelemetryRing::FDSTelemetryRing(std::size_t Capacity)
		: Slots(Capacity > 0 ? Capacity : 1)
	{
	}

	void FDSTelemetryRing::Start(std::int64_t NumSteps)
	{
		std::lock_guard<std::mutex> Lock(ControlMutex);
		StepsRemaining = NumSteps;
	}

	void FDSTelemetryRing::Stop()
	{
		std::lock_guard<std::mutex> Lock(ControlMutex);
		StepsRemaining = 0;
	}

	bool FDSTelemetryRing::IsIdle() const
	{
		std::lock_guard<std::mutex> Lock(ControlMutex);
		return StepsRemaining == 0 && !bInFlight;
	}

	std::size_t FDSTelemetryRing::Drain(std::vector<FDSTelemetryFrame>& Out)
	{
		const std::uint64_t H = Head.load(std::memory_order_acquire);
		std::uint64_t T = Tail.load(std::memory_order_relaxed);
		const std::size_t N = static_cast<std::size_t>(H - T);
		Out.reserve(Out.size() + N);
		for (; T != H; ++T)
		{
			Out.push_back(Slots[T % Slots.size()]);
		}
		Tail.store(T, std::memory_order_release);
		return N;
	}

	void FDSTelemetryRing::RecordStep(const FDSVehicleState& State)
	{
		{
			std::lock_guard<std::mutex> Lock(ControlMutex);
			if (StepsRemaining == 0) { return; }
			if (StepsRemaining > 0) { --StepsRemaining; }
			bInFlight = true;
		}

		const std::uint64_t H = Head.load(std::memory_order_relaxed);
		if (H - Tail.load(std::memory_order_acquire) < Slots.size())
		{
			FillTelemetryFrame(State, Slots[H % Slots.size()]);
			Head.store(H + 1, std::memory_order_release);
		}
		else
		{
			Dropped.fetch_add(1, std::memory_order_relaxed);
		}

		std::lock_guard<std::mutex> Lock(ControlMutex);
		bInFlight = false;
	}

	std::vector<std::uint8_t> MakeTelemetryHeader(const std::string& Tag, float RateHz)
	{
		std::vector<std::uint8_t> Out = { 'D', 'S', 'T', 'L' };
		AppendU32(Out, TelemetryFileVersion);
		const std::size_t SizeOffset = Out.size();
		AppendU32(Out, 0); // header bytes, patched below
		AppendU32(Out, static_cast<std::uint32_t>(NumTelemetryChannels));
		std::uint32_t RateBits;
		std::memcpy(&RateBits, &RateHz, sizeof(RateBits));
		AppendU32(Out, RateBits);
		AppendU16String(Out, Tag);
		for (int c = 0; c < NumTelemetryChannels; ++c)
		{
			AppendU16String(Out, ChannelNames[c]);
			AppendU16String(Out, ChannelUnits[c]);
		}
		const std::uint32_t Size = static_cast<std::uint32_t>(Out.size());
		for (int i = 0; i < 4; ++i) { Out[SizeOffset + i] = static_cast<std::uint8_t>((Size >> (8 * i)) & 0xFF); }
		return Out;
	}
}
