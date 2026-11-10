#pragma once

// Physics-rate telemetry: the channel set (DSTelemetryChannels.def), one float frame per physics step,
// a lock-free single-producer/single-consumer ring from the physics thread to the game thread, and
// the .dstl file header. Pure C++. File format: Docs/Physics/02-telemetry.md.

#include "Sim/DSVehicleState.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace DS
{
	enum class EDSTel : int
	{
#define DS_TEL(Name, Unit) Name,
#define DS_TEL_WHEEL(Name, Unit) Name##_FL, Name##_FR, Name##_RL, Name##_RR,
#include "Sim/DSTelemetryChannels.def"
#undef DS_TEL
#undef DS_TEL_WHEEL
		Count
	};

	inline constexpr int NumTelemetryChannels = static_cast<int>(EDSTel::Count);

	// Index of a per-wheel channel: TelWheel(EDSTel::Fz_FL, Wheel).
	inline constexpr EDSTel TelWheel(EDSTel FirstWheelChannel, int Wheel)
	{
		return static_cast<EDSTel>(static_cast<int>(FirstWheelChannel) + Wheel);
	}

	struct DRIVESIMPHYSICS_API FDSTelemetryFrame
	{
		std::array<float, NumTelemetryChannels> Values{};

		float& operator[](EDSTel C) { return Values[static_cast<int>(C)]; }
		float operator[](EDSTel C) const { return Values[static_cast<int>(C)]; }
	};

	DRIVESIMPHYSICS_API const char* GetTelemetryChannelName(int Channel);
	DRIVESIMPHYSICS_API const char* GetTelemetryChannelUnit(int Channel);

	// Converts one published state into a frame. Called on the physics thread every recorded step.
	DRIVESIMPHYSICS_API void FillTelemetryFrame(const FDSVehicleState& State, FDSTelemetryFrame& Out);

	// Physics thread produces, game thread consumes. Frames that do not fit are dropped and counted
	// (the game thread drains every frame, so this only happens across a multi-second hitch).
	// Recording control (how many steps to record) lives here too, so the frame count is exact.
	class DRIVESIMPHYSICS_API FDSTelemetryRing
	{
	public:
		static constexpr std::size_t DefaultCapacity = 4096; // ~8 s at 500 Hz, ~2 MB

		explicit FDSTelemetryRing(std::size_t Capacity = DefaultCapacity);

		// --- Game thread ---------------------------------------------------------------------------
		// Records the next NumSteps physics steps (< 0: until Stop()).
		void Start(std::int64_t NumSteps);
		void Stop();
		// True when no further frames will be produced and the physics thread is not mid-push.
		bool IsIdle() const;
		// Appends every available frame to Out; returns how many.
		std::size_t Drain(std::vector<FDSTelemetryFrame>& Out);
		std::uint64_t GetDroppedFrames() const { return Dropped.load(std::memory_order_relaxed); }

		// --- Physics thread ------------------------------------------------------------------------
		// Records State if a recording is active. Cheap no-op otherwise.
		void RecordStep(const FDSVehicleState& State);

	private:
		std::vector<FDSTelemetryFrame> Slots;
		std::atomic<std::uint64_t> Head{ 0 }; // next slot to write (producer)
		std::atomic<std::uint64_t> Tail{ 0 }; // next slot to read (consumer)
		std::atomic<std::uint64_t> Dropped{ 0 };

		mutable std::mutex ControlMutex; // uncontended: one lock per step while recording
		std::int64_t StepsRemaining = 0;
		bool bInFlight = false;
	};

	// .dstl header bytes: "DSTL", u32 version, u32 header bytes, u32 channels, f32 rate (Hz),
	// then u16-length UTF-8 strings: tag, and name + unit per channel. Little-endian.
	inline constexpr std::uint32_t TelemetryFileVersion = 2;
	DRIVESIMPHYSICS_API std::vector<std::uint8_t> MakeTelemetryHeader(const std::string& Tag, float RateHz);
}
