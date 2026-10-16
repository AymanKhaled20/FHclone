#pragma once

// Driver inputs for one physics step. Pure C++.

#include <cstdint>

namespace DS
{
	struct FDSVehicleInputs
	{
		double Throttle = 0.0;   // 0..1
		double Brake = 0.0;      // 0..1
		double Clutch = 0.0;     // 0..1, 1 = pedal fully pressed (unused until Phase 4)
		double Steer = 0.0;      // -1 (full left) .. 1 (full right)
		double Handbrake = 0.0;  // 0..1
		int Gear = 1;            // placeholder drive: 1 forward, 0 neutral, -1 reverse

		// Physics step this input was produced for; recorded inputs replay by step index.
		std::int64_t StepIndex = 0;
	};
}
