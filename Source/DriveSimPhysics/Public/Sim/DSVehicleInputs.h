#pragma once

// Driver inputs for one physics step. Pure C++.

#include <cstdint>

namespace DS
{
	struct FDSVehicleInputs
	{
		double Throttle = 0.0;   // 0..1
		double Brake = 0.0;      // 0..1
		double Clutch = 0.0;     // 0..1, 1 = pedal fully pressed (H-pattern gearbox)
		double Steer = 0.0;      // -1 (full left) .. 1 (full right)
		double Handbrake = 0.0;  // 0..1
		int Gear = 1;            // PDK selector: 1 drive, 0 neutral, -1 reverse. H-pattern: the lever's gear, -1..8
		bool bPark = false;      // PDK park lock
		int ShiftUps = 0;        // paddle presses so far: a step acts on the presses since the last
		int ShiftDowns = 0;
		std::uint8_t GearboxMode = 0; // EDSGearboxMode: 0 auto, 1 paddles, 2 H-pattern
		// The driver aids' switches (Aids/): ABS on or off; traction control 0 off, 1 on, 2 sport.
		bool bABS = true;
		std::uint8_t TCSMode = 1;

		// Physics step this input was produced for; recorded inputs replay by step index.
		std::int64_t StepIndex = 0;
	};
}
