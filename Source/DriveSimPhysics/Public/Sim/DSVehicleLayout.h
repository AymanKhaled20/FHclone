#pragma once

// Wheel and differential indices, shared by the vehicle's data and the subsystems that work on all of them.

namespace DS
{
	inline constexpr int NumWheels = 4;
	enum EWheel : int { FL = 0, FR = 1, RL = 2, RR = 3 };
	// The axle differentials share their axle's index (wheels 2a and 2a + 1); the centre one joins two driven axles.
	enum EDifferential : int { DiffFront = 0, DiffRear = 1, DiffCentre = 2, NumDifferentials = 3 };
}
