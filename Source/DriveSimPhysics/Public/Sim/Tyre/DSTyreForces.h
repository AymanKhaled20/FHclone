#pragma once

// Output of a tyre model in the sim's wheel frame (x along the wheel heading, y to its right). Pure C++.

#include "Sim/DSMath.h"

namespace DS
{
	struct FDSTyreForces
	{
		FNewtons Fx = 0.0;
		FNewtons Fy = 0.0;              // to the right
		double DFxDOmega = 0.0;         // N per rad/s, >= 0; 0 when saturated
		double SlipRatio = 0.0;
		FRadians SlipAngle = 0.0;       // atan(Vy / |Vx|): + when the patch slides to the right
		FNewtonMetres Mz = 0.0;         // aligning moment about the contact normal, + turning the wheel to the right
		FNewtonMetres RollingTorque = 0.0; // magnitude opposing the wheel's spin; < 0 means the model has none (caller uses Crr)
	};
}
