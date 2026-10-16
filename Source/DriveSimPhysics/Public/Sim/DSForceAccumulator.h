#pragma once

// Forces produced by one vehicle step, applied to the chassis rigid body at the end of the step.

#include "Sim/DSMath.h"

#include <vector>

namespace DS
{
	struct FDSAppliedForce
	{
		FVec3d Force;      // N, world
		FVec3d WorldPoint; // m
	};

	class FDSForceAccumulator
	{
	public:
		void Reset() { Forces.clear(); Torque = FVec3d(); }
		void AddForceAtPoint(const FVec3d& Force, const FVec3d& WorldPoint) { Forces.push_back({ Force, WorldPoint }); }
		void AddTorque(const FVec3d& InTorque) { Torque += InTorque; }

		// Net force, and net torque about Pivot (normally the chassis CoG).
		FVec3d NetForce() const
		{
			FVec3d Sum;
			for (const FDSAppliedForce& F : Forces) { Sum += F.Force; }
			return Sum;
		}
		FVec3d NetTorque(const FVec3d& Pivot) const
		{
			FVec3d Sum = Torque;
			for (const FDSAppliedForce& F : Forces) { Sum += Cross(F.WorldPoint - Pivot, F.Force); }
			return Sum;
		}

		std::vector<FDSAppliedForce> Forces;
		FVec3d Torque; // N*m, world, pure couple
	};
}
