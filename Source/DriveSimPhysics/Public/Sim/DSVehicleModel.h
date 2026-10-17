#pragma once

// The vehicle simulation: owns params and state, and turns inputs plus the chassis state into
// forces on the chassis. Chaos integrates the chassis rigid body; this class never does.
// Fixed step order: Docs/Physics/00-architecture.md. Pure C++.

#include "Sim/DSContact.h"
#include "Sim/DSForceAccumulator.h"
#include "Sim/DSVehicleInputs.h"
#include "Sim/DSVehicleParams.h"
#include "Sim/DSVehicleState.h"
#include "Sim/Tyre/DSContactModel.h"

namespace DS
{
	class DRIVESIMPHYSICS_API FDSVehicleModel
	{
	public:
		static constexpr int NumSubsteps = 4;

		explicit FDSVehicleModel(const FDSVehicleParams& InParams = FDSVehicleParams::MakeBoxCar());

		void Reset();

		// Step 1: the glue copies the chassis state in from the physics engine before every Step.
		void SetChassisState(const FDSChassisState& Chassis) { State.Chassis = Chassis; }

		// Advances everything but the chassis by Dt and writes the chassis forces into Out (cleared first).
		void Step(FSeconds Dt, const FDSVehicleInputs& Inputs, const IDSContactProvider& Contact, FDSForceAccumulator& Out);

		const FDSVehicleParams& GetParams() const { return Params; }
		const FDSVehicleState& GetState() const { return State; }

	private:
		FDSVehicleParams Params;
		FDSVehicleState State;
		FVec3d PrevVelocity;
		bool bHasPrevVelocity = false;
		FDSContactModel ContactModels[NumWheels];
		double PrevRoadInput[NumWheels] = {};
		bool bHasRoadInput[NumWheels] = {};
	};
}
