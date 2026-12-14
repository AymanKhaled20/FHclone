#pragma once

// The vehicle simulation: owns params and state, and turns inputs plus the chassis state into
// forces on the chassis. Chaos integrates the chassis rigid body; this class never does.
// Fixed step order: Docs/Physics/00-architecture.md. Pure C++.

#include "Sim/Chassis/DSBrakeModulator.h"
#include "Sim/DSContact.h"
#include "Sim/DSForceAccumulator.h"
#include "Sim/DSVehicleInputs.h"
#include "Sim/DSVehicleParams.h"
#include "Sim/DSVehicleState.h"
#include "Sim/Tyre/DSContactModel.h"

namespace DS
{
	// A change to one tyre's state from outside the step: damage (Phase 8), or a warm or worn tyre (tests, save games).
	struct FDSTyreEdit
	{
		int Wheel = 0;
		bool bSetDamage = false;
		FDSTyreDamage Damage;
		bool bSetThermal = false;
		FDSTyreThermalState Thermal;
		FMetres TreadDepth = -1.0; // < 0 keeps it
	};

	// Changes the fuel in the tank: a pump (Phase 20) adds, a play-test or save game sets.
	struct FDSFuelEdit
	{
		double SetLitres = -1.0; // >= 0 sets the level first
		double AddLitres = 0.0;  // then refuels by this much, up to the brim
	};

	// Swaps a differential: a play-test's A/B now, the tuning menu later.
	struct FDSDifferentialEdit
	{
		int Index = DiffRear; // EDifferential
		FDSDifferentialParams Differential;
	};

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

		// Magic Formula tyres only; takes effect from the next Step.
		void ApplyTyreEdit(const FDSTyreEdit& Edit);
		void ApplyFuelEdit(const FDSFuelEdit& Edit);
		void ApplyDifferentialEdit(const FDSDifferentialEdit& Edit)
		{
			if (Edit.Index >= 0 && Edit.Index < NumDifferentials) { Params.Differential[Edit.Index] = Edit.Differential; }
		}
		// Swaps the half-shafts and the output inertia: a play-test's A/B (rigid shafts, less damping). The shafts
		// keep the torque they carry: each is wound to it at the new stiffness.
		void ApplyDrivelineEdit(const FDSDrivelineParams& Driveline);
		const FDSTyreGeometry& GetTyreGeometry(int Wheel) const { return TyreGeometry[Wheel < 2 ? 0 : 1]; }

		// The road surfaces the contact patch's SurfaceId indexes. Not owned: it must outlive every Step that uses it.
		// Without one, every surface is dry reference asphalt.
		void SetSurfaceTable(const FDSSurfaceTable* Table) { Surfaces = Table; }

		// The brake modulator's channels for the next Step (Sim/Chassis/DSBrakeModulator.h): an aid asks with
		// RequestChannel before every Step it wants a channel; each Step clears them.
		FDSBrakeRequests& GetBrakeRequests() { return BrakeRequests; }

	private:
		// Pressure and grip from the thermal state, the wear and the deflection.
		void UpdateTyreDerived(int Wheel);

		const FDSSurface& SurfaceAt(int SurfaceId) const
		{
			static const FDSSurfaceTable None;
			return (Surfaces ? *Surfaces : None).Get(SurfaceId);
		}

		FDSVehicleParams Params;
		FDSTyreGeometry TyreGeometry[2]; // front, rear axle
		FDSVehicleState State;
		FVec3d PrevVelocity;
		FVec3d PrevPosition;
		bool bHasPrevVelocity = false;
		FDSContactModel ContactModels[NumWheels];
		double PrevRoadInput[NumWheels] = {};
		bool bHasRoadInput[NumWheels] = {};
		const FDSSurfaceTable* Surfaces = nullptr;
		FDSBrakeRequests BrakeRequests;
		FMetres SensorRadius[NumWheels] = {}; // the wheel-speed sensors' calibrated rolling radius
	};
}
