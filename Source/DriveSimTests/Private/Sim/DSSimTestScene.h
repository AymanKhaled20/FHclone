#pragma once

// Shared scene setup for physics specs: a flat 4 km ground slab and the default vehicle pawn.

#include "DSTestHelpers.h"

#include "Components/DSVehicleSimComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "Sim/DSUnits.h"
#include "Vehicle/DSVehiclePawn.h"

namespace DS::Test
{
	// Rest height of the body origin with the lowest wheel just touching z = 0 at full extension.
	inline double FullExtensionHeight(const DS::FDSVehicleParams& P) { return ADSVehiclePawn::FullExtensionHeight(P); }

	// Flat slab with its top face at z = 0, centred on (CentreX, CentreY) m. Defaults to a 4 km square.
	inline UStaticMeshComponent* SpawnGround(UWorld* World, double CentreX = 0.0, double CentreY = 0.0, double SizeX = 4000.0, double SizeY = 4000.0)
	{
		AStaticMeshActor* Ground = World->SpawnActor<AStaticMeshActor>(FVector(CentreX * 100.0, CentreY * 100.0, -50.0), FRotator::ZeroRotator);
		UStaticMeshComponent* Mesh = Ground->GetStaticMeshComponent();
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube")));
		Mesh->SetWorldScale3D(FVector(SizeX, SizeY, 1.0)); // the engine cube is 1 m across
		Mesh->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
		return Mesh;
	}

	inline ADSVehiclePawn* SpawnCar(UWorld* World, double DropHeight)
	{
		// The pawn's default params: the hero car's reference data, or the box car if its asset is missing.
		const double Z = FullExtensionHeight(GetDefault<ADSVehiclePawn>()->GetSim()->GetParams()) + DropHeight;
		ADSVehiclePawn* Car = World->SpawnActor<ADSVehiclePawn>(FVector(0.0, 0.0, DS::Units::MToCm(Z)), FRotator::ZeroRotator);
		Car->bKeyboardDriving = false;
		Car->GetSim()->bRecordHistory = true;
		return Car;
	}

	// A car in a test world of its own, driven a frame at a time. Lay the ground first, then Spawn().
	struct FTestCar
	{
		static constexpr double FrameDt = 1.0 / 60.0;

		TUniquePtr<FTestWorld> TW = SpawnTestWorld();
		ADSVehiclePawn* Pawn = nullptr;
		UDSVehicleSimComponent* Sim = nullptr;

		void Spawn()
		{
			Pawn = SpawnCar(TW->Get(), 0.0);
			Sim = Pawn->GetSim();
		}

		const DS::FDSVehicleState& State() const { return Sim->GetState(); }
		double Kmh() const { return State().Chassis.LinearVelocity.Length() * 3.6; }

		// Fn() gives each frame's inputs.
		template <typename F>
		void Drive(double Seconds, F&& Fn)
		{
			for (int32 i = 0, N = FMath::CeilToInt32(Seconds / FrameDt); i < N; ++i)
			{
				Sim->SetDriverInputs(Fn());
				TW->Tick(FrameDt);
			}
		}
		void Hold(double Seconds, const DS::FDSVehicleInputs& In) { Drive(Seconds, [&In] { return In; }); }
	};
}
