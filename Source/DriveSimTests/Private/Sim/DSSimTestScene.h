#pragma once

// Shared scene setup for physics specs: a flat 4 km ground slab and the Phase 2 box-car.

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
	inline double FullExtensionHeight(const DS::FDSVehicleParams& P)
	{
		double Lowest = 0.0;
		for (const DS::FDSWheelParams& W : P.Wheels)
		{
			Lowest = FMath::Min(Lowest, W.Hardpoint.Z - P.Suspension.RestLength - W.Radius);
		}
		return -Lowest;
	}

	inline void SpawnGround(UWorld* World)
	{
		AStaticMeshActor* Ground = World->SpawnActor<AStaticMeshActor>(FVector(0.0, 0.0, -50.0), FRotator::ZeroRotator);
		UStaticMeshComponent* Mesh = Ground->GetStaticMeshComponent();
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube")));
		Mesh->SetWorldScale3D(FVector(4000.0, 4000.0, 1.0)); // 4 km square, top face at z = 0
		Mesh->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
	}

	inline ADSVehiclePawn* SpawnCar(UWorld* World, double DropHeight)
	{
		const double Z = FullExtensionHeight(DS::FDSVehicleParams::MakeBoxCar()) + DropHeight;
		ADSVehiclePawn* Car = World->SpawnActor<ADSVehiclePawn>(FVector(0.0, 0.0, DS::Units::MToCm(Z)), FRotator::ZeroRotator);
		Car->bKeyboardDriving = false;
		Car->GetSim()->bRecordHistory = true;
		return Car;
	}
}
