#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Data/DSPhysicalMaterial.h"
#include "Data/DSSurfaceLibrary.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

// Phase 3.5 in the world: the wheels find the road surface under them through the physical materials.

namespace
{
	using namespace DS;

	constexpr double FrameDt = 1.0 / 60.0;

	void Settle(DS::Test::FTestWorld& TW, double Seconds)
	{
		for (int32 i = 0, N = FMath::CeilToInt32(Seconds / FrameDt); i < N; ++i) { TW.Tick(FrameDt); }
	}

	UDSPhysicalMaterial* MakeSurface(FName Id, float Wetness, float WaterDepth)
	{
		UDSPhysicalMaterial* M = NewObject<UDSPhysicalMaterial>(GetTransientPackage());
		M->SurfaceId = Id;
		M->Wetness = Wetness;
		M->WaterDepth = WaterDepth;
		return M;
	}
}

BEGIN_DEFINE_SPEC(FDSSurfaceSpec, "DriveSim.Sim.Surfaces",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSSurfaceSpec)

void FDSSurfaceSpec::Define()
{
	It("loads the surface library the importer built", [this]()
	{
		UDSSurfaceLibrary* Lib = UDSSurfaceLibrary::LoadDefault();
		if (!TestNotNull(TEXT("DA_Surfaces exists (Tools/Editor/scripts/import_surfaces.py)"), Lib)) { return; }
		FDSSurfaceTable Table;
		FString Error;
		TestTrue(FString::Printf(TEXT("its JSON parses (%s)"), *Error), Lib->BuildTable(Table, Error));
		TestEqual(TEXT("12 surfaces"), static_cast<int>(Table.Surfaces.size()), 12);
		TestEqual(TEXT("source file"), Lib->SourceFile, FString(TEXT("Data/Surfaces/surfaces.json")));
	});

	It("reads the surface under each wheel from the physical material", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		// Left half gravel, right half a plain material (the default surface); the car straddles the join.
		UStaticMeshComponent* Left = DS::Test::SpawnGround(World, 0.0, -50.0, 200.0, 100.0);
		DS::Test::SpawnGround(World, 0.0, 50.0, 200.0, 100.0);
		Left->SetPhysMaterialOverride(MakeSurface(TEXT("gravel"), 0.4f, 0.002f));
		ADSVehiclePawn* Car = DS::Test::SpawnCar(World, 0.02);
		Settle(*TW, 1.5);

		UDSVehicleSimComponent* Sim = Car->GetSim();
		const FDSSurfaceTable& Table = Sim->GetSurfaceTable();
		TestEqual(TEXT("the car loaded the default library"), static_cast<int>(Table.Surfaces.size()), 12);
		const int Gravel = Table.Find("gravel");
		TestTrue(TEXT("gravel is in the table"), Gravel > 0);
		const FDSVehicleState& S = Sim->GetState();
		// +y is right: the left wheels (FL, RL) stand on y < 0.
		for (int w = 0; w < NumWheels; ++w)
		{
			const bool bLeft = w == 0 || w == 2;
			const int Expected = bLeft ? Gravel : 0;
			TestTrue(FString::Printf(TEXT("wheel %d on the ground"), w), S.Wheels[w].bContact);
			TestEqual(FString::Printf(TEXT("wheel %d surface (%s)"), w, bLeft ? TEXT("gravel") : TEXT("plain: default")),
				S.Wheels[w].SurfaceId, Expected);
		}
		AddInfo(FString::Printf(TEXT("surfaces under FL/FR/RL/RR: %hs / %hs / %hs / %hs"),
			Table.Get(S.Wheels[0].SurfaceId).Id.c_str(), Table.Get(S.Wheels[1].SurfaceId).Id.c_str(),
			Table.Get(S.Wheels[2].SurfaceId).Id.c_str(), Table.Get(S.Wheels[3].SurfaceId).Id.c_str()));
	});

	It("treats an unknown surface id as the default", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		UWorld* World = TW->Get();
		DS::Test::SpawnGround(World)->SetPhysMaterialOverride(MakeSurface(TEXT("lava"), 0.f, 0.f));
		ADSVehiclePawn* Car = DS::Test::SpawnCar(World, 0.02);
		Settle(*TW, 1.0);
		for (const FDSWheelState& W : Car->GetSim()->GetState().Wheels)
		{
			TestEqual(TEXT("unknown id: default surface"), W.SurfaceId, 0);
		}
	});
}
