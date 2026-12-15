#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Vehicle/DSVehiclePawn.h"

// The hero car is drawn with its model (Tools/Editor/scripts/import_car_911.py), not the placeholder or the box.

BEGIN_DEFINE_SPEC(FDSCarModelSpec, "DriveSim.Sim.CarModel", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSCarModelSpec)

void FDSCarModelSpec::Define()
{
	It("draws the 911 model with its own wheels, each the size of the sim's tyre", [this]()
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get(), 0.0, 0.0, 40.0, 40.0);
		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), 0.0);
		TW->Tick(1.0 / 60.0);

		const UStaticMesh* BodyMesh = Car->GetBodyMesh()->GetStaticMesh();
		TestTrue(TEXT("body is SM_911_Body"), BodyMesh && BodyMesh->GetName() == TEXT("SM_911_Body"));
		if (!TestTrue(TEXT("model wheels in use"), Car->UsesModelWheels())) { return; }

		const TCHAR* Corner[] = { TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR") };
		for (int32 i = 0; i < DS::NumWheels; ++i)
		{
			const UStaticMeshComponent* Wheel = Car->GetWheelMesh(i);
			TestEqual(*FString::Printf(TEXT("%s mesh"), Corner[i]), Wheel->GetStaticMesh()->GetName(), FString::Printf(TEXT("SM_911_Wheel_%s"), Corner[i]));
			// The drawn tyre's radius: the mesh's half-height times the component's scale.
			const double DrawnCm = Wheel->GetStaticMesh()->GetBounds().BoxExtent.Z * Wheel->GetRelativeScale3D().Z;
			const double SimCm = Car->GetSim()->GetParams().Wheels[i].Radius * 100.0;
			TestNearlyEqual(*FString::Printf(TEXT("%s drawn radius %.1f cm against the sim's %.1f cm"), Corner[i], DrawnCm, SimCm), DrawnCm, SimCm, 0.1);
		}
	});
}
