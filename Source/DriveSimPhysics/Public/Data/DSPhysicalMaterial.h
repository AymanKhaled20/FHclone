#pragma once

#include "CoreMinimal.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "DSPhysicalMaterial.generated.h"

// A physical material that tells the tyre model which road surface it is (Data/Surfaces/surfaces.json) and,
// until the weather system (Phase 16) supplies them per area, how wet it is. Physical materials of any other
// class are the default surface. Written by Tools/Editor/scripts/assign_surfaces.py.
UCLASS(BlueprintType)
class DRIVESIMPHYSICS_API UDSPhysicalMaterial : public UPhysicalMaterial
{
	GENERATED_BODY()

public:
	// Id of an entry in the surface table; an unknown id is the default surface.
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "DriveSim|Surface")
	FName SurfaceId = TEXT("asphalt");

	// 0 dry to 1 soaked, fixed for this material (a permanently wet test patch).
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "DriveSim|Surface", meta = (ClampMin = "0", ClampMax = "1"))
	float Wetness = 0.f;

	// Standing water on top of the surface, m (a puddle or a flooded test strip).
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "DriveSim|Surface", meta = (ClampMin = "0", ClampMax = "0.1", ToolTip = "m"))
	float WaterDepth = 0.f;
};
