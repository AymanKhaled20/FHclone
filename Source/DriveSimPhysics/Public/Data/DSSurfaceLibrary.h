#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Sim/Tyre/DSSurface.h"
#include "DSSurfaceLibrary.generated.h"

// The road surface table (Sim/Tyre/DSSurface.h) as an asset. Written by Tools/Editor/scripts/import_surfaces.py
// from Data/Surfaces/surfaces.json; do not hand-edit, re-run the importer instead.
UCLASS(BlueprintType)
class DRIVESIMPHYSICS_API UDSSurfaceLibrary : public UDataAsset
{
	GENERATED_BODY()

public:
	// Where the vehicles look when they are not given a library.
	static constexpr const TCHAR* DefaultPath = TEXT("/Game/DriveSim/Surfaces/DA_Surfaces.DA_Surfaces");
	static UDSSurfaceLibrary* LoadDefault();

	// False (and Error set) when the JSON does not parse; Out is then empty.
	bool BuildTable(DS::FDSSurfaceTable& Out, FString& Error) const;

	// Repo-relative path of the JSON this asset was imported from.
	UPROPERTY(EditAnywhere, Category = "Source")
	FString SourceFile;

	UPROPERTY(EditAnywhere, Category = "Surfaces", meta = (MultiLine = true))
	FString SurfacesJson;
};
