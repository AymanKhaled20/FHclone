#pragma once

#include "CoreMinimal.h"
#include "GameFramework/PlayerController.h"
#include "DSPlayerController.generated.h"

// Owns both the vehicle pawn and the on-foot character and swaps possession (Phase 19).
UCLASS()
class DRIVESIM_API ADSPlayerController : public APlayerController
{
	GENERATED_BODY()
};
