#include "DSGameMode.h"
#include "DSPlayerController.h"
#include "UI/DSHUD.h"
#include "Vehicle/DSVehiclePawn.h"

ADSGameMode::ADSGameMode()
{
	PlayerControllerClass = ADSPlayerController::StaticClass();
	DefaultPawnClass = ADSVehiclePawn::StaticClass();
	HUDClass = ADSHUD::StaticClass();
}
