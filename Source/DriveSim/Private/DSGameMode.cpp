#include "DSGameMode.h"
#include "DSPlayerController.h"
#include "Vehicle/DSVehiclePawn.h"

ADSGameMode::ADSGameMode()
{
	PlayerControllerClass = ADSPlayerController::StaticClass();
	DefaultPawnClass = ADSVehiclePawn::StaticClass();
}
