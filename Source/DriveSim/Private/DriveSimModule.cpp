#include "HAL/IConsoleManager.h"
#include "Misc/App.h"
#include "Modules/ModuleManager.h"

class FDriveSimModule : public FDefaultGameModuleImpl
{
public:
	virtual void StartupModule() override
	{
		// Render at a trickle when the game window is not in focus, so a play-test left open in the
		// background does not load the GPU. t.IdleWhenNotForeground is a cheat CVar: the engine refuses
		// it from ini files (and raises an ensure), so it is set here. It only acts in -game.
		if (FApp::IsGame())
		{
			if (IConsoleVariable* IdleWhenNotForeground = IConsoleManager::Get().FindConsoleVariable(TEXT("t.IdleWhenNotForeground")))
			{
				IdleWhenNotForeground->Set(1, ECVF_SetByCode);
			}
		}
	}
};

IMPLEMENT_PRIMARY_GAME_MODULE(FDriveSimModule, DriveSim, "DriveSim");
