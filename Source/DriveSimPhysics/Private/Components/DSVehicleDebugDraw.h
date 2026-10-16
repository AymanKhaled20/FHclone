#pragma once

// In-game physics debug overlays, toggled by console variables:
//   ds.debug.forces 1   per-wheel Fz / Fx+Fy arrows, friction circles, CoG and velocity
//   ds.debug.graph 1    live slip-angle and slip-ratio traces for the viewed vehicle

#include "CoreMinimal.h"
#include "Sim/DSVehicleParams.h"
#include "Sim/DSVehicleState.h"

class APlayerController;
class UCanvas;
class UDSVehicleSimComponent;
class UWorld;

#if ENABLE_DRAW_DEBUG
namespace DS::Debug
{
	bool ForcesEnabled();
	bool GraphEnabled();

	void DrawForces(const UWorld* World, const FDSVehicleParams& Params, const FDSVehicleState& State);

	// Rolling per-frame history drawn on the HUD canvas while the owner is the viewed pawn.
	class FSlipGraph
	{
	public:
		explicit FSlipGraph(const UDSVehicleSimComponent* InOwner);
		~FSlipGraph();

		void AddSample(const FDSVehicleState& State);

	private:
		struct FSample
		{
			double Time = 0.0;
			float SlipAngleDeg[NumWheels] = {};
			float SlipRatio[NumWheels] = {};
		};

		void Draw(UCanvas* Canvas, APlayerController* PC);

		TWeakObjectPtr<const UDSVehicleSimComponent> Owner;
		TArray<FSample> Samples;
		FDelegateHandle DrawHandle;
	};
}
#endif
