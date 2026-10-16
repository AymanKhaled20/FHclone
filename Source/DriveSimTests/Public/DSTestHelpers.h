#pragma once

#include "CoreMinimal.h"

class UWorld;

namespace DS::Test
{
	// Absolute and relative tolerance comparisons for physics numbers.
	inline bool NearlyEqual(double A, double B, double AbsTol) { return FMath::Abs(A - B) <= AbsTol; }
	inline bool WithinPercent(double Value, double Target, double Pct) { return FMath::Abs(Value - Target) <= FMath::Abs(Target) * Pct * 0.01; }

	// A throwaway game world for tests. Destroyed when the object goes out of scope.
	class DRIVESIMTESTS_API FTestWorld
	{
	public:
		FTestWorld();
		~FTestWorld();

		UWorld* Get() const { return World; }

		// Ticks the world in fixed steps of Dt seconds for Seconds of game time. Returns the number of ticks.
		int32 TickFixed(double Seconds, double Dt);

		// One world tick of Dt seconds, then pumps game-thread tasks as the engine loop would.
		void Tick(double Dt);

	private:
		UWorld* World = nullptr;
	};

	// Same as FTestWorld but returned on the heap, for specs that keep a world across It() blocks.
	DRIVESIMTESTS_API TUniquePtr<FTestWorld> SpawnTestWorld();
}
