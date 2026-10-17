#pragma once

// Gamepad stick and trigger shaping for the stand-in driver controls (Phase 9 replaces them with Enhanced Input
// and user settings). Pure functions so they can be unit-tested. Docs/Testing.md, "Controls".

#include <algorithm>
#include <cmath>

namespace DS::Pad
{
	struct FPadTuning
	{
		float StickDeadzone = 0.10f;     // inner: no steering below this deflection
		float StickOuter = 0.95f;        // outer: full steering above this (sticks rarely reach 1.0)
		float SteerExponent = 1.6f;      // > 1: finer control near the centre
		float TriggerDeadzone = 0.05f;
		float SpeedForHalfSteer = 45.0f; // m/s at which full stick gives half lock (~160 km/h)
		float MinSteerScale = 0.25f;     // never less than this share of full lock
	};

	// Maps a raw axis in [-1, 1] through the deadzones and the response curve; keeps the sign.
	inline float ShapeStick(float Raw, const FPadTuning& T)
	{
		const float A = std::abs(Raw);
		if (A <= T.StickDeadzone) { return 0.0f; }
		const float N = std::min((A - T.StickDeadzone) / std::max(T.StickOuter - T.StickDeadzone, 1e-3f), 1.0f);
		return std::copysign(std::pow(N, T.SteerExponent), Raw);
	}

	// Maps a raw trigger in [0, 1] through its deadzone, linearly.
	inline float ShapeTrigger(float Raw, const FPadTuning& T)
	{
		if (Raw <= T.TriggerDeadzone) { return 0.0f; }
		return std::min((Raw - T.TriggerDeadzone) / (1.0f - T.TriggerDeadzone), 1.0f);
	}

	// Share of full lock that full stick gives at this speed: 1 at rest, 0.5 at SpeedForHalfSteer, floored.
	// Keeps a stick usable at speed, where a flick to full lock would spin the car.
	inline float SteerSpeedScale(float SpeedMps, const FPadTuning& T)
	{
		const float R = SpeedMps / std::max(T.SpeedForHalfSteer, 1.0f);
		return std::max(1.0f / (1.0f + R * R), T.MinSteerScale);
	}
}
