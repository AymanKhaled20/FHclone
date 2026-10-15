#pragma once

// SI units everywhere in the simulation (m, kg, s, N, rad). Unreal centimetres
// and degrees are converted only at the engine boundary, using these helpers.
// Pure C++: must not include Engine or UObject headers.

namespace DS::Units
{
	inline constexpr double Pi = 3.14159265358979323846;

	inline constexpr double CmToM(double Cm) { return Cm * 0.01; }
	inline constexpr double MToCm(double M) { return M * 100.0; }

	inline constexpr double DegToRad(double Deg) { return Deg * (Pi / 180.0); }
	inline constexpr double RadToDeg(double Rad) { return Rad * (180.0 / Pi); }

	inline constexpr double KmhToMs(double Kmh) { return Kmh / 3.6; }
	inline constexpr double MsToKmh(double Ms) { return Ms * 3.6; }

	inline constexpr double RpmToRadS(double Rpm) { return Rpm * (2.0 * Pi / 60.0); }
	inline constexpr double RadSToRpm(double RadS) { return RadS * (60.0 / (2.0 * Pi)); }

	inline constexpr double StandardGravity = 9.80665; // m/s^2
}
