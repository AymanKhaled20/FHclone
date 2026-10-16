#pragma once

// Small double-precision math kit for the simulation. SI units throughout.
// Pure C++: must not include Engine or UObject headers (see Tools/check_header_purity.py).

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace DS
{
	using FMetres = double;
	using FKilograms = double;
	using FSeconds = double;
	using FNewtons = double;
	using FNewtonMetres = double;
	using FRadians = double;
	using FRadPerSec = double;

	struct FVec3d
	{
		double X = 0.0;
		double Y = 0.0;
		double Z = 0.0;

		constexpr FVec3d() = default;
		constexpr FVec3d(double InX, double InY, double InZ) : X(InX), Y(InY), Z(InZ) {}

		constexpr FVec3d operator+(const FVec3d& B) const { return { X + B.X, Y + B.Y, Z + B.Z }; }
		constexpr FVec3d operator-(const FVec3d& B) const { return { X - B.X, Y - B.Y, Z - B.Z }; }
		constexpr FVec3d operator-() const { return { -X, -Y, -Z }; }
		constexpr FVec3d operator*(double S) const { return { X * S, Y * S, Z * S }; }
		constexpr FVec3d operator/(double S) const { return { X / S, Y / S, Z / S }; }
		FVec3d& operator+=(const FVec3d& B) { X += B.X; Y += B.Y; Z += B.Z; return *this; }
		FVec3d& operator-=(const FVec3d& B) { X -= B.X; Y -= B.Y; Z -= B.Z; return *this; }
		FVec3d& operator*=(double S) { X *= S; Y *= S; Z *= S; return *this; }

		double Length() const { return std::sqrt(X * X + Y * Y + Z * Z); }
		constexpr double SquaredLength() const { return X * X + Y * Y + Z * Z; }
		FVec3d Normalized() const
		{
			const double L = Length();
			return L > 1e-12 ? *this / L : FVec3d();
		}
	};

	inline constexpr FVec3d operator*(double S, const FVec3d& V) { return V * S; }
	inline constexpr double Dot(const FVec3d& A, const FVec3d& B) { return A.X * B.X + A.Y * B.Y + A.Z * B.Z; }
	inline constexpr FVec3d Cross(const FVec3d& A, const FVec3d& B)
	{
		return { A.Y * B.Z - A.Z * B.Y, A.Z * B.X - A.X * B.Z, A.X * B.Y - A.Y * B.X };
	}

	// Unit rotation quaternion (X, Y, Z, W), same convention as Unreal's FQuat.
	struct FQuatd
	{
		double X = 0.0;
		double Y = 0.0;
		double Z = 0.0;
		double W = 1.0;

		FVec3d Rotate(const FVec3d& V) const
		{
			const FVec3d Q(X, Y, Z);
			const FVec3d T = 2.0 * Cross(Q, V);
			return V + W * T + Cross(Q, T);
		}
		FVec3d Unrotate(const FVec3d& V) const { return FQuatd{ -X, -Y, -Z, W }.Rotate(V); }

		static FQuatd FromAxisAngle(const FVec3d& Axis, double Angle)
		{
			const double S = std::sin(Angle * 0.5);
			const FVec3d A = Axis.Normalized();
			return { A.X * S, A.Y * S, A.Z * S, std::cos(Angle * 0.5) };
		}
	};

	inline constexpr double Clamp(double V, double Lo, double Hi) { return V < Lo ? Lo : (V > Hi ? Hi : V); }
	inline constexpr double Lerp(double A, double B, double T) { return A + (B - A) * T; }
	inline constexpr double Sign(double V) { return V > 0.0 ? 1.0 : (V < 0.0 ? -1.0 : 0.0); }
	inline constexpr double SmoothStep(double Edge0, double Edge1, double V)
	{
		const double T = Clamp((V - Edge0) / (Edge1 - Edge0), 0.0, 1.0);
		return T * T * (3.0 - 2.0 * T);
	}

	// y(x) by linear interpolation between knots; clamped to the end values outside the range.
	// Knots must be sorted by x, strictly increasing.
	struct FLookupTable1D
	{
		std::vector<double> Xs;
		std::vector<double> Ys;

		double Eval(double X) const
		{
			const std::size_t N = Xs.size();
			if (N == 0) { return 0.0; }
			if (N == 1 || X <= Xs.front()) { return Ys.front(); }
			if (X >= Xs.back()) { return Ys.back(); }
			const std::size_t Hi = static_cast<std::size_t>(std::upper_bound(Xs.begin(), Xs.end(), X) - Xs.begin());
			const std::size_t Lo = Hi - 1;
			return Lerp(Ys[Lo], Ys[Hi], (X - Xs[Lo]) / (Xs[Hi] - Xs[Lo]));
		}
	};

	// z(x, y) by bilinear interpolation on a grid; clamped outside. Zs is row-major: Zs[iy * Xs.size() + ix].
	struct FLookupTable2D
	{
		std::vector<double> Xs;
		std::vector<double> Ys;
		std::vector<double> Zs;

		double Eval(double X, double Y) const
		{
			const std::size_t Nx = Xs.size();
			const std::size_t Ny = Ys.size();
			if (Nx == 0 || Ny == 0 || Zs.size() != Nx * Ny) { return 0.0; }
			std::size_t Ix0 = 0, Ix1 = 0, Iy0 = 0, Iy1 = 0;
			double Tx = 0.0, Ty = 0.0;
			Bracket(Xs, X, Ix0, Ix1, Tx);
			Bracket(Ys, Y, Iy0, Iy1, Ty);
			const double Z0 = Lerp(Zs[Iy0 * Nx + Ix0], Zs[Iy0 * Nx + Ix1], Tx);
			const double Z1 = Lerp(Zs[Iy1 * Nx + Ix0], Zs[Iy1 * Nx + Ix1], Tx);
			return Lerp(Z0, Z1, Ty);
		}

	private:
		static void Bracket(const std::vector<double>& Knots, double V, std::size_t& Lo, std::size_t& Hi, double& T)
		{
			const std::size_t N = Knots.size();
			if (N == 1 || V <= Knots.front()) { Lo = Hi = 0; T = 0.0; return; }
			if (V >= Knots.back()) { Lo = Hi = N - 1; T = 0.0; return; }
			Hi = static_cast<std::size_t>(std::upper_bound(Knots.begin(), Knots.end(), V) - Knots.begin());
			Lo = Hi - 1;
			T = (V - Knots[Lo]) / (Knots[Hi] - Knots[Lo]);
		}
	};
}
