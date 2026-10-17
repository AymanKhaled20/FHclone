#include "Sim/Tyre/DSContactModel.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace DS
{
	namespace
	{
		constexpr int MaxRays = 64;

		double Det3(double A00, double A01, double A02, double A10, double A11, double A12, double A20, double A21, double A22)
		{
			return A00 * (A11 * A22 - A12 * A21) - A01 * (A10 * A22 - A12 * A20) + A02 * (A10 * A21 - A11 * A20);
		}
	}

	FDSContactPatch FDSContactModel::Evaluate(const FDSContactParams& Params, const IDSContactProvider& Provider, const FVec3d& Hub,
		const FVec3d& Up, const FVec3d& Forward, FMetres Radius, FMetres Width, FSeconds Time)
	{
		FDSContactPatch Out;
		const FVec3d U = Up.Normalized();
		FVec3d F = Forward - U * Dot(Forward, U);
		if (F.SquaredLength() < 1e-12) { F = std::abs(U.X) < 0.9 ? FVec3d{ 1.0, 0.0, 0.0 } : FVec3d{ 0.0, 1.0, 0.0 }; F = F - U * Dot(F, U); }
		F = F.Normalized();
		const FVec3d Rt = Cross(U, F);
		const double HalfW = 0.5 * Width;
		const double R2 = Radius * Radius;

		if (!Params.bHistory || (bHasLastHub && (Hub - LastHub).Length() > Params.MaxStepPerQuery)) { NumStored = 0; }
		LastHub = Hub;
		bHasLastHub = true;

		// Wheel frame: X along the heading, Y to the right, Z up the suspension axis, origin at the wheel centre.
		auto Local = [&](const FVec3d& P)
		{
			const FVec3d D = P - Hub;
			return FVec3d{ Dot(D, F), Dot(D, Rt), Dot(D, U) };
		};

		// 1. The ray grid. Rays start half a radius above the wheel centre and reach a little below the tread.
		const double Lift = 0.5 * Radius;
		const double Reach = Lift + Radius + 0.1;
		const int NL = std::max(Params.NumLong, 1);
		const int NT = std::max(std::min(Params.NumLat, MaxRays / NL), 1);
		FSample New[MaxRays];
		int NumNew = 0;
		for (int k = 0; k < NL; ++k)
		{
			const double X = NL == 1 ? 0.0 : Params.LongSpan * Radius * (2.0 * k / (NL - 1) - 1.0);
			for (int j = 0; j < NT; ++j)
			{
				const double Y = NT == 1 ? 0.0 : Params.LatSpan * HalfW * (2.0 * j / (NT - 1) - 1.0);
				const FDSRayHit H = Provider.Raycast(Hub + U * Lift + F * X + Rt * Y, -U, Reach);
				if (H.bHit) { New[NumNew++] = { H.Point, H.Normal, Time, H.SurfaceId, H.Wetness, H.WaterDepth }; }
			}
		}
		Out.NumRayHits = NumNew;

		// 2. Memory: keep earlier samples that are still under the tyre and not superseded by a new one nearby.
		// The memory is what makes a step rise smoothly: a sample enters at the front row with negative
		// penetration and slides back continuously as the wheel rolls, instead of popping in at a row.
		int Keep = 0;
		const double Merge2 = Params.HistoryMergeDistance * Params.HistoryMergeDistance;
		for (int s = 0; s < NumStored; ++s)
		{
			const FSample& S = Stored[s];
			if (Time - S.Time > Params.HistoryMaxAge) { continue; }
			const FVec3d L = Local(S.Point);
			if (std::abs(L.X) >= Radius || std::abs(L.Y) > HalfW) { continue; }
			bool bSuperseded = false;
			for (int n = 0; n < NumNew && !bSuperseded; ++n)
			{
				const FVec3d D = S.Point - New[n].Point;
				const double DX = Dot(D, F), DY = Dot(D, Rt);
				bSuperseded = DX * DX + DY * DY < Merge2;
			}
			if (!bSuperseded) { Stored[Keep++] = S; }
		}
		NumStored = Keep;
		const int Excess = NumStored + NumNew - MaxSamples;
		if (Excess > 0)
		{
			// Oldest first: compaction keeps the order samples were added in.
			std::memmove(Stored, Stored + Excess, sizeof(FSample) * (NumStored - Excess));
			NumStored -= Excess;
		}
		for (int n = 0; n < NumNew; ++n) { Stored[NumStored++] = New[n]; }

		// 3. Sphere-sweep fallback: too few rays found ground (a narrow rail, a wheel hanging off an edge).
		if (NumNew < Params.MinRayHits)
		{
			const FDSRayHit H = Provider.SphereSweep(Hub + U * Lift, -U, Reach, Radius);
			if (H.bHit)
			{
				const FVec3d ToHub = Hub - H.Point;
				const double Dist = ToHub.Length();
				Out.bSphereFallback = true;
				Out.bHasGround = true;
				Out.Normal = Dist > 1e-9 ? ToHub / Dist : U;
				Out.Deflection = Radius - Dist;
				Out.bContact = Out.Deflection > 0.0;
				Out.Point = H.Point;
				Out.SurfaceId = H.SurfaceId;
				Out.Wetness = H.Wetness;
				Out.WaterDepth = H.WaterDepth;
				Out.NumSamples = 1;
				return Out;
			}
		}

		// 4. Effective road plane z = a + b x + c y: least squares weighted by each sample's penetration
		// into the undeformed tyre, so the part of the road the tyre presses on dominates.
		double Sw = 0, Sx = 0, Sy = 0, Sz = 0, Sxx = 0, Syy = 0, Sxy = 0, Sxz = 0, Syz = 0;
		double SlopeX = 0, SlopeY = 0; // weighted sums of the surface slopes the rays report
		double MaxPen = -std::numeric_limits<double>::infinity();
		int MaxSample = -1;
		int Count = 0;
		const double Rs = std::min(Params.ShoulderRadius, HalfW);
		for (int s = 0; s < NumStored; ++s)
		{
			const FVec3d L = Local(Stored[s].Point);
			if (std::abs(L.X) >= Radius || std::abs(L.Y) > HalfW) { continue; }
			// Tyre surface below the wheel centre at (x, y): the tread circle, rounded at the shoulders.
			const double Over = std::abs(L.Y) - (HalfW - Rs);
			const double Shoulder = Over > 0.0 ? Rs - std::sqrt(std::max(Rs * Rs - Over * Over, 0.0)) : 0.0;
			const double Pen = L.Z + std::sqrt(R2 - L.X * L.X) - Shoulder;
			// Continuous in Pen, so samples entering and leaving the grid far below the tyre change nothing.
			const double W = Pen >= 0.0 ? Params.WeightFloor + Pen : Params.WeightFloor * std::exp(Pen / Params.WeightFalloff);
			Sw += W; Sx += W * L.X; Sy += W * L.Y; Sz += W * L.Z;
			Sxx += W * L.X * L.X; Syy += W * L.Y * L.Y; Sxy += W * L.X * L.Y;
			Sxz += W * L.X * L.Z; Syz += W * L.Y * L.Z;
			const FVec3d& N = Stored[s].Normal;
			const double NUp = std::max(Dot(N, U), 0.2);
			SlopeX -= W * Dot(N, F) / NUp;
			SlopeY -= W * Dot(N, Rt) / NUp;
			if (Pen > MaxPen) { MaxPen = Pen; MaxSample = s; }
			++Count;
		}
		Out.NumSamples = Count;
		if (Count == 0) { return Out; }

		// The slopes are pulled towards the mean slope of the hit surfaces, as if those normals were
		// samples SlopePriorLength apart. Geometry spread wider than that dominates, so a step tilts the
		// plane; with too little spread (one column on a kerb face, one row at a standstill) the hit
		// normals hold it. On a uniform surface both agree and the plane is exact.
		const double Prior = Sw * Params.SlopePriorLength * Params.SlopePriorLength;
		const double B0 = SlopeX / Sw, C0 = SlopeY / Sw;
		const double A11 = Sxx + Prior, A22 = Syy + Prior;
		const double Rx = Sxz + Prior * B0, Ry = Syz + Prior * C0;
		const double Det = Det3(Sw, Sx, Sy, Sx, A11, Sxy, Sy, Sxy, A22);
		double A = Sz / Sw, B = B0, C = C0;
		if (std::abs(Det) > 1e-30)
		{
			A = Det3(Sz, Sx, Sy, Rx, A11, Sxy, Ry, Sxy, A22) / Det;
			B = Det3(Sw, Sz, Sy, Sx, Rx, Sxy, Sy, Ry, A22) / Det;
			C = Det3(Sw, Sx, Sz, Sx, A11, Rx, Sy, Sxy, Ry) / Det;
		}

		const double Nz = 1.0 / std::sqrt(1.0 + B * B + C * C);
		const double PlaneDeflection = Radius + A * Nz; // the plane lies -A*Nz below the wheel centre
		const double PeakDeflection = MaxPen * Nz;      // deepest single sample: nothing sharp tunnels in
		Out.bHasGround = true;
		Out.Normal = (U - F * B - Rt * C).Normalized();
		Out.Deflection = std::max(PlaneDeflection, PeakDeflection);
		Out.bContact = Out.Deflection > 0.0;
		Out.Point = Hub - Out.Normal * (Radius - Out.Deflection);
		if (MaxSample >= 0)
		{
			Out.SurfaceId = Stored[MaxSample].SurfaceId;
			Out.Wetness = Stored[MaxSample].Wetness;
			Out.WaterDepth = Stored[MaxSample].WaterDepth;
		}
		return Out;
	}
}
