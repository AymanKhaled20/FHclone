#include "Misc/AutomationTest.h"
#include "Sim/DSUnits.h"
#include "DSTestHelpers.h"
#include "Sim/DSVehicleModel.h"
#include "Sim/Chassis/DSSuspension.h"
#include "Sim/Tyre/DSContactModel.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

using DS::Test::NearlyEqual;
using namespace DS;

namespace
{
	// Analytic ground z = H(x, y); NaN where there is no ground. Queries are vertical (level chassis).
	class FHeightField final : public IDSContactProvider
	{
	public:
		explicit FHeightField(std::function<double(double, double)> InH) : H(std::move(InH)) {}

		FDSRayHit Raycast(const FVec3d& Origin, const FVec3d& Dir, FMetres Length) const override
		{
			// March in 1 mm steps; heights here are piecewise, so the first sample below ground is the hit.
			FDSRayHit Hit;
			for (double T = 0.0; T <= Length; T += 0.001)
			{
				const FVec3d P = Origin + Dir * T;
				const double Z = H(P.X, P.Y);
				if (!std::isnan(Z) && P.Z <= Z)
				{
					Hit.bHit = true;
					Hit.Distance = T;
					Hit.Point = { P.X, P.Y, Z };
					// Normal from the height gradient, one-sided where the field has a kink.
					const double E = 1e-4;
					const double Zx = H(P.X + E, P.Y), Zy = H(P.X, P.Y + E);
					auto Grad = [&](double Z1) { return std::isnan(Z1) || std::abs(Z1 - Z) > 0.01 ? 0.0 : (Z1 - Z) / E; }; // no faces at steps
					const double Gx = Grad(Zx), Gy = Grad(Zy);
					Hit.Normal = FVec3d{ -Gx, -Gy, 1.0 }.Normalized();
					return Hit;
				}
			}
			return Hit;
		}

		FDSRayHit SphereSweep(const FVec3d& Origin, const FVec3d& Dir, FMetres Length, FMetres Radius) const override
		{
			// Highest centre at which the sphere touches the ground within its footprint (1 cm grid).
			double BestCentre = -std::numeric_limits<double>::infinity();
			FVec3d BestPoint;
			for (double X = -Radius; X <= Radius; X += 0.01)
			{
				for (double Y = -Radius; Y <= Radius; Y += 0.01)
				{
					const double D2 = X * X + Y * Y;
					const double Z = H(Origin.X + X, Origin.Y + Y);
					if (D2 > Radius * Radius || std::isnan(Z)) { continue; }
					const double Centre = Z + std::sqrt(Radius * Radius - D2);
					if (Centre > BestCentre) { BestCentre = Centre; BestPoint = { Origin.X + X, Origin.Y + Y, Z }; }
				}
			}
			FDSRayHit Hit;
			const double T = (Origin.Z - BestCentre) / -Dir.Z;
			if (T < 0.0 || T > Length) { return Hit; }
			Hit.bHit = true;
			Hit.Distance = T;
			Hit.Point = BestPoint;
			return Hit;
		}

	private:
		std::function<double(double, double)> H;
	};

	struct FRigTrace
	{
		double PeakFzRate = 0.0;
		double MinFz = std::numeric_limits<double>::infinity();
		double MaxFz = 0.0;
		double MinHubAboveGround = std::numeric_limits<double>::infinity(); // wheel centre height minus the free radius
	};

	// Quarter car: a sprung mass on the box car's suspension (a massless wheel) and the tyre vertical model, rolling along
	// +X over Ground at Speed, at lateral position Y, from X0 to X1 (measured from MeasureFrom on).
	// Starts in equilibrium on flat ground at z = 0. Mirrors FDSVehicleModel's corner solve.
	FRigTrace RunQuarterCar(const IDSContactProvider& Ground, const FDSContactParams& CP, double Speed, double X0, double X1, double MeasureFrom, double Y = 0.0)
	{
		const FDSSuspensionParams S;
		const FDSTyreVerticalParams T;
		const double Mass = 375.0, G = 9.81, R = 0.334, Width = 0.245, Dt = 0.002;
		const double Static = Mass * G;
		double C = Static / S.SpringRate;
		double Z = R - Static / T.Stiffness + S.RestLength - C; // top mount height
		double Vz = 0.0;
		double PrevInput = 0.0;
		bool bHasPrev = false;
		FDSContactModel Model;
		FRigTrace Out;
		double PrevFz = Static;
		int Step = 0;
		for (double X = X0; X < X1; X += Speed * Dt, ++Step)
		{
			const FVec3d Hub = { X, Y, Z - (S.RestLength - C) };
			const FDSContactPatch P = Model.Evaluate(CP, Ground, Hub, { 0.0, 0.0, 1.0 }, { 1.0, 0.0, 0.0 }, R, Width, Step * Dt);
			const double Nz = P.bHasGround ? P.Normal.Z : 1.0;
			const double Input = P.Deflection + C * Nz;
			const double Rate = P.bHasGround && bHasPrev ? (Input - PrevInput) / Dt : 0.0;
			PrevInput = Input;
			bHasPrev = P.bHasGround;
			FDSCornerVerticalInputs In;
			In.Compression = C;
			In.bHasGround = P.bHasGround;
			In.RoadInput = Input;
			In.RoadRate = Rate;
			In.Nz = Nz;
			const FDSCornerVertical V = SolveCornerVertical(S, T, In, Dt);
			const double SpringForce = V.SuspensionForce;
			C = V.Compression;
			Vz += (SpringForce / Mass - G) * Dt;
			Z += Vz * Dt;
			if (X >= MeasureFrom)
			{
				Out.PeakFzRate = std::max(Out.PeakFzRate, std::abs(V.TyreLoad - PrevFz) / Dt);
				Out.MinFz = std::min(Out.MinFz, V.TyreLoad);
				Out.MaxFz = std::max(Out.MaxFz, V.TyreLoad);
				Out.MinHubAboveGround = std::min(Out.MinHubAboveGround, Hub.Z - R);
			}
			PrevFz = V.TyreLoad;
		}
		return Out;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSContactModelTest, "DriveSim.Unit.Tyre.Contact",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSContactModelTest::RunTest(const FString& Parameters)
{
	const FDSContactParams Grid;
	FDSContactParams SingleRay;
	SingleRay.NumLong = 1;
	SingleRay.NumLat = 1;
	SingleRay.bHistory = false;
	SingleRay.MinRayHits = 0; // no sphere fallback: one ray, as before Phase 3
	const double R = 0.334, W = 0.245;
	const FVec3d Up = { 0.0, 0.0, 1.0 }, Fwd = { 1.0, 0.0, 0.0 };

	// Flat ground: every ray hits, the plane is level, the deflection is exact.
	{
		const FDSFlatGround Flat(0.0);
		FDSContactModel M;
		const FDSContactPatch P = M.Evaluate(Grid, Flat, { 2.0, 1.0, R - 0.012 }, Up, Fwd, R, W, 0.0);
		TestEqual(TEXT("flat: 15 rays hit"), P.NumRayHits, 15);
		TestTrue(TEXT("flat: normal up"), NearlyEqual(P.Normal.Z, 1.0, 1e-12));
		TestTrue(TEXT("flat: deflection 12 mm"), NearlyEqual(P.Deflection, 0.012, 1e-9));
		TestTrue(TEXT("flat: patch centre under the wheel"), NearlyEqual(P.Point.X, 2.0, 1e-9) && NearlyEqual(P.Point.Z, 0.0, 1e-9));
		TestFalse(TEXT("flat: no fallback"), P.bSphereFallback);
		const FDSContactPatch Air = M.Evaluate(Grid, Flat, { 2.0, 1.0, R + 0.05 }, Up, Fwd, R, W, 0.002);
		TestTrue(TEXT("flat: lifted off"), Air.bHasGround && !Air.bContact && NearlyEqual(Air.Deflection, -0.05, 1e-9));
	}

	// A uniform slope: the plane follows it whatever the weights.
	{
		const double Grade = 0.2;
		const FHeightField Slope([Grade](double X, double) { return Grade * X; });
		FDSContactModel M;
		const FDSContactPatch P = M.Evaluate(Grid, Slope, { 0.0, 0.0, R }, Up, Fwd, R, W, 0.0);
		const double Expected = 1.0 / std::sqrt(1.0 + Grade * Grade);
		TestTrue(*FString::Printf(TEXT("20%% slope: normal tilts back (%.4f, %.4f)"), P.Normal.X, P.Normal.Z),
			NearlyEqual(P.Normal.Z, Expected, 2e-3) && P.Normal.X < -0.19);
		TestTrue(*FString::Printf(TEXT("20%% slope: deflection is R - distance to plane (%.5f)"), P.Deflection), NearlyEqual(P.Deflection, R - R * Expected, 2e-3));
	}

	// The full car on flat ground carries its weight (the chassis integrated vertically here).
	{
		FDSVehicleModel Car;
		const FDSFlatGround Flat(0.0);
		const FDSVehicleParams& VP = Car.GetParams();
		FDSChassisState Ch;
		Ch.Position = { 0.0, 0.0, 0.82 };
		double Vz = 0.0;
		FDSForceAccumulator Acc;
		for (int i = 0; i < 2000; ++i)
		{
			Ch.CoGPosition = Ch.Position + VP.Chassis.CoGOffset;
			Ch.LinearVelocity = { 0.0, 0.0, Vz };
			Car.SetChassisState(Ch);
			Car.Step(0.002, FDSVehicleInputs(), Flat, Acc);
			Vz += (Acc.NetForce().Z / VP.Chassis.Mass - 9.81) * 0.002;
			Ch.Position.Z += Vz * 0.002;
		}
		double FzSum = 0.0;
		bool bAllHits = true;
		for (const FDSWheelState& Wh : Car.GetState().Wheels) { FzSum += Wh.Fz; bAllHits &= Wh.ContactRayHits == 15; }
		// The model adds the fuel above the chassis mass's reference fill as its own weight at the tank.
		const double Weight = VP.Chassis.Mass * 9.81 + FuelPointMass(VP.Fuel, Car.GetState().Fuel) * DS::Units::StandardGravity;
		TestTrue(*FString::Printf(TEXT("static: sum Fz %.1f N = weight %.1f N"), FzSum, Weight), NearlyEqual(FzSum, Weight, 0.002 * Weight));
		TestTrue(TEXT("static: 15 hits per wheel"), bAllHits);
		const double D = Car.GetState().Wheels[0].TyreDeflection;
		TestTrue(*FString::Printf(TEXT("static: tyre deflection %.1f mm is Fz / kz"), D * 1000.0),
			NearlyEqual(D, Car.GetState().Wheels[0].Fz / VP.TyreVertical.Stiffness, 1e-4));
	}

	// 5 cm step at 30 km/h: the grid with memory envelopes the edge; a single ray hits it head on.
	{
		const FHeightField Step([](double X, double) { return X >= 5.0 ? 0.05 : 0.0; });
		const FRigTrace One = RunQuarterCar(Step, SingleRay, 30.0 / 3.6, 4.0, 6.5, 4.5);
		const FRigTrace Many = RunQuarterCar(Step, Grid, 30.0 / 3.6, 4.0, 6.5, 4.5);
		AddInfo(FString::Printf(TEXT("step: peak Fz rate single ray %.2f MN/s, grid %.2f MN/s; peak Fz %.0f / %.0f N"),
			One.PeakFzRate / 1e6, Many.PeakFzRate / 1e6, One.MaxFz, Many.MaxFz));
		TestTrue(TEXT("step: peak Fz rate at least 5x lower than a single ray"), Many.PeakFzRate * 5.0 <= One.PeakFzRate);
		TestTrue(TEXT("step: lower peak load"), Many.MaxFz < One.MaxFz);
	}

	// A gap narrower than 30 % of the contact patch (~19 cm long here) does not drop the wheel.
	{
		const FHeightField Gap([](double X, double) { return X >= 5.0 && X < 5.05 ? -0.15 : 0.0; });
		const double Static = 375.0 * 9.81;
		for (const double Kmh : { 5.0, 30.0 })
		{
			const FRigTrace T = RunQuarterCar(Gap, Grid, Kmh / 3.6, 4.0, 6.0, 4.5);
			TestTrue(*FString::Printf(TEXT("gap at %.0f km/h: load stays above 80%% (min %.0f N)"), Kmh, T.MinFz), T.MinFz > 0.8 * Static);
			const FRigTrace Flat = RunQuarterCar(FDSFlatGround(0.0), Grid, Kmh / 3.6, 4.0, 6.0, 4.5);
			TestTrue(*FString::Printf(TEXT("gap at %.0f km/h: wheel drops under 5 mm (%.1f mm)"), Kmh, (Flat.MinHubAboveGround - T.MinHubAboveGround) * 1000.0),
				Flat.MinHubAboveGround - T.MinHubAboveGround < 0.005);
		}
	}

	// A 45 degree kerb face under the tread: the plane tilts towards it and the tyre does not sink in.
	{
		const FHeightField Kerb([](double, double Y) { return std::clamp(Y, 0.0, 0.3); });
		FDSContactModel M;
		const FDSContactPatch Half = M.Evaluate(Grid, Kerb, { 0.0, 0.0, R - 0.01 }, Up, Fwd, R, W, 0.0);
		TestTrue(*FString::Printf(TEXT("kerb edge: normal tilts away from the kerb (Y %.3f)"), Half.Normal.Y), Half.Normal.Y < -0.2);
		FDSContactModel M2;
		const FDSContactPatch On = M2.Evaluate(Grid, Kerb, { 0.0, 0.15, 0.15 + R * std::sqrt(2.0) - 0.01 }, Up, Fwd, R, W, 0.0);
		TestTrue(*FString::Printf(TEXT("on the 45 deg face: normal at 45 deg (%.3f, %.3f)"), On.Normal.Y, On.Normal.Z),
			NearlyEqual(On.Normal.Y, -std::sqrt(0.5), 0.02) && NearlyEqual(On.Normal.Z, std::sqrt(0.5), 0.02));
		// Rolling along the kerb with the tread centre on the face (5 cm up it): after the drop-in it settles
		// and stays above the face. The load acts along the 45 degree normal, so it is the weight / cos 45.
		const FRigTrace T = RunQuarterCar(Kerb, Grid, 10.0 / 3.6, 0.0, 12.0, 8.0, 0.05);
		const double OnFace = 375.0 * 9.81 * std::sqrt(2.0);
		TestTrue(*FString::Printf(TEXT("kerb: steady load %.0f..%.0f N (expected %.0f)"), T.MinFz, T.MaxFz, OnFace), T.MinFz > 0.98 * OnFace && T.MaxFz < 1.02 * OnFace);
		TestTrue(*FString::Printf(TEXT("kerb: no tunnelling (centre %.1f mm above the face less the radius)"), (T.MinHubAboveGround - 0.05) * 1000.0),
			T.MinHubAboveGround - 0.05 > -0.03);
	}

	// Too few rays: a 2 cm transverse bar between the rows, no other ground. The sphere sweep finds it.
	{
		const FHeightField Bar([](double X, double) { return std::abs(X - 0.06) < 0.01 ? 0.0 : std::numeric_limits<double>::quiet_NaN(); });
		FDSContactModel M;
		const FDSContactPatch P = M.Evaluate(Grid, Bar, { 0.0, 0.0, R - 0.005 }, Up, Fwd, R, W, 0.0);
		TestTrue(TEXT("bar: no ray hits"), P.NumRayHits == 0);
		TestTrue(*FString::Printf(TEXT("bar: sphere fallback touches it (deflection %.4f)"), P.Deflection), P.bSphereFallback && P.bContact && P.Deflection > 0.0);
		TestTrue(TEXT("bar: normal points from the bar to the wheel"), P.Normal.X < 0.0 && P.Normal.Z > 0.9);
	}

	// Surface tags: the patch reports the surface, wetness and water depth of the hits, on the grid and
	// through the sphere fallback.
	{
		class FTagged final : public IDSContactProvider
		{
		public:
			explicit FTagged(const IDSContactProvider& InInner) : Inner(InInner) {}
			FDSRayHit Raycast(const FVec3d& O, const FVec3d& D, FMetres L) const override { return Tag(Inner.Raycast(O, D, L)); }
			FDSRayHit SphereSweep(const FVec3d& O, const FVec3d& D, FMetres L, FMetres Rad) const override { return Tag(Inner.SphereSweep(O, D, L, Rad)); }
		private:
			static FDSRayHit Tag(FDSRayHit H) { H.SurfaceId = 3; H.Wetness = 0.8; H.WaterDepth = 0.003; return H; }
			const IDSContactProvider& Inner;
		};
		const FDSFlatGround Flat(0.0);
		const FTagged Wet(Flat);
		FDSContactModel M;
		const FDSContactPatch P = M.Evaluate(Grid, Wet, { 0.0, 0.0, R - 0.01 }, Up, Fwd, R, W, 0.0);
		TestTrue(TEXT("tags: grid patch carries the surface"), P.SurfaceId == 3 && P.Wetness == 0.8 && P.WaterDepth == 0.003);
		const FHeightField Bar([](double X, double) { return std::abs(X - 0.06) < 0.01 ? 0.0 : std::numeric_limits<double>::quiet_NaN(); });
		const FTagged WetBar(Bar);
		FDSContactModel M2;
		const FDSContactPatch B = M2.Evaluate(Grid, WetBar, { 0.0, 0.0, R - 0.005 }, Up, Fwd, R, W, 0.0);
		TestTrue(TEXT("tags: sphere fallback carries the surface"), B.bSphereFallback && B.SurfaceId == 3 && B.Wetness == 0.8 && B.WaterDepth == 0.003);
		FDSContactModel M3;
		const FDSContactPatch D = M3.Evaluate(Grid, Flat, { 0.0, 0.0, R - 0.01 }, Up, Fwd, R, W, 0.0);
		TestTrue(TEXT("tags: untagged ground is the dry default"), D.SurfaceId == 0 && D.Wetness == 0.0 && D.WaterDepth == 0.0);
	}

	// Memory: driving on, the samples under the tyre accumulate; a teleport clears them.
	{
		const FDSFlatGround Flat(0.0);
		FDSContactModel M;
		for (int i = 0; i < 20; ++i) { M.Evaluate(Grid, Flat, { 0.0167 * i, 0.0, R - 0.01 }, Up, Fwd, R, W, 0.002 * i); }
		TestTrue(TEXT("memory accumulates"), M.NumRemembered() > 100);
		M.Evaluate(Grid, Flat, { 50.0, 0.0, R - 0.01 }, Up, Fwd, R, W, 0.05);
		TestEqual(TEXT("teleport clears memory"), M.NumRemembered(), 15);
	}
	return true;
}
