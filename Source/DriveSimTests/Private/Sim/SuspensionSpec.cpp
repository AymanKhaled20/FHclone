#include "Misc/AutomationTest.h"
#include "DSTestHelpers.h"
#include "DSSimTestScene.h"

#include "Components/DSVehicleSimComponent.h"
#include "Sim/Chassis/DSSuspension.h"
#include "Sim/DSVehicleSpec.h"
#include "Vehicle/DSVehiclePawn.h"

#include <cmath>
#include <vector>

// Phase 5.1 on the hero car: ride height, ride frequency and heave damping from its suspension data
// (Data/Vehicles/porsche_911_carrera_992_2.json, estimates). Docs/Physics/12-chassis.md.

namespace
{
	using namespace DS;

	constexpr double G = 9.80665;

	// The car dropped from Height onto flat ground in neutral, for Seconds; its history.
	struct FDrop
	{
		TArray<FDSVehicleState> History;
		FDSVehicleParams Params;
	};

	FDrop Drop(double Height, double Seconds)
	{
		TUniquePtr<DS::Test::FTestWorld> TW = DS::Test::SpawnTestWorld();
		DS::Test::SpawnGround(TW->Get());
		ADSVehiclePawn* Car = DS::Test::SpawnCar(TW->Get(), Height);
		FDSVehicleInputs Neutral;
		Neutral.Gear = 0;
		Car->GetSim()->SetDriverInputs(Neutral);
		TW->TickFixed(Seconds, 1.0 / 60.0);
		return { Car->GetSim()->GetHistory(), Car->GetSim()->GetParams() };
	}
}

BEGIN_DEFINE_SPEC(FDSSuspensionSpec, "DriveSim.Sim.Suspension", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
END_DEFINE_SPEC(FDSSuspensionSpec)

void FDSSuspensionSpec::Define()
{
	It("gives the hero car its own suspension per axle: stiffer at the heavy rear, with bars and unsprung mass", [this]()
	{
		const FDSVehicleParams& P = GetDefault<ADSVehiclePawn>()->GetSim()->GetParams();
		const FDSSuspensionParams& F = P.Suspension[0];
		const FDSSuspensionParams& R = P.Suspension[1];
		const double Share = FrontAxleShare(P);
		const double Kt = P.TyreVertical.Stiffness;
		const double FrontHz = RideFrequency(F, Kt, P.Chassis.Mass * Share * 0.5 - F.UnsprungMass);
		const double RearHz = RideFrequency(R, Kt, P.Chassis.Mass * (1.0 - Share) * 0.5 - R.UnsprungMass);
		AddInfo(FString::Printf(TEXT("wheel rates %.0f / %.0f N/m, bars %.0f / %.0f N/m, unsprung %.0f / %.0f kg; ride frequencies %.2f / %.2f Hz (tyre %.0f N/m)"),
			F.SpringRate, R.SpringRate, F.AntiRollRate, R.AntiRollRate, F.UnsprungMass, R.UnsprungMass, FrontHz, RearHz, Kt));
		TestTrue(TEXT("the rear is sprung stiffer than the front"), R.SpringRate > 2.0 * F.SpringRate);
		TestTrue(TEXT("both axles have bars and unsprung mass"), F.AntiRollRate > 0.0 && R.AntiRollRate > 0.0 && F.UnsprungMass > 30.0 && R.UnsprungMass > 30.0);
		TestTrue(TEXT("ride frequencies 1.5-2.0 Hz, rear above front"), FrontHz > 1.5 && RearHz < 2.0 && RearHz > FrontHz);
		TestTrue(TEXT("rebound damps harder than bump, and digressive"), F.ReboundSlow > F.BumpSlow && R.ReboundSlow > R.BumpSlow && R.BumpFast < R.BumpSlow);
	});

	It("sits at the ride height its springs give, within 2 mm, each corner at its sag", [this]()
	{
		const FDrop D = Drop(0.0, 3.0);
		const FDSVehicleState& S = D.History.Last();
		// Body level and still: the origin's height above the ground is the data's static ride height.
		const double Expected = -StaticGroundZ(D.Params);
		const double Height = S.Chassis.Position.Z;
		AddInfo(FString::Printf(TEXT("body origin %.4f m above the ground, the data's static ride height %.4f m; compressions %.4f %.4f %.4f %.4f m"),
			Height, Expected, S.Wheels[FL].Compression, S.Wheels[FR].Compression, S.Wheels[RL].Compression, S.Wheels[RR].Compression));
		TestTrue(*FString::Printf(TEXT("ride height within 2 mm (%+.1f mm)"), (Height - Expected) * 1e3), std::abs(Height - Expected) < 0.002);
		for (int i = 0; i < NumWheels; ++i)
		{
			const FDSSuspensionParams& Su = D.Params.Suspension[i / 2];
			// Each spring carries its tyre's load less the wheel's own weight.
			const double Sag = (S.Wheels[i].Fz - Su.UnsprungMass * G) / Su.SpringRate;
			TestTrue(*FString::Printf(TEXT("wheel %d compressed by its load (%.4f m, %.4f m expected)"), i, S.Wheels[i].Compression, Sag),
				std::abs(S.Wheels[i].Compression - Sag) < 0.001);
		}
	});

	It("bounces at its ride frequency and settles with about 0.3 of critical damping", [this]()
	{
		// A 2 cm drop: small enough that the dampers stay below their knee, where the slow rates set the damping.
		const FDrop D = Drop(0.02, 4.0);
		const TArray<FDSVehicleState>& H = D.History;
		// From the first touchdown: the body's height about where it settles.
		int32 Touch = 0;
		while (Touch < H.Num() && !(H[Touch].Wheels[RL].bContact && H[Touch].Wheels[FL].bContact)) { ++Touch; }
		const double Rest = H.Last().Chassis.Position.Z;
		std::vector<double> Z, T;
		for (int32 i = Touch; i < H.Num(); ++i)
		{
			Z.push_back(H[i].Chassis.Position.Z - Rest);
			T.push_back(H[i].SimTime);
		}
		// Peaks of the swing (either sign), for the period and the log decrement.
		std::vector<double> PeakT, PeakA;
		for (size_t i = 1; i + 1 < Z.size(); ++i)
		{
			if (std::abs(Z[i]) > 1e-4 && std::abs(Z[i]) >= std::abs(Z[i - 1]) && std::abs(Z[i]) > std::abs(Z[i + 1])
				&& (PeakT.empty() || (Z[i] > 0.0) != (PeakA.back() > 0.0)))
			{
				PeakT.push_back(T[i]);
				PeakA.push_back(Z[i]);
			}
		}
		if (!TestTrue(*FString::Printf(TEXT("at least two swings (%d peaks)"), (int32)PeakA.size()), PeakA.size() >= 3)) { return; }
		const double Hz = 1.0 / (2.0 * (PeakT[2] - PeakT[1]));
		// Successive half-cycle peaks fall by exp(-pi zeta / sqrt(1 - zeta^2)).
		const double Delta = std::log(std::abs(PeakA[1] / PeakA[2]));
		const double Zeta = Delta / std::sqrt(UE_DOUBLE_PI * UE_DOUBLE_PI + Delta * Delta);
		const double FrontHz = RideFrequency(D.Params.Suspension[0], D.Params.TyreVertical.Stiffness, D.Params.Chassis.Mass * FrontAxleShare(D.Params) * 0.5 - D.Params.Suspension[0].UnsprungMass);
		const double RearHz = RideFrequency(D.Params.Suspension[1], D.Params.TyreVertical.Stiffness, D.Params.Chassis.Mass * (1.0 - FrontAxleShare(D.Params)) * 0.5 - D.Params.Suspension[1].UnsprungMass);
		AddInfo(FString::Printf(TEXT("heave: %.2f Hz (axles %.2f / %.2f Hz), peaks %+.1f %+.1f %+.1f mm, damping ratio %.2f"),
			Hz, FrontHz, RearHz, PeakA[0] * 1e3, PeakA[1] * 1e3, PeakA[2] * 1e3, Zeta));
		TestTrue(*FString::Printf(TEXT("bounces between the axles' ride frequencies, 10 %% either side (%.2f Hz)"), Hz), Hz > 0.9 * FrontHz && Hz < 1.1 * RearHz);
		TestTrue(*FString::Printf(TEXT("heave damping 0.2-0.5 of critical (%.2f)"), Zeta), Zeta > 0.2 && Zeta < 0.5);
	});
}
