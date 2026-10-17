#include "Sim/Tyre/DSSurface.h"

#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace DS
{
	namespace
	{
		std::string Utf8(const FString& S) { return std::string(TCHAR_TO_UTF8(*S)); }

		// Reads Key into Out when present; false (and Err set) when present but not a number in [Lo, Hi].
		bool ReadNumber(const FJsonObject& O, const TCHAR* Key, double Lo, double Hi, double& Out, bool& bFound, std::string& Err)
		{
			bFound = false;
			const TSharedPtr<FJsonValue> V = O.TryGetField(Key);
			if (!V.IsValid()) { return true; }
			double D = 0.0;
			if (!V->TryGetNumber(D)) { Err = Utf8(FString::Printf(TEXT("'%s' is not a number"), Key)); return false; }
			if (!(D >= Lo && D <= Hi))
			{
				Err = Utf8(FString::Printf(TEXT("'%s' = %g is outside [%g, %g]"), Key, D, Lo, Hi));
				return false;
			}
			Out = D;
			bFound = true;
			return true;
		}

		// A friction pair: Key sets both directions, KeyX / KeyY override one. One of them must be there.
		bool ReadPair(const FJsonObject& O, const TCHAR* Key, double& X, double& Y, std::string& Err)
		{
			bool bBoth = false, bX = false, bY = false;
			double Both = 0.0;
			if (!ReadNumber(O, Key, 0.0, 2.0, Both, bBoth, Err)) { return false; }
			if (bBoth) { X = Y = Both; }
			if (!ReadNumber(O, *(FString(Key) + TEXT("X")), 0.0, 2.0, X, bX, Err)) { return false; }
			if (!ReadNumber(O, *(FString(Key) + TEXT("Y")), 0.0, 2.0, Y, bY, Err)) { return false; }
			if (!bBoth && !(bX && bY)) { Err = Utf8(FString::Printf(TEXT("missing '%s'"), Key)); return false; }
			return true;
		}

		bool ParseSurface(const FJsonObject& O, FDSSurface& S, std::string& Err)
		{
			FString Id;
			if (!O.TryGetStringField(TEXT("id"), Id) || Id.IsEmpty()) { Err = "missing 'id'"; return false; }
			S.Id = Utf8(Id);
			FString Text;
			S.Name = O.TryGetStringField(TEXT("name"), Text) ? Utf8(Text) : S.Id;
			S.Audio = O.TryGetStringField(TEXT("audio"), Text) ? Utf8(Text) : S.Id;
			S.Particles = O.TryGetStringField(TEXT("particles"), Text) ? Utf8(Text) : std::string("none");

			std::string E;
			bool bFound = false;
			const auto Fail = [&](const std::string& Why) { Err = S.Id + ": " + Why; return false; };
			if (!ReadPair(O, TEXT("mu"), S.MuX, S.MuY, E)) { return Fail(E); }
			if (!ReadPair(O, TEXT("muWet"), S.MuWetX, S.MuWetY, E)) { return Fail(E); }
			if (!ReadNumber(O, TEXT("rollingResistance"), 0.0, 0.5, S.RollingResistance, bFound, E)) { return Fail(E); }
			if (!bFound) { return Fail("missing 'rollingResistance'"); }
			if (!ReadNumber(O, TEXT("sinkage"), 0.0, 1.0, S.Sinkage, bFound, E)) { return Fail(E); }
			if (!ReadNumber(O, TEXT("waterDepthCapacity"), 0.0, 0.1, S.WaterDepthCapacity, bFound, E)) { return Fail(E); }
			const TSharedPtr<FJsonObject>* Rough = nullptr;
			if (O.TryGetObjectField(TEXT("roughness"), Rough))
			{
				if (!ReadNumber(**Rough, TEXT("amplitude"), 0.0, 0.1, S.RoughnessAmplitude, bFound, E)) { return Fail("roughness: " + E); }
				if (!ReadNumber(**Rough, TEXT("wavelength"), 0.01, 100.0, S.RoughnessWavelength, bFound, E)) { return Fail("roughness: " + E); }
			}
			return true;
		}
	}

	FDSSurfaceParseResult ParseSurfaces(const std::string& Json, FDSSurfaceTable& Out)
	{
		FDSSurfaceParseResult R;
		Out.Surfaces.clear();
		TSharedPtr<FJsonObject> Root;
		const FString Text = UTF8_TO_TCHAR(Json.c_str());
		if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root.IsValid())
		{
			R.Error = "not valid JSON";
			return R;
		}
		const TArray<TSharedPtr<FJsonValue>>* List = nullptr;
		if (!Root->TryGetArrayField(TEXT("surfaces"), List) || List->Num() == 0)
		{
			R.Error = "no 'surfaces' list";
			return R;
		}
		FDSSurfaceTable Table;
		for (const TSharedPtr<FJsonValue>& V : *List)
		{
			const TSharedPtr<FJsonObject>* O = nullptr;
			if (!V.IsValid() || !V->TryGetObject(O))
			{
				R.Error = "a surface entry is not an object";
				return R;
			}
			FDSSurface S;
			if (!ParseSurface(**O, S, R.Error)) { return R; }
			if (Table.Find(S.Id) >= 0)
			{
				R.Error = "duplicate id '" + S.Id + "'";
				return R;
			}
			Table.Surfaces.push_back(S);
		}
		Out = std::move(Table);
		R.bOk = true;
		return R;
	}
}
