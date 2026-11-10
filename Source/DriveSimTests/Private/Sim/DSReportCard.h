#pragma once

// Report-card rows (Tools/Analysis/report_card.py) from the tests that measure them. A card's rows are written to
// Saved/ReportCards/<card>_rows.json as they come in, so a full test run leaves the whole card behind; a filtered run
// leaves only the rows it measured.

#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonWriter.h"

namespace DS::Test
{
	struct FReportRow
	{
		FString Test;
		double Target = 0.0;
		double Result = 0.0;
		double Tolerance = 0.0; // in the row's unit, or a percentage of the target
		bool bPercent = false;
		FString Unit;
		FString Source;

		double Band() const { return bPercent ? FMath::Abs(Target) * Tolerance / 100.0 : Tolerance; }
		bool Passes() const { return FMath::Abs(Result - Target) <= Band(); }
	};

	// Adds the row to its card (replacing one of the same name) and rewrites the card's file. True if the row passes.
	inline bool ReportRow(FAutomationTestBase& Test, const TCHAR* Card, const FReportRow& Row)
	{
		static TMap<FString, TArray<FReportRow>> Cards;
		TArray<FReportRow>& Rows = Cards.FindOrAdd(Card);
		if (FReportRow* Old = Rows.FindByPredicate([&Row](const FReportRow& R) { return R.Test == Row.Test; })) { *Old = Row; }
		else { Rows.Add(Row); }

		FString Json;
		const TSharedRef<TJsonWriter<>> W = TJsonWriterFactory<>::Create(&Json);
		W->WriteArrayStart();
		for (const FReportRow& R : Rows)
		{
			W->WriteObjectStart();
			W->WriteValue(TEXT("test"), R.Test);
			W->WriteValue(TEXT("target"), R.Target);
			W->WriteValue(TEXT("result"), R.Result);
			W->WriteValue(R.bPercent ? TEXT("tolerance_pct") : TEXT("tolerance"), R.Tolerance);
			W->WriteValue(TEXT("unit"), R.Unit);
			W->WriteValue(TEXT("source"), R.Source);
			W->WriteObjectEnd();
		}
		W->WriteArrayEnd();
		W->Close();
		const FString File = FPaths::ProjectSavedDir() / TEXT("ReportCards") / (FString(Card) + TEXT("_rows.json"));
		if (!FFileHelper::SaveStringToFile(Json, *File, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
		{
			Test.AddError(FString::Printf(TEXT("cannot write %s"), *File));
		}
		Test.AddInfo(FString::Printf(TEXT("report card row: %s: %.4g %s against %.4g %s +-%.3g (%s)"), *Row.Test, Row.Result, *Row.Unit, Row.Target, *Row.Unit,
			Row.Band(), Row.Passes() ? TEXT("pass") : TEXT("FAIL")));
		return Row.Passes();
	}
}
