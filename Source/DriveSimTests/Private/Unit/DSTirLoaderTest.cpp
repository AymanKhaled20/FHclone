#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Sim/Tyre/DSTyreParams.h"

using namespace DS;

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDSTirLoaderTest, "DriveSim.Unit.Tyre.TirLoader",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FDSTirLoaderTest::RunTest(const FString& Parameters)
{
	// The MFeval baseline file: values spot-checked against the text.
	FString Text;
	const FString Path = FPaths::ProjectDir() / TEXT("Data/Tyres/MagicFormula61_Paramerters.tir");
	if (!FFileHelper::LoadFileToString(Text, *Path))
	{
		AddError(FString::Printf(TEXT("cannot read %s"), *Path));
		return false;
	}
	const std::string Utf8(TCHAR_TO_UTF8(*Text));
	FDSMagicFormulaParams P;
	const FDSTirParseResult R = ParseTir(Utf8, P);
	TestTrue(FString::Printf(TEXT("baseline parses (%hs)"), R.Error.c_str()), R.bOk);
	// Every member except LMUV, which this MF 6.1 file does not carry.
	TestEqual(TEXT("baseline value count"), R.NumValues, 159);
	TestEqual(TEXT("UNLOADED_RADIUS"), P.UNLOADED_RADIUS, 0.393581);
	TestEqual(TEXT("FNOMIN"), P.FNOMIN, 6752.0);
	TestEqual(TEXT("NOMPRES"), P.NOMPRES, 260000.0);
	TestEqual(TEXT("VXLOW"), P.VXLOW, 1.0);
	TestEqual(TEXT("FZMAX"), P.FZMAX, 18000.0);
	TestEqual(TEXT("ALPMAX"), P.ALPMAX, 0.96);
	TestEqual(TEXT("PCX1"), P.PCX1, 1.457908);
	TestEqual(TEXT("PDY1"), P.PDY1, 1.0184);
	TestEqual(TEXT("PKY4"), P.PKY4, -3.267949);
	TestEqual(TEXT("RVY6"), P.RVY6, -379.9409);
	TestEqual(TEXT("QSY4"), P.QSY4, 4e-05);
	TestEqual(TEXT("SSZ4 (last aligning key)"), P.SSZ4, -0.6646333);

	// Format rules on small inputs.
	{
		FDSMagicFormulaParams Q;
		const FDSTirParseResult Ok = ParseTir(
			"$------ header\n[MODEL]\nFITTYP = 61 $version\nTYRESIDE = 'LEFT'\n[DIMENSION]\r\n"
			"UNLOADED_RADIUS\t= 0.33\t$radius\nWIDTH = 0.245\nNOMPRES = 2.2e5\nFNOMIN = 5000\nUNKNOWN_KEY = 3\n!comment = 4\n", Q);
		TestTrue(TEXT("small file parses"), Ok.bOk);
		TestEqual(TEXT("small file value count"), Ok.NumValues, 4);
		TestEqual(TEXT("tab-separated value"), Q.UNLOADED_RADIUS, 0.33);
		TestEqual(TEXT("exponent value"), Q.NOMPRES, 220000.0);
		TestEqual(TEXT("unset member keeps its default"), Q.PCX1, FDSMagicFormulaParams().PCX1);
	}
	{
		FDSMagicFormulaParams Q;
		const FDSTirParseResult Bad = ParseTir("FITTYP = 52\nUNLOADED_RADIUS = 0.3\nWIDTH = 0.2\nNOMPRES = 2e5\nFNOMIN = 4000\n", Q);
		TestFalse(TEXT("MF 5.2 is rejected"), Bad.bOk);
	}
	{
		FDSMagicFormulaParams Q;
		const FDSTirParseResult Bad = ParseTir("UNLOADED_RADIUS = 0.3x\nWIDTH = 0.2\nNOMPRES = 2e5\nFNOMIN = 4000\n", Q);
		TestFalse(TEXT("malformed number is rejected"), Bad.bOk);
		TestTrue(TEXT("error names the line"), Bad.Error.find("line 1") != std::string::npos);
	}
	{
		FDSMagicFormulaParams Q;
		const FDSTirParseResult Bad = ParseTir("UNLOADED_RADIUS = 0.3\nWIDTH = 0.2\nNOMPRES = 2e5\n", Q);
		TestFalse(TEXT("missing FNOMIN is rejected"), Bad.bOk);
	}
	return true;
}
