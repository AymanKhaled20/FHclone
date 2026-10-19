#include "Data/DSSurfaceLibrary.h"

UDSSurfaceLibrary* UDSSurfaceLibrary::LoadDefault()
{
	return LoadObject<UDSSurfaceLibrary>(nullptr, DefaultPath, nullptr, LOAD_NoWarn | LOAD_Quiet);
}

bool UDSSurfaceLibrary::BuildTable(DS::FDSSurfaceTable& Out, FString& Error) const
{
	const DS::FDSSurfaceParseResult R = DS::ParseSurfaces(std::string(TCHAR_TO_UTF8(*SurfacesJson)), Out);
	if (!R.bOk) { Error = UTF8_TO_TCHAR(R.Error.c_str()); }
	return R.bOk;
}
