using UnrealBuildTool;

public class DriveSimEditorTarget : TargetRules
{
	public DriveSimEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		// The newest MSVC Visual Studio installed, not the older one UE 5.9 lists as tested (see Docs/Toolchain.md).
		WindowsPlatform.CompilerVersion = "Latest";
		ExtraModuleNames.AddRange(new[] { "DriveSimPhysics", "DriveSim", "DriveSimEditor", "DriveSimTests" });
	}
}
