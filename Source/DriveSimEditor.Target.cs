using UnrealBuildTool;

public class DriveSimEditorTarget : TargetRules
{
	public DriveSimEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.AddRange(new[] { "DriveSimPhysics", "DriveSim", "DriveSimEditor", "DriveSimTests" });
	}
}
