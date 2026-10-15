using UnrealBuildTool;

public class DriveSimTarget : TargetRules
{
	public DriveSimTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.AddRange(new[] { "DriveSimPhysics", "DriveSim" });
	}
}
