using UnrealBuildTool;

public class DriveSimEditor : ModuleRules
{
	public DriveSimEditor(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine" });
		PrivateDependencyModuleNames.AddRange(new[] { "UnrealEd", "DriveSim", "DriveSimPhysics" });
	}
}
