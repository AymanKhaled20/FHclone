using UnrealBuildTool;

public class DriveSim : ModuleRules
{
	public DriveSim(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "InputCore", "EnhancedInput", "DriveSimPhysics" });
		PrivateDependencyModuleNames.AddRange(new[] { "Json" });
	}
}
