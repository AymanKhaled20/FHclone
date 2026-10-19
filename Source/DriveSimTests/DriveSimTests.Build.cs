using UnrealBuildTool;

// Automation tests. Filters: DriveSim.Unit.* (pure math, no world), DriveSim.Smoke.* (worlds and maps).
public class DriveSimTests : ModuleRules
{
	public DriveSimTests(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "DriveSimPhysics", "DriveSim", "Json" });
	}
}
