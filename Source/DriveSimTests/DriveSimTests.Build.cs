using UnrealBuildTool;

// Automation tests. Filters: DriveSim.Unit.* (pure math, no world), DriveSim.Smoke.* (worlds and maps).
public class DriveSimTests : ModuleRules
{
	public DriveSimTests(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		// Each test file keeps its own helpers in an anonymous namespace; unity files would merge them and collide.
		bUseUnity = false;
		PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "DriveSimPhysics", "DriveSim", "Json" });
	}
}
