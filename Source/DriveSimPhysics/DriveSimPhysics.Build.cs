using UnrealBuildTool;

// Vehicle simulation. Public/Sim/ is pure C++ math: no Engine or UObject headers
// (enforced by the header-purity test), so it can be unit-tested and run deterministically.
public class DriveSimPhysics : ModuleRules
{
	public DriveSimPhysics(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "PhysicsCore", "Chaos" });
		PrivateDependencyModuleNames.AddRange(new[] { "Json" });
	}
}
