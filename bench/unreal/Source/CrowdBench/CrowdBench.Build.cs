using System.IO;
using UnrealBuildTool;

public class CrowdBench : ModuleRules
{
	public CrowdBench(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.NoPCHs;
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "MassCore", "MassEntity", "Chaos", "ChaosCore", "PhysicsCore" });

		// The same as wimble_bench: AVX2 and strict floating point. Otherwise the two simulations stop matching bit for bit.
		MinCpuArchX64 = MinimumCpuArchitectureX64.AVX2;
		FPSemantics = FPSemanticsMode.Precise;
		bUseUnity = false;

		// The engine-independent part of the crowd and the file layout of the physics scene, common.ps1 copies them next to
		// us.
		PrivateIncludePaths.Add(Path.Combine(ModuleDirectory, "Shared"));
	}
}
