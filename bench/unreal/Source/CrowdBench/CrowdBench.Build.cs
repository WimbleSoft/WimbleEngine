using System.IO;
using UnrealBuildTool;

public class CrowdBench : ModuleRules
{
	public CrowdBench(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.NoPCHs;
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "MassCore", "MassEntity", "Chaos", "ChaosCore", "PhysicsCore" });

		// wimble_bench ile aynı: AVX2 ve sıkı kayan nokta. Aksi halde iki simülasyon bit bit ayrılır.
		MinCpuArchX64 = MinimumCpuArchitectureX64.AVX2;
		FPSemantics = FPSemanticsMode.Precise;
		bUseUnity = false;

		// Kalabalığın motordan bağımsız kısmı ve fizik sahnesinin dosya düzeni, common.ps1 yanımıza kopyalar.
		PrivateIncludePaths.Add(Path.Combine(ModuleDirectory, "Shared"));
	}
}
