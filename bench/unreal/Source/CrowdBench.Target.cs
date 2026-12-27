using UnrealBuildTool;

public class CrowdBenchTarget : TargetRules
{
	public CrowdBenchTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("CrowdBench");
	}
}
