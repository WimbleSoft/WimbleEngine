using UnrealBuildTool;

public class CrowdBenchEditorTarget : TargetRules
{
	public CrowdBenchEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("CrowdBench");
	}
}
