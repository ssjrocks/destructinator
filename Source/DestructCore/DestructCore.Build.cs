// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The simulation core: plain C++ (no UObjects), shared with the standalone CMake build in core/.
using UnrealBuildTool;

public class DestructCore : ModuleRules
{
	public DestructCore(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.NoPCHs;
		CppStandard = CppStandardVersion.Cpp20;
		PublicDependencyModuleNames.AddRange(new string[] { "Core" });
		// Eigen ships with the engine (header-only, MPL2). Our public headers include it.
		AddEngineThirdPartyPrivateStaticDependencies(Target, "Eigen");
		PublicIncludePathModuleNames.Add("Eigen");
		PublicDefinitions.Add("DC_UNREAL=1");
	}
}
