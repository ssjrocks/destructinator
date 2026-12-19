// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The simulation core: plain C++ (no UObjects), shared with the standalone CMake build in core/.
using UnrealBuildTool;

public class DestructCore : ModuleRules
{
	public DestructCore(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.NoPCHs;
		// Files keep file-local helpers with the same names; unity builds would merge them.
		bUseUnity = false;
		CppStandard = CppStandardVersion.Cpp20;
		// Eigen ships with the engine (header-only, MPL2). Our public headers include it, and its module
		// defines settings every user must share (its allocations go through Unreal's allocator), so it
		// is a public dependency.
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "Eigen" });
		PublicDefinitions.Add("DC_UNREAL=1");
		// Jolt Physics, compiled as part of this module (Private/ThirdParty/JoltPhysics/README.md). Its types
		// stay inside: the game uses Public/Physics/DebrisWorld.h.
		PrivateIncludePaths.Add(System.IO.Path.Combine(ModuleDirectory, "Private", "ThirdParty", "JoltPhysics"));
	}
}
