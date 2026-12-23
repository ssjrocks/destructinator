// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Gameplay: player, tools and weapons, vehicles, UI.
using UnrealBuildTool;

public class DestructGame : ModuleRules
{
	public DestructGame(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		// Files keep file-local helpers with the same names; unity builds would merge them.
		bUseUnity = false;
		PublicDependencyModuleNames.AddRange(new string[] {
			"Core", "CoreUObject", "Engine", "InputCore", "EnhancedInput", "DestructCore"
		});
		PrivateDependencyModuleNames.AddRange(new string[] {
			"DestructReports", "EngineSettings", "HTTP", "Json", "ProceduralMeshComponent", "Slate", "SlateCore",
			// City maps (DestructCity.cpp): polygon triangulation.
			"GeometryCore", "GeometryAlgorithms"
		});
		if (Target.bBuildEditor)
		{
			// dc.MakeKit builds the kit's meshes in the editor (DestructKitBuilder.cpp).
			PrivateDependencyModuleNames.AddRange(new string[] { "AssetRegistry", "MeshDescription", "StaticMeshDescription" });
		}
	}
}
