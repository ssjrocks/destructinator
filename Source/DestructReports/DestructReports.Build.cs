// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Crash and problem reports, through the shared app-reports client (Private/appreports.*, copied unchanged
// from github.com/ssjrocks/app-reports by its tools/add-to-cpp-app.sh). Its own module because that code uses
// C++ exceptions, which the rest of the game is built without. (Not RTTI: it only reads a type_info pointer from
// the C++ runtime, and with RTTI on, subclassing engine classes needs typeinfo the engine doesn't export.)
//
// The report server's URL is not in the repository: a release build gets it from the environment
// (DESTRUCT_APPREPORTS_URL, set by tools/package.sh from app-reports' config.local). Any other build has no
// URL, and then the reporter does nothing at all.
using System;
using UnrealBuildTool;

public class DestructReports : ModuleRules
{
	public DestructReports(ReadOnlyTargetRules Target) : base(Target)
	{
		// appreports.cpp is plain C++: no Unreal precompiled header forced into it.
		PCHUsage = PCHUsageMode.NoPCHs;
		bUseUnity = false;
		bEnableExceptions = true;
		PublicDependencyModuleNames.AddRange(new string[] { "Core" });
		PrivateDependencyModuleNames.AddRange(new string[] { "CoreUObject" });
		AddEngineThirdPartyPrivateStaticDependencies(Target, "libcurl", "zlib");

		string Url = Environment.GetEnvironmentVariable("DESTRUCT_APPREPORTS_URL");
		if (!string.IsNullOrEmpty(Url))
		{
			if (!Url.StartsWith("https://") || Url.IndexOfAny(new char[] { '"', '\\', ' ', '\n' }) >= 0)
				throw new BuildException("DESTRUCT_APPREPORTS_URL must be a plain https:// URL");
			PrivateDefinitions.Add("APPREPORTS_URL=\"" + Url + "\"");
		}
	}
}
