// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Crash and problem reports to the developer's report server. Started by the module itself (before the game
// runs) unless this build has no server URL, the command line has -NoAppReports (test runs), or this is the
// editor. What a report contains is listed in README.md.
#pragma once

#include "CoreMinimal.h"

namespace DestructReports {

// The reporter is running: this build has a server and reports weren't switched off.
DESTRUCTREPORTS_API bool IsEnabled();

// "Report a problem": the player's note plus Extra (game state). OnDone runs on the game thread with true once the
// server has it, false if it is queued for the next start.
DESTRUCTREPORTS_API void SendProblemReport(const FString& Note, const TMap<FString, FString>& Extra,
                                           TFunction<void(bool)> OnDone);

// Text added to error and problem reports (called on the reporting thread: keep it thread-safe).
DESTRUCTREPORTS_API void Attach(const FString& Name, TFunction<FString()> Provider);

}  // namespace DestructReports
