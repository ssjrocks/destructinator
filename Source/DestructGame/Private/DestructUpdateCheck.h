// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Asks GitHub once at start whether a newer release (pre-releases included) is out. Nothing is downloaded or
// installed: the HUD says so, and F9 opens the release page in the browser.
#pragma once

#include "CoreMinimal.h"

class FDestructUpdateCheck : public TSharedFromThis<FDestructUpdateCheck> {
public:
    void Start(const FString& CurrentVersion);

    // Set on the game thread when a newer release was found.
    FString NewVersion;
    FString PageUrl;

    // -1, 0, 1 for A older, the same, newer than B ("v0.2.1", "0.2.1-pre" and "0.2" all parse).
    static int32 Compare(const FString& A, const FString& B);
};
