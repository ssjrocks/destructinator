// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// "Report a problem" (F8): the player writes what went wrong, and it goes to the report server with the game's
// state and recent log (DestructReports).
#pragma once

#include "CoreMinimal.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/SCompoundWidget.h"

class SMultiLineEditableTextBox;
class STextBlock;
class SButton;

class SDestructReportDialog : public SCompoundWidget {
public:
    using FState = TMap<FString, FString>;  // (a type with a comma can't go into SLATE_ARGUMENT)

    SLATE_BEGIN_ARGS(SDestructReportDialog) {}
    SLATE_EVENT(FSimpleDelegate, OnClose)
    SLATE_ARGUMENT(FState, GameState)
    SLATE_END_ARGS()

    void Construct(const FArguments& InArgs);
    TSharedPtr<SWidget> FocusTarget() const;

private:
    FReply Send();
    FReply Close();

    FSimpleDelegate OnClose;
    TMap<FString, FString> GameState;
    TSharedPtr<SMultiLineEditableTextBox> Note;
    TSharedPtr<STextBlock> Status;
    TSharedPtr<SButton> SendButton;
    bool bSending = false;
};
