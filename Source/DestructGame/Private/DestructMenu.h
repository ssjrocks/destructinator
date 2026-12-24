// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The menus, one Slate widget that rebuilds itself for each screen: main, map picker, settings, credits, pause and
// spawn. ADestructHUD opens and closes them; what their buttons do is in ADestructGameMode (playing a map, going back
// to the menu) and UDestructUserSettings. docs/ui.md has the screens and the flow between them.
#pragma once

#include "CoreMinimal.h"
#include "DestructHUD.h"
#include "DestructUIStyle.h"
#include "Widgets/SCompoundWidget.h"

struct FDestructSettingInfo;

class SDestructMenu : public SCompoundWidget {
public:
    SLATE_BEGIN_ARGS(SDestructMenu) {}
    SLATE_ARGUMENT(TWeakObjectPtr<ADestructHUD>, Hud)
    SLATE_END_ARGS()

    void Construct(const FArguments& InArgs);

    void SetScreen(EDestructScreen Screen);  // builds it (None hides the menu)
    void Refresh();                          // builds the open screen again, keeping the focused button
    FReply HandleKey(const FKey& Key);       // Esc (and B on the spawn menu) goes back; the rest is Slate's

    // A button by its label (case ignored): Press runs what its click runs, FindButton gives it for a real click.
    bool Press(const FString& Label, FString& Why);
    TSharedPtr<SWidget> FindButton(const FString& Label, FString& Why) const;
    const TArray<FString>& Lines() const { return TextLines; }  // the screen's text, buttons as [Label]
    TSharedRef<SWidget> FocusTarget();

    virtual bool SupportsKeyboardFocus() const override { return true; }
    virtual FReply OnKeyDown(const FGeometry& Geometry, const FKeyEvent& Event) override;

private:
    struct FEntry {
        FString Label;
        TFunction<void()> Run;
        bool bEnabled = true;
        TSharedPtr<SWidget> Widget;
    };

    TSharedRef<SWidget> Build();
    TSharedRef<SWidget> BuildMain();
    TSharedRef<SWidget> BuildMaps();
    TSharedRef<SWidget> BuildSettings();
    TSharedRef<SWidget> BuildCredits();
    TSharedRef<SWidget> BuildPause();
    TSharedRef<SWidget> BuildSpawn();
    TSharedRef<SWidget> BuildKeys();
    void AddKeyRows(TSharedRef<class SScrollBox> Rows);  // the key list (KeyRows), as Settings' Keys tab and F1 show it

    // A centred panel over a dimmed screen: title, body (fills), footer. Height 0: as tall as its content.
    TSharedRef<SWidget> Panel(float Width, float Height, const FString& Title, TSharedRef<SWidget> Body,
                              TSharedRef<SWidget> Footer);
    TSharedRef<SWidget> Text(const FString& S, int32 Size, const ANSICHAR* Weight = "Regular",
                             const FLinearColor& Colour = DestructUI::TextColour, bool bWrap = false);
    // A button: Label is what Press finds and what it shows unless Shown is given; bListed: in Lines().
    TSharedRef<SWidget> Button(const FString& Label, TFunction<void()> Run, DestructUI::EButton Style, bool bEnabled = true,
                               const FString& Shown = FString(), bool bListed = true);
    TSharedRef<SWidget> Card(const FString& Title, const FString& Detail, TFunction<void()> Run, bool bEnabled = true);
    TSharedRef<SWidget> SettingRow(const FDestructSettingInfo& Info);
    TSharedRef<SWidget> BackRow(const FString& Note = FString(), const FString& BackLabel = TEXT("Back"));

    void Go(EDestructScreen Screen);
    void Back();
    class ADestructGameMode* GameMode() const;
    UWorld* World() const;

    TWeakObjectPtr<ADestructHUD> Hud;
    EDestructScreen Screen = EDestructScreen::None;
    FString SettingsTab = TEXT("Graphics");
    FString SpawnTab = TEXT("Props");
    bool bDragging = false;  // a slider held: its setting is saved when it's let go
    TArray<FEntry> Entries;
    TArray<FString> TextLines;
};
