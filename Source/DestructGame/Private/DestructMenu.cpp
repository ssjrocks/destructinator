// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructMenu.h"
#include "DestructCity.h"
#include "DestructGameMode.h"
#include "DestructProps.h"
#include "DestructSpawn.h"
#include "DestructUserSettings.h"
#include "Framework/Application/SlateApplication.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SSlider.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SSpacer.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SOverlay.h"
#include "Widgets/Text/STextBlock.h"

using namespace DestructUI;

void SDestructMenu::Construct(const FArguments& InArgs) {
    Hud = InArgs._Hud;
    SetVisibility(EVisibility::Collapsed);
}

ADestructGameMode* SDestructMenu::GameMode() const { return Hud.IsValid() ? Hud->GameMode() : nullptr; }

UWorld* SDestructMenu::World() const { return Hud.IsValid() ? Hud->GetWorld() : nullptr; }

void SDestructMenu::Go(EDestructScreen To) {
    if (ADestructHUD* H = Hud.Get()) H->ShowScreen(To);
}

void SDestructMenu::Back() {
    ADestructHUD* H = Hud.Get();
    if (!H) return;
    switch (Screen) {
        case EDestructScreen::Maps:
        case EDestructScreen::Settings:
        case EDestructScreen::Credits: H->ShowScreen(H->PausedByMenu() ? EDestructScreen::Pause : EDestructScreen::Main); break;
        case EDestructScreen::Pause:
        case EDestructScreen::Spawn: H->ShowScreen(EDestructScreen::None); break;
        case EDestructScreen::Keys: H->ToggleKeys(); break;
        default: break;  // nothing is behind the main menu
    }
}

void SDestructMenu::SetScreen(EDestructScreen To) {
    Screen = To;
    bDragging = false;
    ChildSlot[Build()];
    SetVisibility(To == EDestructScreen::None ? EVisibility::Collapsed : EVisibility::Visible);
}

void SDestructMenu::Refresh() {
    FString Focused;
    for (const FEntry& E : Entries)
        if (E.Widget && E.Widget->HasAnyUserFocusOrFocusedDescendants()) Focused = E.Label;
    ChildSlot[Build()];
    if (!FSlateApplication::IsInitialized() || Screen == EDestructScreen::None) return;
    if (const ADestructGameMode* GM = GameMode(); GM && GM->IsReportOpen()) return;
    TSharedPtr<SWidget> Target = FocusTarget();
    for (const FEntry& E : Entries)
        if (E.Label == Focused && E.bEnabled) Target = E.Widget;
    FSlateApplication::Get().SetAllUserFocus(Target, EFocusCause::SetDirectly);
}

TSharedRef<SWidget> SDestructMenu::FocusTarget() {
    for (const FEntry& E : Entries)
        if (E.bEnabled && E.Widget) return E.Widget.ToSharedRef();
    return AsShared();
}

FReply SDestructMenu::HandleKey(const FKey& Key) {
    if (Key == EKeys::F1) {
        if (ADestructHUD* H = Hud.Get()) H->ToggleKeys();
        return FReply::Handled();
    }
    if (Key == EKeys::Escape || Key == EKeys::Gamepad_FaceButton_Right ||
        (Key == EKeys::B && Screen == EDestructScreen::Spawn)) {
        Back();
        return FReply::Handled();
    }
    return FReply::Unhandled();
}

FReply SDestructMenu::OnKeyDown(const FGeometry& Geometry, const FKeyEvent& Event) {
    const FReply Reply = HandleKey(Event.GetKey());
    return Reply.IsEventHandled() ? Reply : SCompoundWidget::OnKeyDown(Geometry, Event);
}

bool SDestructMenu::Press(const FString& Label, FString& Why) {
    for (const FEntry& E : Entries) {
        if (!E.Label.Equals(Label, ESearchCase::IgnoreCase)) continue;
        if (!E.bEnabled) {
            Why = TEXT("it is greyed out");
            return false;
        }
        const TFunction<void()> Run = E.Run;  // a copy: running it may rebuild the screen and free the entry
        Run();
        return true;
    }
    Why = FString::Printf(TEXT("no such button on the %s screen"), ADestructHUD::ScreenName(Screen));
    return false;
}

TSharedPtr<SWidget> SDestructMenu::FindButton(const FString& Label, FString& Why) const {
    for (const FEntry& E : Entries)
        if (E.Label.Equals(Label, ESearchCase::IgnoreCase)) return E.Widget;
    Why = FString::Printf(TEXT("no such button on the %s screen"), ADestructHUD::ScreenName(Screen));
    return nullptr;
}

// ---- Pieces

TSharedRef<SWidget> SDestructMenu::Text(const FString& S, int32 Size, const ANSICHAR* Weight, const FLinearColor& Colour,
                                        bool bWrap) {
    TArray<FString> Parts;
    S.ParseIntoArrayLines(Parts, false);
    TextLines.Append(Parts);
    return SNew(STextBlock).Text(FText::FromString(S)).Font(Font(Size, Weight)).ColorAndOpacity(Colour).AutoWrapText(bWrap);
}

TSharedRef<SWidget> SDestructMenu::Button(const FString& Label, TFunction<void()> Run, EButton Style, bool bEnabled,
                                          const FString& Shown, bool bListed) {
    const bool bMenu = Style == EButton::Menu;
    TSharedRef<SButton> B =
        SNew(SButton)
            .ButtonStyle(&DestructUI::Button(Style))
            .IsEnabled(bEnabled)
            .HAlign(bMenu ? HAlign_Left : HAlign_Center)
            .VAlign(VAlign_Center)
            .ContentPadding(bMenu ? FMargin(22, 11) : FMargin(14, 6))
            .OnClicked_Lambda([Run] {
                const TFunction<void()> Copy = Run;  // the click may rebuild the screen this button is on
                Copy();
                return FReply::Handled();
            })[SNew(STextBlock)
                   .Text(FText::FromString(Shown.IsEmpty() ? Label : Shown))
                   .Font(Font(bMenu ? 20 : 15, bMenu || Style == EButton::TabOn ? "Bold" : "Regular"))
                   .ColorAndOpacity(bEnabled ? TextColour : DisabledColour)];
    Entries.Add({Label, MoveTemp(Run), bEnabled, B});
    if (bListed) TextLines.Add(FString::Printf(TEXT("[%s]%s"), *Label, bEnabled ? TEXT("") : TEXT(" (greyed out)")));
    return B;
}

TSharedRef<SWidget> SDestructMenu::Card(const FString& Title, const FString& Detail, TFunction<void()> Run, bool bEnabled) {
    TSharedRef<SButton> B = SNew(SButton)
                                .ButtonStyle(&DestructUI::Button(EButton::Card))
                                .IsEnabled(bEnabled)
                                .ContentPadding(FMargin(18, 12))
                                .OnClicked_Lambda([Run] {
                                    const TFunction<void()> Copy = Run;
                                    Copy();
                                    return FReply::Handled();
                                })[SNew(SVerticalBox) +
                                   SVerticalBox::Slot().AutoHeight()[SNew(STextBlock)
                                                                         .Text(FText::FromString(Title))
                                                                         .Font(Font(19, "Bold"))
                                                                         .ColorAndOpacity(bEnabled ? TextColour : DisabledColour)] +
                                   SVerticalBox::Slot().AutoHeight().Padding(0, 4, 0, 0)[SNew(STextBlock)
                                                                                             .Text(FText::FromString(Detail))
                                                                                             .Font(Font(13))
                                                                                             .ColorAndOpacity(DimColour)
                                                                                             .AutoWrapText(true)]];
    Entries.Add({Title, MoveTemp(Run), bEnabled, B});
    TextLines.Add(FString::Printf(TEXT("[%s] %s"), *Title, *Detail));
    return B;
}

TSharedRef<SWidget> SDestructMenu::BackRow(const FString& Note, const FString& BackLabel) {
    return SNew(SHorizontalBox) +
           SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[Note.IsEmpty() ? SNullWidget::NullWidget
                                                                                     : Text(Note, 12, "Regular", DimColour, true)] +
           SHorizontalBox::Slot().AutoWidth().Padding(16, 0, 0, 0)[Button(BackLabel, [this] { Back(); }, EButton::Small)];
}

TSharedRef<SWidget> SDestructMenu::Panel(float Width, float Height, const FString& Title, TSharedRef<SWidget> Body,
                                         TSharedRef<SWidget> Footer) {
    TextLines.Insert(Title, 0);  // the body and footer were made first
    TSharedRef<SWidget> TitleText = SNew(STextBlock).Text(FText::FromString(Title)).Font(Font(30, "Bold")).ColorAndOpacity(TextColour);
    return SNew(SOverlay) + SOverlay::Slot()[SNew(SImage).Image(Brush(EBrush::Dim))] +
           SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Center)
               [SNew(SBox)
                    .WidthOverride(Width)
                    .HeightOverride(Height > 0 ? FOptionalSize(Height) : FOptionalSize())
                        [SNew(SBorder).BorderImage(Brush(EBrush::Panel)).Padding(FMargin(36, 30))
                             [SNew(SVerticalBox) + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 18)[TitleText] +
                              SVerticalBox::Slot().FillHeight(1)[Body] +
                              SVerticalBox::Slot().AutoHeight().Padding(0, 18, 0, 0)[Footer]]]];
}

// ---- Screens

TSharedRef<SWidget> SDestructMenu::Build() {
    Entries.Reset();
    TextLines.Reset();
    switch (Screen) {
        case EDestructScreen::Main: return BuildMain();
        case EDestructScreen::Maps: return BuildMaps();
        case EDestructScreen::Settings: return BuildSettings();
        case EDestructScreen::Credits: return BuildCredits();
        case EDestructScreen::Pause: return BuildPause();
        case EDestructScreen::Spawn: return BuildSpawn();
        case EDestructScreen::Keys: return BuildKeys();
        default: return SNullWidget::NullWidget;
    }
}

TSharedRef<SWidget> SDestructMenu::BuildMain() {
    const TWeakObjectPtr<ADestructGameMode> GM(GameMode());
    TSharedRef<SWidget> Title = Text(TEXT("DESTRUCTINATOR"), 40, "Bold", AccentColour);
    TSharedRef<SWidget> Tagline = Text(TEXT("Buildings that stand, and fall, by their physics."), 16, "Regular", DimColour, true);
    TSharedRef<SVerticalBox> Buttons = SNew(SVerticalBox);
    auto Add = [this, &Buttons](const FString& Label, TFunction<void()> Run) {
        Buttons->AddSlot().AutoHeight().Padding(0, 0, 0, 10)[SNew(SBox).WidthOverride(360)[Button(Label, MoveTemp(Run), EButton::Menu)]];
    };
    Add(TEXT("Play"), [GM] {
        if (GM.IsValid()) GM->Play();
    });
    Add(TEXT("Choose a map"), [this] { Go(EDestructScreen::Maps); });
    Add(TEXT("Settings"), [this] { Go(EDestructScreen::Settings); });
    Add(TEXT("Credits"), [this] { Go(EDestructScreen::Credits); });
    Add(TEXT("Report a problem"), [GM] {
        if (GM.IsValid()) GM->OpenReportDialog();
    });
    Add(TEXT("Quit"), [GM] {
        if (GM.IsValid()) GM->QuitGame();
    });
    const FString Update = GM.IsValid() ? GM->UpdateNotice() : FString();
    TSharedRef<SVerticalBox> Foot = SNew(SVerticalBox);
    if (!Update.IsEmpty()) {
        Foot->AddSlot().AutoHeight().Padding(0, 0, 0, 8)[Text(Update, 14, "Bold", WarnColour, true)];
        Foot->AddSlot().AutoHeight().HAlign(HAlign_Left).Padding(0, 0, 0, 18)[Button(
            TEXT("Open the download page"),
            [GM] {
                if (GM.IsValid()) GM->OpenUpdatePage();
            },
            EButton::Small)];
    }
    Foot->AddSlot().AutoHeight()[Text(
        FString::Printf(TEXT("Version %s. Free software: GPL-3.0 or later."), *ADestructGameMode::Version()), 12, "Regular",
        DimColour)];
    return SNew(SOverlay) +
           SOverlay::Slot().HAlign(HAlign_Left).VAlign(VAlign_Fill)
               [SNew(SBox).WidthOverride(600)[SNew(SBorder).BorderImage(Brush(EBrush::Panel)).Padding(FMargin(56, 0, 40, 36))
                                                  [SNew(SVerticalBox) + SVerticalBox::Slot().FillHeight(0.3f)[SNew(SSpacer)] +
                                                   SVerticalBox::Slot().AutoHeight()[Title] +
                                                   SVerticalBox::Slot().AutoHeight().Padding(0, 6, 0, 40)[Tagline] +
                                                   SVerticalBox::Slot().AutoHeight()[Buttons] +
                                                   SVerticalBox::Slot().FillHeight(0.7f)[SNew(SSpacer)] +
                                                   SVerticalBox::Slot().AutoHeight()[Foot]]]];
}

TSharedRef<SWidget> SDestructMenu::BuildMaps() {
    const TWeakObjectPtr<ADestructGameMode> GM(GameMode());
    TSharedRef<SWidget> Intro = Text(TEXT("The test block is built in code. City maps are made from open map data, credited "
                                          "under Credits, and appear here once they are in the game's maps folder."),
                                     13, "Regular", DimColour, true);
    TSharedRef<SScrollBox> List = SNew(SScrollBox);
    for (const FDestructMapEntry& M : ADestructGameMode::Maps()) {
        const FString Id = M.Id;
        List->AddSlot().Padding(0, 0, 0, 10)[Card(M.Name, M.Detail, [GM, Id] {
            if (GM.IsValid()) GM->PlayMap(Id);
        })];
    }
    TSharedRef<SWidget> Body = SNew(SVerticalBox) + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 16)[Intro] +
                               SVerticalBox::Slot().FillHeight(1)[List];
    return Panel(880, 660, TEXT("Choose a map"), Body, BackRow());
}

TSharedRef<SWidget> SDestructMenu::SettingRow(const FDestructSettingInfo& Info) {
    UDestructUserSettings* S = UDestructUserSettings::Get();
    const FString Key = Info.Key;
    const FString Label = Info.Label.ToString();
    TextLines.Add(FString::Printf(TEXT("%s: %s"), *Label, *S->ValueText(Key).ToString()));
    TSharedRef<SWidget> Control = SNullWidget::NullWidget;
    if (Info.Choices.Num()) {
        auto Step = [this, Key](int32 Dir) {
            UDestructUserSettings* Settings = UDestructUserSettings::Get();
            const FDestructSettingInfo* I = UDestructUserSettings::FindInfo(Key);
            if (!I || I->Choices.IsEmpty()) return;
            const double V = Settings->GetValue(Key);
            int32 Best = 0;
            for (int32 C = 1; C < I->Choices.Num(); ++C)
                if (FMath::Abs(I->Choices[C].Value - V) < FMath::Abs(I->Choices[Best].Value - V)) Best = C;
            const int32 N = I->Choices.Num();
            Settings->SetValue(Key, I->Choices[(Best + Dir + N) % N].Value, World());
            Refresh();
        };
        Control = SNew(SHorizontalBox) +
                  SHorizontalBox::Slot().AutoWidth()[Button(Label + TEXT(" <"), [Step] { Step(-1); }, EButton::Small, true,
                                                            TEXT("<"), false)] +
                  SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
                      [SNew(SBox).WidthOverride(220).HAlign(HAlign_Center)
                           [SNew(STextBlock).Text(S->ValueText(Key)).Font(Font(15, "Bold")).ColorAndOpacity(TextColour)]] +
                  SHorizontalBox::Slot().AutoWidth()[Button(Label + TEXT(" >"), [Step] { Step(1); }, EButton::Small, true,
                                                            TEXT(">"), false)];
    } else {
        Control =
            SNew(SHorizontalBox) +
            SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
                [SNew(SBox).WidthOverride(240)
                     [SNew(SSlider)
                          .MinValue(static_cast<float>(Info.Min))
                          .MaxValue(static_cast<float>(Info.Max))
                          .StepSize(static_cast<float>(Info.Step))
                          .Value_Lambda([Key] { return static_cast<float>(UDestructUserSettings::Get()->GetValue(Key)); })
                          .OnMouseCaptureBegin_Lambda([this] { bDragging = true; })
                          .OnMouseCaptureEnd_Lambda([this] {
                              bDragging = false;
                              UDestructUserSettings::Get()->SaveSettings();
                          })
                          .OnValueChanged_Lambda([this, Key](float V) {
                              UDestructUserSettings::Get()->SetValue(Key, V, World(), !bDragging);
                          })]] +
            SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(14, 0, 0, 0)
                [SNew(SBox).WidthOverride(70)[SNew(STextBlock)
                                                  .Text_Lambda([Key] { return UDestructUserSettings::Get()->ValueText(Key); })
                                                  .Font(Font(15, "Bold"))
                                                  .ColorAndOpacity(TextColour)]];
    }
    return SNew(SBorder).BorderImage(Brush(EBrush::Card)).Padding(FMargin(16, 10))
        [SNew(SHorizontalBox) +
         SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center).Padding(0, 0, 20, 0)
             [SNew(SVerticalBox) +
              SVerticalBox::Slot().AutoHeight()[SNew(STextBlock).Text(Info.Label).Font(Font(16)).ColorAndOpacity(TextColour)] +
              SVerticalBox::Slot().AutoHeight().Padding(0, 3, 0, 0)
                  [SNew(STextBlock).Text(Info.Help).Font(Font(12)).ColorAndOpacity(DimColour).AutoWrapText(true)]] +
         SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[Control]];
}

TSharedRef<SWidget> SDestructMenu::BuildSettings() {
    static const TCHAR* const Tabs[] = {TEXT("Graphics"), TEXT("Display"), TEXT("Controls"), TEXT("Keys"), TEXT("Tools"),
                                        TEXT("Simulation")};
    TSharedRef<SHorizontalBox> TabRow = SNew(SHorizontalBox);
    for (const TCHAR* Tab : Tabs) {
        const FString Name = Tab;
        TabRow->AddSlot().AutoWidth().Padding(0, 0, 8, 0)[Button(
            Name,
            [this, Name] {
                SettingsTab = Name;
                Refresh();
            },
            Name == SettingsTab ? EButton::TabOn : EButton::Tab)];
    }
    TextLines.Add(FString::Printf(TEXT("tab %s"), *SettingsTab));
    TSharedRef<SScrollBox> Rows = SNew(SScrollBox);
    if (SettingsTab == TEXT("Keys")) {
        AddKeyRows(Rows);
    } else {
        for (const FDestructSettingInfo& Info : UDestructUserSettings::Infos())
            if (Info.Section == SettingsTab) Rows->AddSlot().Padding(0, 0, 0, 6)[SettingRow(Info)];
    }
    const FString Saved = UDestructUserSettings::UsesSavedSettings()
                              ? FString(TEXT("Changes take effect at once and are saved."))
                              : FString(TEXT("A scripted run: changes take effect but aren't saved."));
    TSharedRef<SWidget> Footer =
        SNew(SHorizontalBox) +
        SHorizontalBox::Slot().AutoWidth()[Button(
            TEXT("Reset to defaults"),
            [this] {
                UDestructUserSettings::Get()->ResetAll(World());
                if (ADestructHUD* H = Hud.Get()) H->Notice(TEXT("Settings back to their defaults"));
                Refresh();
            },
            EButton::Small)] +
        SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center).Padding(16, 0)[Text(Saved, 12, "Regular", DimColour, true)] +
        SHorizontalBox::Slot().AutoWidth()[Button(TEXT("Back"), [this] { Back(); }, EButton::Small)];
    TSharedRef<SWidget> Body = SNew(SVerticalBox) + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 16)[TabRow] +
                               SVerticalBox::Slot().FillHeight(1)[Rows];
    return Panel(1040, 800, TEXT("Settings"), Body, Footer);
}

TSharedRef<SWidget> SDestructMenu::BuildCredits() {
    // The components match THIRD_PARTY_NOTICES.md (tools/test_game.sh checks every one of its rows is here).
    TArray<TPair<FString, FString>> Sections = {
        {TEXT("Destructinator"),
         FString::Printf(TEXT("Version %s. A first-person sandbox where buildings stand and fall by their physics. Free "
                              "software under the GNU General Public License 3.0 or later, with an exception for Unreal "
                              "Engine: github.com/ssjrocks/destructinator"),
                         *ADestructGameMode::Version())},
        {TEXT("Unreal Engine 5.9"),
         TEXT("Made with Unreal Engine. Unreal\u00AE is a trademark or registered trademark of Epic Games, Inc. in the "
              "United States of America and elsewhere. Unreal\u00AE Engine, Copyright 1998\u20132026, Epic Games, Inc. All "
              "rights reserved.")},
        {TEXT("Jolt Physics 5.7.0"), TEXT("The debris: rigid bodies, contacts and piles. Copyright 2021 Jorrit Rouwe. MIT licence.")},
        {TEXT("Eigen 3.4"), TEXT("Linear algebra in the structural solver. Mozilla Public License 2.0.")},
        {TEXT("libcurl, zlib, OpenSSL"),
         TEXT("Through Unreal Engine, for problem reports and the update check: the curl licence, the zlib licence and "
              "Apache 2.0.")},
        {TEXT("app-reports client"), TEXT("Crash and problem reports. By this project's author: github.com/ssjrocks/app-reports")},
        {TEXT("Engine content"), TEXT("/Engine/BasicShapes/Cube, and the Roboto font (Google, Apache 2.0) through Slate.")},
        {TEXT("Art"), TEXT("Everything else on screen is made in code by the game; docs/ASSETS.md lists it.")},
    };
    // Map data, when a city map is installed: what its file credits (docs/maps.md).
    TArray<FString> MapCredits;
    for (const FDestructMapInfo& M : ADestructCity::ListMaps())
        for (const FString& C : M.Credits) MapCredits.AddUnique(C);
    if (MapCredits.Num()) Sections.Add({TEXT("Map data"), FString::Join(MapCredits, TEXT("\n"))});
    Sections.Add({TEXT("Licences"), TEXT("THIRD_PARTY_NOTICES.md, with the game's source, has every component and its licence.")});
    TSharedRef<SScrollBox> List = SNew(SScrollBox);
    for (const TPair<FString, FString>& S : Sections) {
        TSharedRef<SWidget> Head = Text(S.Key, 18, "Bold", AccentColour);
        TSharedRef<SWidget> Body = Text(S.Value, 14, "Regular", TextColour, true);
        List->AddSlot().Padding(0, 0, 0, 18)[SNew(SVerticalBox) + SVerticalBox::Slot().AutoHeight()[Head] +
                                             SVerticalBox::Slot().AutoHeight().Padding(0, 4, 0, 0)[Body]];
    }
    return Panel(900, 780, TEXT("Credits"), List, BackRow());
}

TSharedRef<SWidget> SDestructMenu::BuildPause() {
    const TWeakObjectPtr<ADestructGameMode> GM(GameMode());
    TSharedRef<SVerticalBox> Buttons = SNew(SVerticalBox);
    auto Add = [this, &Buttons](const FString& Label, TFunction<void()> Run) {
        Buttons->AddSlot().AutoHeight().Padding(0, 0, 0, 10)[Button(Label, MoveTemp(Run), EButton::Menu)];
    };
    Add(TEXT("Resume"), [this] { Go(EDestructScreen::None); });
    Add(TEXT("Settings"), [this] { Go(EDestructScreen::Settings); });
    Add(TEXT("Report a problem"), [GM] {
        if (GM.IsValid()) GM->OpenReportDialog();
    });
    Add(TEXT("Back to the menu"), [GM] {
        if (GM.IsValid()) GM->BackToMenu();
    });
    Add(TEXT("Quit"), [GM] {
        if (GM.IsValid()) GM->QuitGame();
    });
    return Panel(460, 0, TEXT("Paused"), Buttons, Text(TEXT("Esc resumes."), 12, "Regular", DimColour));
}

void SDestructMenu::AddKeyRows(TSharedRef<SScrollBox> Rows) {
    Rows->AddSlot().Padding(0, 0, 0, 12)[Text(TEXT("The keys can't be changed yet; this is the game's layout."), 13,
                                               "Regular", DimColour, true)];
    if (const ADestructHUD* H = Hud.Get())
        for (const TPair<FString, FString>& R : H->KeyRows()) {
            TextLines.Add(FString::Printf(TEXT("%s: %s"), *R.Key, *R.Value));
            Rows->AddSlot().Padding(0, 0, 0, 6)
                [SNew(SBorder).BorderImage(Brush(EBrush::Card)).Padding(FMargin(16, 8))
                     [SNew(SHorizontalBox) +
                      SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center).Padding(0, 0, 16, 0)
                          [SNew(STextBlock).Text(FText::FromString(R.Key)).Font(Font(15)).ColorAndOpacity(TextColour).AutoWrapText(true)] +
                      SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
                          [SNew(SBox).WidthOverride(330)[SNew(STextBlock)
                                                             .Text(FText::FromString(R.Value))
                                                             .Font(Font(15, "Bold"))
                                                             .ColorAndOpacity(AccentColour)
                                                             .AutoWrapText(true)]]]];
        }
}

TSharedRef<SWidget> SDestructMenu::BuildKeys() {
    TSharedRef<SScrollBox> Rows = SNew(SScrollBox);
    AddKeyRows(Rows);
    return Panel(880, 660, TEXT("Keys"), Rows, BackRow(TEXT("F1 or Esc closes. Settings has them too (Keys)."), TEXT("Close")));
}

TSharedRef<SWidget> SDestructMenu::BuildSpawn() {
    const TWeakObjectPtr<ADestructHUD> H = Hud;
    UDestructSpawner* Spawner = UDestructSpawner::Get(World());
    const TWeakObjectPtr<UDestructSpawner> Sp(Spawner);
    TSharedRef<SHorizontalBox> Tabs = SNew(SHorizontalBox);
    for (const TCHAR* Tab : {TEXT("Props"), TEXT("Vehicles"), TEXT("Fuel"), TEXT("Ships")}) {
        const FString Name = Tab;
        Tabs->AddSlot().AutoWidth().Padding(0, 0, 8, 0)[Button(
            Name,
            [this, Name] {
                SpawnTab = Name;
                Refresh();
            },
            Name == SpawnTab ? EButton::TabOn : EButton::Tab)];
    }
    for (const TCHAR* Later : {TEXT("Aircraft"), TEXT("People")})
        Tabs->AddSlot().AutoWidth().Padding(0, 0, 8, 0)[Button(Later, [] {}, EButton::Tab, false,
                                                               FString::Printf(TEXT("%s (later)"), Later))];
    TextLines.Add(FString::Printf(TEXT("tab %s"), *SpawnTab));
    TSharedRef<SScrollBox> List = SNew(SScrollBox);
    for (const FDestructSpawnEntry& E : UDestructSpawner::Catalog()) {
        if (E.Tab != SpawnTab) continue;
        const FString Not = Spawner ? Spawner->Unavailable(E.Id) : FString(TEXT("not in a game"));
        const FString Id = E.Id;
        List->AddSlot().Padding(0, 0, 0, 10)[Card(E.Name, Not.IsEmpty() ? E.Detail : E.Detail + TEXT(" Not here: ") + Not + TEXT("."),
                                                  [Sp, H, Id] {
            UDestructSpawner* S = Sp.Get();
            ADestructHUD* Hd = H.Get();
            if (!S || !Hd) return;
            FString What;
            if (S->Spawn(Id, What)) {
                Hd->ShowScreen(EDestructScreen::None);
                Hd->Notice(Id == TEXT("boat") ? What : FString::Printf(TEXT("Spawned: %s"), *What));
            } else {
                Hd->Notice(FString::Printf(TEXT("Can't put that there: %s."), *What));
            }
        }, Not.IsEmpty())];
    }
    const int32 Count = Spawner ? Spawner->NumSpawned() : 0;
    TextLines.Add(FString::Printf(TEXT("spawned %d"), Count));
    auto Remove = [Sp, H, this](bool bAll) {
        UDestructSpawner* S = Sp.Get();
        if (!S) return;
        FString What;
        if (bAll) S->RemoveAll(What);
        else S->RemoveLast(What);
        if (!What.IsEmpty()) What[0] = FChar::ToUpper(What[0]);
        if (ADestructHUD* Hd = H.Get()) Hd->Notice(What + TEXT("."));
        Refresh();
    };
    const FString Note = SpawnTab == TEXT("Ships")     ? TEXT("The workboat is in the test block's basin. B or Esc closes.")
                         : SpawnTab == TEXT("Props") ? TEXT("It lands where you're looking, as loose debris. B or Esc closes.")
                                                     : TEXT("It stands where you're looking, side on to you. B or Esc closes.");
    TSharedRef<SWidget> Footer =
        SNew(SHorizontalBox) + SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)[Text(Note, 12, "Regular", DimColour, true)] +
        SHorizontalBox::Slot().AutoWidth().Padding(16, 0, 0, 0)[Button(TEXT("Remove last"), [Remove] { Remove(false); },
                                                                       EButton::Small, Count > 0)] +
        SHorizontalBox::Slot().AutoWidth().Padding(8, 0, 0, 0)[Button(TEXT("Remove all"), [Remove] { Remove(true); },
                                                                      EButton::Small, Count > 0,
                                                                      FString::Printf(TEXT("Remove all (%d)"), Count))] +
        SHorizontalBox::Slot().AutoWidth().Padding(8, 0, 0, 0)[Button(TEXT("Close"), [this] { Back(); }, EButton::Small)];
    TSharedRef<SWidget> Body = SNew(SVerticalBox) + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 16)[Tabs] +
                               SVerticalBox::Slot().FillHeight(1)[List];
    return Panel(880, 660, TEXT("Spawn"), Body, Footer);
}
