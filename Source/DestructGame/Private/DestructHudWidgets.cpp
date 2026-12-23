// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructHudWidgets.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "DestructCharacter.h"
#include "DestructHUD.h"
#include "DestructTools.h"
#include "DestructUIStyle.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SCanvas.h"
#include "Widgets/SOverlay.h"
#include "Widgets/Text/STextBlock.h"

using namespace DestructUI;

namespace {
using FHudText = ADestructHUD::FHudText;

const FHudText& Read(const TWeakObjectPtr<ADestructHUD>& H) {
    static const FHudText None;
    const ADestructHUD* P = H.Get();
    return P ? P->HudText() : None;
}

FText T(const FString& S) { return FText::FromString(S); }
EVisibility Shown(bool bShown) { return bShown ? EVisibility::HitTestInvisible : EVisibility::Collapsed; }
bool Playing(const TWeakObjectPtr<ADestructHUD>& H) { return H.IsValid() && !H->IsMenuOpen(); }

// The inspect colours (UtilisationLook in DestructBuilding.cpp): share of capacity, and failed.
const FLinearColor kLegend[] = {{0.10f, 0.30f, 1.00f}, {0.10f, 0.90f, 0.20f}, {1.00f, 0.90f, 0.10f}, {1.00f, 0.10f, 0.05f},
                                {0.80f, 0.05f, 0.90f}};
const TCHAR* const kLegendText[] = {TEXT("0 %"), TEXT("50 %"), TEXT("80 %"), TEXT("100 %"), TEXT("failed")};
const FLinearColor kShadow(0.f, 0.f, 0.f, 0.8f);
}  // namespace

void SDestructHudOverlay::Construct(const FArguments& InArgs) {
    const TWeakObjectPtr<ADestructHUD> H = InArgs._Hud;
    auto PlayingVis = [H] { return Shown(Playing(H)); };

    auto Bar = [](float W, float Ht, const FLinearColor& C) -> TSharedRef<SWidget> {
        return SNew(SBox).WidthOverride(W).HeightOverride(Ht)[SNew(SImage).Image(Brush(EBrush::White)).ColorAndOpacity(C)];
    };
    const FLinearColor Shade(0.f, 0.f, 0.f, 0.55f), Line(0.95f, 0.95f, 0.95f, 0.95f);
    TSharedRef<SWidget> Crosshair = SNew(SOverlay) + SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Center)[Bar(18, 4, Shade)] +
                                    SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Center)[Bar(4, 18, Shade)] +
                                    SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Center)[Bar(14, 2, Line)] +
                                    SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Center)[Bar(2, 14, Line)];

    TSharedRef<SWidget> ToolCard =
        SNew(SBorder).BorderImage(Brush(EBrush::Panel)).Padding(FMargin(12, 10))
            [SNew(SHorizontalBox) +
             SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Top).Padding(0, 2, 12, 0)
                 [SNew(SBox).WidthOverride(40).HeightOverride(40)
                      [SNew(SBorder).BorderImage(Brush(EBrush::BadgeHot)).HAlign(HAlign_Center).VAlign(VAlign_Center)
                           [SNew(STextBlock)
                                .Font(Font(20, "Bold"))
                                .ColorAndOpacity(FLinearColor(0.06f, 0.06f, 0.07f))
                                .Text_Lambda([H] { return FText::AsNumber(Read(H).ToolNumber); })]]] +
             SHorizontalBox::Slot().FillWidth(1)
                 [SNew(SVerticalBox) +
                  SVerticalBox::Slot().AutoHeight()
                      [SNew(SHorizontalBox) +
                       SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[SNew(STextBlock)
                                                                                    .Font(Font(20, "Bold"))
                                                                                    .ColorAndOpacity(TextColour)
                                                                                    .Text_Lambda([H] { return T(Read(H).ToolName); })] +
                       SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(10, 0, 0, 0)
                           [SNew(SBorder)
                                .BorderImage(Brush(EBrush::Chip))
                                .Padding(FMargin(8, 2))
                                .Visibility_Lambda([H] { return Shown(!Read(H).ToolSetting.IsEmpty()); })
                                    [SNew(STextBlock)
                                         .Font(Font(13, "Bold"))
                                         .ColorAndOpacity(AccentColour)
                                         .Text_Lambda([H] { return T(Read(H).ToolSetting); })]]] +
                  SVerticalBox::Slot().AutoHeight().Padding(0, 2, 0, 0)[SNew(STextBlock)
                                                                            .Font(Font(12))
                                                                            .ColorAndOpacity(DimColour)
                                                                            .AutoWrapText(true)
                                                                            .Text_Lambda([H] { return T(Read(H).ToolNote); })] +
                  SVerticalBox::Slot().AutoHeight().Padding(0, 4, 0, 0)
                      [SNew(STextBlock)
                           .Font(Font(12))
                           .ColorAndOpacity(WarnColour)
                           .AutoWrapText(true)
                           .Visibility_Lambda([H] { return Shown(!Read(H).ToolStatus.IsEmpty()); })
                           .Text_Lambda([H] { return T(Read(H).ToolStatus); })]]];

    TSharedRef<SHorizontalBox> Modes = SNew(SHorizontalBox);
    for (int32 I = 0; I < 5; ++I)
        Modes->AddSlot().AutoWidth().Padding(0, 0, 6, 0)
            [SNew(SBorder)
                 .BorderImage(Brush(EBrush::Chip))
                 .Padding(FMargin(9, 4))
                 .Visibility_Lambda([H, I] { return Shown(Read(H).Modes.IsValidIndex(I)); })
                     [SNew(STextBlock)
                          .Font(Font(11, "Bold"))
                          .ColorAndOpacity_Lambda([H, I] {
                              const TArray<TPair<FString, bool>>& M = Read(H).Modes;
                              return FSlateColor(M.IsValidIndex(I) && M[I].Value ? WarnColour : TextColour);
                          })
                          .Text_Lambda([H, I] {
                              const TArray<TPair<FString, bool>>& M = Read(H).Modes;
                              return M.IsValidIndex(I) ? T(M[I].Key) : FText::GetEmpty();
                          })]];

    TSharedRef<SHorizontalBox> Legend = SNew(SHorizontalBox);
    for (int32 I = 0; I < UE_ARRAY_COUNT(kLegend); ++I)
        Legend->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 12, 0)
            [SNew(SHorizontalBox) +
             SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 5, 0)
                 [SNew(SBox).WidthOverride(14).HeightOverride(14)[SNew(SImage).Image(Brush(EBrush::White)).ColorAndOpacity(kLegend[I])]] +
             SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
                 [SNew(STextBlock).Font(Font(11)).ColorAndOpacity(DimColour).Text(FText::FromString(kLegendText[I]))]];
    TSharedRef<SWidget> Inspect =
        SNew(SBorder)
            .BorderImage(Brush(EBrush::Panel))
            .Padding(FMargin(12, 10))
            .Visibility_Lambda([H] { return Shown(Read(H).bInspect); })
                [SNew(SVerticalBox) +
                 SVerticalBox::Slot().AutoHeight()[SNew(STextBlock)
                                                       .Font(Font(13))
                                                       .ColorAndOpacity(TextColour)
                                                       .AutoWrapText(true)
                                                       .Text_Lambda([H] { return T(Read(H).Inspect); })] +
                 SVerticalBox::Slot().AutoHeight().Padding(0, 10, 0, 4)
                     [SNew(STextBlock)
                          .Font(Font(11))
                          .ColorAndOpacity(DimColour)
                          .AutoWrapText(true)
                          .Text(FText::FromString(TEXT("Colours: how much of what it can carry it is carrying")))] +
                 SVerticalBox::Slot().AutoHeight()[Legend]];

    TSharedRef<SVerticalBox> Notices = SNew(SVerticalBox);
    for (int32 I = 0; I < 4; ++I)
        Notices->AddSlot().AutoHeight().HAlign(HAlign_Center).Padding(0, 0, 0, 6)
            [SNew(SBorder)
                 .BorderImage(Brush(EBrush::Chip))
                 .Padding(FMargin(16, 7))
                 .Visibility_Lambda([H, I] { return Shown(H.IsValid() && H->LiveNotices().IsValidIndex(I)); })
                     [SNew(STextBlock).Font(Font(15, "Bold")).ColorAndOpacity(TextColour).Text_Lambda([H, I] {
                         const TArray<FString> N = H.IsValid() ? H->LiveNotices() : TArray<FString>();
                         return N.IsValidIndex(I) ? T(N[I]) : FText::GetEmpty();
                     })]];

    TSharedRef<SWidget> Stats = SNew(SBorder)
                                    .BorderImage(Brush(EBrush::Chip))
                                    .Padding(FMargin(10, 6))
                                    .Visibility_Lambda([H] { return Shown(Playing(H) && !Read(H).Stats.IsEmpty()); })
                                        [SNew(STextBlock)
                                             .Font(Font(12))
                                             .ColorAndOpacity(DimColour)
                                             .Justification(ETextJustify::Right)
                                             .Text_Lambda([H] { return T(Read(H).Stats); })];

    TSharedRef<SWidget> Hint = SNew(SBorder).BorderImage(Brush(EBrush::Chip)).Padding(FMargin(10, 5))
        [SNew(SBox).MaxDesiredWidth(1000.f)[SNew(STextBlock)
                                                                      .Font(Font(12))
                                                                      .ColorAndOpacity(DimColour)
                                                                      .AutoWrapText(true)
                                                                      .ShadowOffset(FVector2D(1, 1))
                                                                      .ShadowColorAndOpacity(kShadow)
                                                                      .Text_Lambda([H] { return T(Read(H).Hint); })]];

    TSharedRef<SWidget> Version =
        SNew(SVerticalBox) +
        SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Right)[SNew(STextBlock)
                                                                   .Font(Font(13, "Bold"))
                                                                   .ColorAndOpacity(WarnColour)
                                                                   .ShadowOffset(FVector2D(1, 1))
                                                                   .ShadowColorAndOpacity(kShadow)
                                                                   .Visibility_Lambda([H] { return Shown(!Read(H).Update.IsEmpty()); })
                                                                   .Text_Lambda([H] { return T(Read(H).Update); })] +
        SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Right).Padding(0, 4, 0, 0)[SNew(STextBlock)
                                                                                       .Font(Font(12))
                                                                                       .ColorAndOpacity(DimColour)
                                                                                       .ShadowOffset(FVector2D(1, 1))
                                                                                       .ShadowColorAndOpacity(kShadow)
                                                                                       .Text_Lambda([H] { return T(Read(H).Version); })];

    ChildSlot[SNew(SOverlay).Visibility(EVisibility::HitTestInvisible) +
              SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Center)[SNew(SBox).Visibility_Lambda(PlayingVis)[Crosshair]] +
              SOverlay::Slot().HAlign(HAlign_Left).VAlign(VAlign_Top).Padding(28)
                  [SNew(SBox).WidthOverride(460).Visibility_Lambda(PlayingVis)
                       [SNew(SVerticalBox) + SVerticalBox::Slot().AutoHeight()[ToolCard] +
                        SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)[Modes] +
                        SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)[Inspect]]] +
              SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Top).Padding(0, 28)[Notices] +
              SOverlay::Slot().HAlign(HAlign_Right).VAlign(VAlign_Top).Padding(28)[Stats] +
              SOverlay::Slot().HAlign(HAlign_Left).VAlign(VAlign_Bottom).Padding(28)[SNew(SBox).Visibility_Lambda(PlayingVis)[Hint]] +
              SOverlay::Slot().HAlign(HAlign_Right).VAlign(VAlign_Bottom).Padding(28)[SNew(SBox).Visibility_Lambda(PlayingVis)[Version]]];
}

void SDestructToolWheel::Construct(const FArguments& InArgs) {
    const TWeakObjectPtr<ADestructHUD> H = InArgs._Hud;
    const int32 N = static_cast<int32>(EDestructTool::Count);
    constexpr float R = 240.f, CardW = 178.f, CardH = 68.f, Size = 2 * R + CardW + 24.f, Mid = Size / 2;
    static const FSlateRoundedBoxBrush Disc(FLinearColor(0.01f, 0.011f, 0.014f, 0.62f), R + 20.f, FLinearColor(1.f, 1.f, 1.f, 0.08f),
                                            1.f);
    // Each tool's setting, as the player last left it.
    auto Setting = [H](int32 I) {
        const ADestructCharacter* C = H.IsValid() ? H->Player() : nullptr;
        return FText::FromString(C ? C->ToolSettingText(static_cast<EDestructTool>(I)) : FString());
    };
    auto Note = [H](int32 I) {
        const ADestructCharacter* C = H.IsValid() ? H->Player() : nullptr;
        return FText::FromString(C && I != INDEX_NONE ? C->ToolChoice(static_cast<EDestructTool>(I)).Note : FString());
    };
    TSharedRef<SCanvas> Canvas = SNew(SCanvas);
    Canvas->AddSlot()
        .Position(FVector2D(Mid, Mid))
        .Size(FVector2D(2 * R + 40, 2 * R + 40))
        .HAlign(HAlign_Center)
        .VAlign(VAlign_Center)[SNew(SImage).Image(&Disc)];
    for (int32 I = 0; I < N; ++I) {
        const double A = 2 * UE_DOUBLE_PI * I / N;  // slot 0 at the top, clockwise, as ADestructHUD::WheelSlotAt
        const FDestructToolSpec& Spec = DestructToolSpec(static_cast<EDestructTool>(I));
        Canvas->AddSlot()
            .Position(FVector2D(Mid + R * FMath::Sin(A), Mid - R * FMath::Cos(A)))
            .Size(FVector2D(CardW, CardH))
            .HAlign(HAlign_Center)
            .VAlign(VAlign_Center)
                [SNew(SBorder)
                     .Padding(FMargin(10, 6))
                     .VAlign(VAlign_Center)
                     .BorderImage_Lambda([H, I] { return Brush(H.IsValid() && H->WheelHover() == I ? EBrush::CardHot : EBrush::Chip); })
                         [SNew(SHorizontalBox) +
                          SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 10, 0)
                              [SNew(STextBlock).Font(Font(20, "Bold")).ColorAndOpacity(AccentColour).Text(FText::AsNumber(I + 1))] +
                          SHorizontalBox::Slot().FillWidth(1).VAlign(VAlign_Center)
                              [SNew(SVerticalBox) +
                               SVerticalBox::Slot().AutoHeight()[SNew(STextBlock)
                                                                     .Font(Font(14, "Bold"))
                                                                     .ColorAndOpacity(TextColour)
                                                                     .Text(FText::FromString(FString(Spec.Name)))] +
                               SVerticalBox::Slot().AutoHeight()[SNew(STextBlock)
                                                                     .Font(Font(11))
                                                                     .ColorAndOpacity(DimColour)
                                                                     .Text_Lambda([Setting, I] { return Setting(I); })]]]];
    }
    // In the middle: the tool pointed at, or the one in hand.
    auto Pointed = [H]() -> int32 {
        if (!H.IsValid()) return INDEX_NONE;
        if (const int32 S = H->WheelHover(); S != INDEX_NONE) return S;
        const ADestructCharacter* C = H->Player();
        return C ? static_cast<int32>(C->Tool) : INDEX_NONE;
    };
    Canvas->AddSlot()
        .Position(FVector2D(Mid, Mid))
        .Size(FVector2D(270, 160))
        .HAlign(HAlign_Center)
        .VAlign(VAlign_Center)
            [SNew(SVerticalBox) +
             SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Center)[SNew(STextBlock)
                                                                         .Font(Font(22, "Bold"))
                                                                         .ColorAndOpacity(TextColour)
                                                                         .Justification(ETextJustify::Center)
                                                                         .Text_Lambda([Pointed] {
                                                                             const int32 S = Pointed();
                                                                             return S == INDEX_NONE ? FText::GetEmpty()
                                                                                                    : FText::FromString(FString(
                                                                                                          DestructToolSpec(static_cast<EDestructTool>(S)).Name));
                                                                         })] +
             SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Center).Padding(0, 6, 0, 0)
                 [SNew(STextBlock)
                      .Font(Font(12))
                      .ColorAndOpacity(DimColour)
                      .Justification(ETextJustify::Center)
                      .AutoWrapText(true)
                      .Text_Lambda([Pointed, Note] { return Note(Pointed()); })] +
             SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Center).Padding(0, 10, 0, 0)
                 [SNew(STextBlock).Font(Font(11)).ColorAndOpacity(DimColour).Justification(ETextJustify::Center).Text_Lambda([H] {
                     return FText::FromString(H.IsValid() && H->WheelHover() != INDEX_NONE ? TEXT("Let go to take it")
                                                                                          : TEXT("Point at a tool; let go here to keep yours"));
                 })]];
    // Where the mouse points.
    Canvas->AddSlot()
        .Position(TAttribute<FVector2D>::CreateLambda([H, Mid, R] {
            const FVector2D C = H.IsValid() ? H->WheelCursor() : FVector2D::ZeroVector;
            return FVector2D(Mid, Mid) + C / ADestructHUD::WheelReach * (R - 70.f);
        }))
        .Size(FVector2D(14, 14))
        .HAlign(HAlign_Center)
        .VAlign(VAlign_Center)[SNew(SImage).Image(Brush(EBrush::BadgeHot))];

    ChildSlot[SNew(SOverlay).Visibility_Lambda([H] { return H.IsValid() && H->IsWheelOpen() ? EVisibility::HitTestInvisible : EVisibility::Collapsed; }) +
              SOverlay::Slot()[SNew(SImage).Image(Brush(EBrush::Dim))] +
              SOverlay::Slot().HAlign(HAlign_Center).VAlign(VAlign_Center)[SNew(SBox).WidthOverride(Size).HeightOverride(Size)[Canvas]]];
}
