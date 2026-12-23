// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructHUD.h"

#include "DestructBuilding.h"
#include "DestructCharacter.h"
#include "DestructGameMode.h"
#include "DestructTools.h"

#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "EngineUtils.h"
#include "Misc/App.h"

void ADestructHUD::Lines(const FString& Text, float X, float& Y, const FLinearColor& Colour, float Scale) {
    TArray<FString> Parts;
    Text.ParseIntoArrayLines(Parts, false);
    UFont* Font = GEngine->GetMediumFont();
    for (const FString& L : Parts) {
        DrawText(L, FLinearColor(0, 0, 0, 0.8f), X + 1.5f * Scale, Y + 1.5f * Scale, Font, Scale);
        DrawText(L, Colour, X, Y, Font, Scale);
        Y += 20.f * Scale;
    }
}

void ADestructHUD::DrawHUD() {
    Super::DrawHUD();
    if (!Canvas) return;
    const float Scale = FMath::Max(1.f, Canvas->ClipY / 1080.f);
    const float CX = Canvas->ClipX * 0.5f, CY = Canvas->ClipY * 0.5f;
    const FLinearColor White(0.95f, 0.95f, 0.95f), Dim(0.7f, 0.7f, 0.7f), Warn(1.f, 0.75f, 0.2f);

    // Crosshair.
    const float S = 6.f * Scale, T = 1.5f * Scale;
    DrawRect(White, CX - S, CY - T * 0.5f, 2 * S, T);
    DrawRect(White, CX - T * 0.5f, CY - S, T, 2 * S);

    const ADestructCharacter* P = Cast<ADestructCharacter>(GetOwningPawn());
    float Y = 20.f * Scale;
    const float X = 20.f * Scale;
    if (P) {
        const FDestructToolSpec& Spec = DestructToolSpec(P->Tool);
        Lines(FString::Printf(TEXT("[%d] %s"), static_cast<int32>(P->Tool) + 1, Spec.Name), X, Y, White, Scale * 1.2f);
        Lines(Spec.Note, X, Y, Dim, Scale);
        if (!P->ToolStatus.IsEmpty()) Lines(P->ToolStatus, X, Y, Warn, Scale);
        const float TS = P->TimeScale();
        if (FMath::Abs(TS - 1.f) > 1e-3f)
            Lines(FString::Printf(TEXT("time x%.2f %s"), TS, TS < 1 ? TEXT("(slow motion)") : TEXT("(fast)")), X, Y, Warn, Scale);
        if (P->bFrozen) Lines(TEXT("structures frozen (P)"), X, Y, Warn, Scale);
        if (P->bFlying) Lines(TEXT("free camera (F to walk)"), X, Y, Dim, Scale);
        Y += 10.f * Scale;
        if (const ADestructBuilding* B = P->TargetBuilding.Get(); B && P->TargetMember != INDEX_NONE && P->bInspect)
            Lines(FString::Printf(TEXT("%s, %.1f m away\n%s"), *B->GetActorNameOrLabel(), P->TargetDistance / 100.f,
                                  *B->DescribeMember(P->TargetMember)),
                  X, Y, White, Scale);
    }

    // Frame cost, top right.
    const double FrameMs = FApp::GetDeltaTime() * 1e3;
    SmoothedFrameMs = SmoothedFrameMs <= 0 ? FrameMs : FMath::Lerp(SmoothedFrameMs, FrameMs, 0.05);
    double SimMs = 0;
    int32 Steps = 0, Moving = 0, Buildings = 0;
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) {
        SimMs += It->LastSimMs;
        Steps += It->LastSteps;
        Moving += It->IsAtRest() ? 0 : 1;
        ++Buildings;
    }
    float RY = 20.f * Scale;
    Lines(FString::Printf(TEXT("%.0f fps (%.1f ms)\nstructure %.2f ms, %d steps\n%d of %d buildings moving"),
                          1000.0 / FMath::Max(SmoothedFrameMs, 0.01), SmoothedFrameMs, SimMs, Steps, Moving, Buildings),
          Canvas->ClipX - 300.f * Scale, RY, Dim, Scale);

    float HY = Canvas->ClipY - 30.f * Scale;
    if (P && P->bInCrane)
        Lines(TEXT("Crane: WS drive  AD steer  Space hand brake  O outriggers  Q/E slew  R/F boom  Shift/Ctrl hoist  "
                   "LMB drag line  RMB drop  G get out  , . time  P freeze"),
              X, HY, Dim, Scale * 0.9f);
    else
        Lines(TEXT("WASD move  Space jump  F fly (E/Q up/down)  1-8 / wheel tools  LMB use  RMB detonate / crane away  "
                   "G car or crane  I inspect  , . time  / real time  P freeze  F8 report a problem"),
              X, HY, Dim, Scale * 0.9f);
    float VY = Canvas->ClipY - 30.f * Scale;
    Lines(FString::Printf(TEXT("Destructinator %s"), *ADestructGameMode::Version()), Canvas->ClipX - 200.f * Scale, VY, Dim,
          Scale * 0.9f);
    if (const ADestructGameMode* GM = GetWorld()->GetAuthGameMode<ADestructGameMode>()) {
        const FString Notice = GM->UpdateNotice();
        float NY = Canvas->ClipY - 56.f * Scale;
        if (!Notice.IsEmpty()) Lines(Notice, Canvas->ClipX - 480.f * Scale, NY, Warn, Scale);
    }
}
