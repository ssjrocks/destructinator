// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructGameMode.h"

#include "DestructBuilding.h"
#include "DestructCharacter.h"
#include "DestructHUD.h"

#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/PlatformTime.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "ShaderCompiler.h"
#include "UnrealClient.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructScript, Log, All);

ADestructGameMode::ADestructGameMode() {
    DefaultPawnClass = ADestructCharacter::StaticClass();
    HUDClass = ADestructHUD::StaticClass();
    PrimaryActorTick.bCanEverTick = true;
}

void ADestructGameMode::BeginPlay() {
    Super::BeginPlay();
    FString Text;
    FString File;
    if (FParse::Value(FCommandLine::Get(), TEXT("DcScriptFile="), File)) {
        if (!FFileHelper::LoadFileToString(Text, *File)) UE_LOG(LogDestructScript, Error, TEXT("DcScript: can't read %s"), *File);
    } else {
        FParse::Value(FCommandLine::Get(), TEXT("DcScript="), Text, false);
    }
    Text.ReplaceInline(TEXT("\r"), TEXT(""));
    Text.ReplaceInline(TEXT("\n"), TEXT(";"));
    Text.ParseIntoArray(Script, TEXT(";"), true);
    for (FString& S : Script) S.TrimStartAndEndInline();
    Script.RemoveAll([](const FString& S) { return S.IsEmpty() || S.StartsWith(TEXT("#")); });
    if (Script.Num()) UE_LOG(LogDestructScript, Log, TEXT("DcScript: %d commands"), Script.Num());
    LastRealTime = FPlatformTime::Seconds();
}

TArray<ADestructBuilding*> ADestructGameMode::Buildings() const {
    TArray<ADestructBuilding*> Out;
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) Out.Add(*It);
    Out.Sort([](const ADestructBuilding& A, const ADestructBuilding& B) { return A.GetName() < B.GetName(); });
    return Out;
}

void ADestructGameMode::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    const double Now = FPlatformTime::Seconds();
    if (bBench) {
        BenchFrameMs.Add(static_cast<float>((Now - LastRealTime) * 1e3));
        double Sim = 0;
        for (ADestructBuilding* B : Buildings()) Sim += B->LastSimMs;
        BenchSimMs.Add(static_cast<float>(Sim));
        if (Now >= BenchUntil) FinishBench();
    }
    LastRealTime = Now;
    RunCommands();
}

void ADestructGameMode::RunCommands() {
    const double Now = FPlatformTime::Seconds();
    while (Next < Script.Num()) {
        if (bBench) return;
        if (Now < WaitUntil) {
            if (WaitFor == EWait::Time) return;
            if (WaitFor == EWait::Rest) {
                bool bAllRest = true;
                for (ADestructBuilding* B : Buildings()) bAllRest &= B->IsAtRest();
                if (!bAllRest) return;
                UE_LOG(LogDestructScript, Log, TEXT("DcScript: all buildings at rest"));
            } else {
                if (GShaderCompilingManager && GShaderCompilingManager->GetNumRemainingJobs() > 0) return;
                UE_LOG(LogDestructScript, Log, TEXT("DcScript: shaders compiled"));
            }
        } else if (WaitFor != EWait::Time) {
            UE_LOG(LogDestructScript, Warning, TEXT("DcScript: wait timed out"));
        }
        WaitFor = EWait::Time;
        WaitUntil = 0;  // a condition met early must not leave its deadline for the next command
        if (ADestructCharacter* U = UsingPlayer.Get()) {
            U->EndUse();
            UE_LOG(LogDestructScript, Log, TEXT("DcScript: tool status: %s"), *U->ToolStatus);
        }
        UsingPlayer.Reset();
        TArray<FString> Args;
        Script[Next].ParseIntoArrayWS(Args);
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: %s"), *Script[Next]);
        ++Next;
        if (!RunOne(Args)) UE_LOG(LogDestructScript, Error, TEXT("DcScript: bad command '%s'"), *Script[Next - 1]);
    }
}

bool ADestructGameMode::RunOne(const TArray<FString>& A) {
    if (A.Num() == 0) return true;
    const FString& Cmd = A[0];
    const double Now = FPlatformTime::Seconds();
    APlayerController* PC = GetWorld()->GetFirstPlayerController();
    ADestructCharacter* Player = PC ? Cast<ADestructCharacter>(PC->GetPawn()) : nullptr;
    auto F = [&A](int32 I) { return A.IsValidIndex(I) ? FCString::Atod(*A[I]) : 0.0; };
    if (Cmd == TEXT("wait") && A.Num() == 2) {
        WaitUntil = Now + F(1);
    } else if (Cmd == TEXT("waitrest") && A.Num() == 2) {
        WaitUntil = Now + F(1);
        WaitFor = EWait::Rest;
    } else if (Cmd == TEXT("waitshaders") && A.Num() == 2) {
        WaitUntil = Now + F(1);
        WaitFor = EWait::Shaders;
    } else if (Cmd == TEXT("cam") && A.Num() == 6 && Player && PC) {
        Player->SetFlying(true);
        Player->SetActorLocation(FVector(F(1), F(2), F(3)) * 100.0);
        PC->SetControlRotation(FRotator(F(4), F(5), 0));
    } else if (Cmd == TEXT("shot") && A.Num() == 2) {
        const FString Path = FPaths::ProjectSavedDir() / TEXT("Screenshots") / (A[1] + TEXT(".png"));
        FScreenshotRequest::RequestScreenshot(Path, true, false);
        WaitUntil = Now + 1.0;  // the shot is taken at the end of a later frame
    } else if (Cmd == TEXT("cut") && A.Num() == 5) {
        const TArray<ADestructBuilding*> Bs = Buildings();
        const int32 BI = FCString::Atoi(*A[1]);
        if (!Bs.IsValidIndex(BI)) return false;
        const int32 M = Bs[BI]->Column(FCString::Atoi(*A[2]), FCString::Atoi(*A[3]), FCString::Atoi(*A[4]));
        if (M == INDEX_NONE) return false;
        Bs[BI]->SetMemberRemaining(M, 0.0);
    } else if (Cmd == TEXT("aim") && A.Num() == 5 && Player) {
        const TArray<ADestructBuilding*> Bs = Buildings();
        const int32 BI = FCString::Atoi(*A[1]);
        if (!Bs.IsValidIndex(BI)) return false;
        const int32 M = Bs[BI]->Column(FCString::Atoi(*A[2]), FCString::Atoi(*A[3]), FCString::Atoi(*A[4]));
        if (M == INDEX_NONE) return false;
        Player->LookAt(Bs[BI]->MemberCentre(M));
    } else if (Cmd == TEXT("use") && A.Num() == 2 && Player) {
        Player->BeginUse();
        UsingPlayer = Player;
        WaitUntil = Now + F(1);
    } else if (Cmd == TEXT("alt") && Player) {
        Player->AltUse();
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: tool status: %s"), *Player->ToolStatus);
    } else if (Cmd == TEXT("exec") && A.Num() >= 2 && PC) {
        PC->ConsoleCommand(FString::Join(TArrayView<const FString>(A).RightChop(1), TEXT(" ")));
    } else if (Cmd == TEXT("tool") && A.Num() == 2 && Player) {
        Player->SelectTool(FCString::Atoi(*A[1]) - 1);
    } else if (Cmd == TEXT("inspect") && A.Num() == 2 && Player) {
        Player->SetInspect(FCString::Atoi(*A[1]) != 0);
    } else if (Cmd == TEXT("slomo") && A.Num() == 2) {
        UGameplayStatics::SetGlobalTimeDilation(this, static_cast<float>(F(1)));
    } else if (Cmd == TEXT("bench") && A.Num() == 3) {
        bBench = true;
        BenchUntil = Now + F(1);
        BenchName = A[2];
        BenchFrameMs.Reset();
        BenchSimMs.Reset();
    } else if (Cmd == TEXT("quit")) {
        if (PC) PC->ConsoleCommand(TEXT("quit"));
    } else {
        return false;
    }
    return true;
}

void ADestructGameMode::FinishBench() {
    bBench = false;
    if (BenchFrameMs.Num() < 2) return;
    TArray<float> Sorted = BenchFrameMs, SimSorted = BenchSimMs;
    Sorted.Sort();
    SimSorted.Sort();
    auto Pct = [](const TArray<float>& V, double P) { return V[FMath::Clamp<int32>(FMath::FloorToInt(P * (V.Num() - 1)), 0, V.Num() - 1)]; };
    FString Csv = TEXT("frame,frame_ms,structure_ms\n");
    for (int32 I = 0; I < BenchFrameMs.Num(); ++I) Csv += FString::Printf(TEXT("%d,%.3f,%.3f\n"), I, BenchFrameMs[I], BenchSimMs[I]);
    const FString Path = FPaths::ProjectSavedDir() / TEXT("Bench") / (BenchName + TEXT(".csv"));
    FFileHelper::SaveStringToFile(Csv, *Path);
    UE_LOG(LogDestructScript, Log,
           TEXT("DcBench %s: %d frames, frame ms p50 %.2f p99 %.2f max %.2f; structure ms p50 %.2f p99 %.2f max %.2f; %s"),
           *BenchName, BenchFrameMs.Num(), Pct(Sorted, 0.5), Pct(Sorted, 0.99), Sorted.Last(), Pct(SimSorted, 0.5),
           Pct(SimSorted, 0.99), SimSorted.Last(), *Path);
}
