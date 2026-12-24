// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructGameMode.h"

#include "GameFramework/CharacterMovementComponent.h"

#include "DestructBoat.h"
#include "TimerManager.h"
#include "DestructBuilding.h"
#include "DestructCity.h"
#include "DestructCrane.h"
#include "DestructVehicle.h"
#include "SoftBody/VehicleDesigns.h"
#include "DestructCharacter.h"
#include "DestructCity.h"
#include "DestructProps.h"
#include "DestructSpawn.h"
#include "DestructUserSettings.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Kismet/KismetSystemLibrary.h"
#include "DestructHUD.h"
#include "DestructReportDialog.h"
#include "DestructReports.h"
#include "DestructDebris.h"
#include "DestructEffects.h"
#include "DestructFire.h"
#include "DestructFuel.h"
#include "Misc/App.h"
#include "DestructUpdateCheck.h"
#include "ProfilingDebugging/CsvProfiler.h"

#include "Engine/GameViewportClient.h"
#include "EngineUtils.h"
#include "GeneralProjectSettings.h"
#include "GameFramework/PlayerController.h"
#include "HAL/PlatformTime.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "ShaderCompiler.h"
#include "UnrealClient.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructScript, Log, All);

namespace {
TWeakObjectPtr<ADestructVehicle> LastCar;  // the car script commands drive when the player isn't in one
// Kept across a change of map (the game mode is made again for each).
enum class EDcStart : uint8 { Unset, Menu, Play };
EDcStart GDcNextStart = EDcStart::Unset;  // how the next map starts; the first by the command line
int32 GDcScriptResumeAt = 0;              // the script's next command when the map changed under it
bool GDcUpdateAsked = false;              // the update check runs once a game, not once a map
FString GDcUpdateVersion, GDcUpdateUrl;
const TCHAR* const kTestBlock = TEXT("/Game/Maps/TestBlock");
const TCHAR* const kTestBlockId = TEXT("TestBlock");
}  // namespace

ADestructGameMode::ADestructGameMode() {
    DefaultPawnClass = ADestructCharacter::StaticClass();
    HUDClass = ADestructHUD::StaticClass();
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.bTickEvenWhenPaused = true;  // a script goes on in the pause menu (to press Resume)
}

void ADestructGameMode::InitGame(const FString& MapName, const FString& Options, FString& ErrorMessage) {
    Super::InitGame(MapName, Options, ErrorMessage);
    ADestructCity::SpawnFromOptions(GetWorld(), Options);
}

// What stands in the test block for the player to drive, cut open and blow up (docs/game.md, "What stands there"):
// vehicles by the start, and by the 10-storey tower a gasoline tank, a road tanker with an LPG truck beside it, and an
// LPG tank. The scripts of the test suite start without them; the command `playset` puts them there.
static void PlacePlaySet(UWorld* World) {
    using dc::fuel::ProductId;
    ADestructFuel* Fuel = ADestructFuel::Get(World, true);
    auto Ground = [&](double X, double Y) {
        const FVector At(X * 100.0, Y * 100.0, 0.0);
        return FVector(At.X, At.Y, Fuel ? Fuel->GroundZ(At) : 0.0);
    };
    int32 Placed = 0, Tanks = 0;
    auto Park = [&](const TCHAR* Kind, double X, double Y, double Yaw) {
        FString Why;
        ADestructVehicle* V = ADestructVehicle::Spawn(World, Kind, Ground(X, Y), Yaw, Why);
        if (V) ++Placed;
        else UE_LOG(LogDestructScript, Warning, TEXT("DcPlaySet: no %s: %s"), Kind, *Why);
        return V;
    };
    Park(TEXT("sedan"), -44, -36, 0);
    Park(TEXT("truck"), -62, -30, 0);
    Park(TEXT("bus"), -62, -22, 0);
    ADestructVehicle* Gasoline = Park(TEXT("tanker"), -60, 45, 0);
    ADestructVehicle* Lpg = Park(TEXT("tanker"), -60, 51, 0);
    if (Fuel) {
        if (Gasoline) Tanks += Fuel->AddVehicleTank(Gasoline, ProductId::Gasoline, 0.9) != INDEX_NONE;
        if (Lpg) Tanks += Fuel->AddVehicleTank(Lpg, ProductId::Propane, 0.5) != INDEX_NONE;
        Fuel->AddStorageTank(ProductId::Gasoline, Ground(-28, 18), 6.0, 6.0, 0.8);
        Fuel->AddPressureTank(ProductId::Propane, Ground(-60, 70) + FVector(0, 0, 185.0), 11.0, 2.5, 0.5, 0.0);
        Tanks += 2;
    }
    UE_LOG(LogDestructScript, Log, TEXT("DcPlaySet: %d vehicles, %d tanks"), Placed, Tanks);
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
    // Lines starting with # are comments (whatever they contain); a line can hold several commands split by ;.
    Text.ReplaceInline(TEXT("\r"), TEXT(""));
    TArray<FString> Lines;
    Text.ParseIntoArray(Lines, TEXT("\n"), true);
    for (const FString& Line : Lines) {
        if (Line.TrimStart().StartsWith(TEXT("#"))) continue;
        TArray<FString> Cmds;
        Line.ParseIntoArray(Cmds, TEXT(";"), true);
        for (FString& C : Cmds) {
            C.TrimStartAndEndInline();
            if (!C.IsEmpty()) Script.Add(C);
        }
    }
    if (Script.Num()) UE_LOG(LogDestructScript, Log, TEXT("DcScript: %d commands"), Script.Num());
    if ((Script.Num() == 0 || FParse::Param(FCommandLine::Get(), TEXT("DcPlaySet"))) &&
        GetWorld()->GetMapName().Contains(TEXT("TestBlock")) && !ADestructCity::Get(GetWorld())) {
        // (Once every actor has begun: the vehicles stand in the debris world.)
        FTimerHandle Timer;
        GetWorldTimerManager().SetTimer(Timer, FTimerDelegate::CreateWeakLambda(this, [this] { PlacePlaySet(GetWorld()); }), 0.2f, false);
    }
    if (GDcScriptResumeAt > 0 && Script.Num()) {
        Next = FMath::Min(GDcScriptResumeAt, Script.Num());
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: carrying on from command %d on %s"), Next + 1,
               *UWorld::RemovePIEPrefix(GetWorld()->GetMapName()));
    }
    GDcScriptResumeAt = 0;
    LastRealTime = FPlatformTime::Seconds();
    // The settings' ceilings reach buildings spawned later too (a city map's, as it loads).
    SpawnedHandle = GetWorld()->AddOnActorSpawnedHandler(FOnActorSpawned::FDelegate::CreateWeakLambda(this, [](AActor* A) {
        if (ADestructBuilding* B = Cast<ADestructBuilding>(A)) B->MaxSimPerFrame = UDestructUserSettings::Get()->StructureBudget;
    }));
    // Scripted (test) runs don't ask GitHub for updates.
    if (!GDcUpdateAsked && (Script.Num() == 0 || FParse::Param(FCommandLine::Get(), TEXT("DcUpdateCheck"))) &&
        !FParse::Param(FCommandLine::Get(), TEXT("NoUpdateCheck"))) {
        GDcUpdateAsked = true;
        UpdateCheck = MakeShared<FDestructUpdateCheck>();
        UpdateCheck->Start(Version());
    }
}

void ADestructGameMode::EndPlay(const EEndPlayReason::Type Reason) {
    CloseReportDialog();
    if (GetWorld()) GetWorld()->RemoveOnActorSpawnedHandler(SpawnedHandle);
    if (Reason == EEndPlayReason::LevelTransition && Script.Num()) GDcScriptResumeAt = Next;
    if (UpdateCheck && !UpdateCheck->NewVersion.IsEmpty()) {
        GDcUpdateVersion = UpdateCheck->NewVersion;
        GDcUpdateUrl = UpdateCheck->PageUrl;
    } else if (UpdateCheck) {
        GDcUpdateAsked = false;  // no answer yet (or nothing newer): the next map may ask
    }
    UpdateCheck.Reset();
    Super::EndPlay(Reason);
}

FString ADestructGameMode::Version() { return GetDefault<UGeneralProjectSettings>()->ProjectVersion; }

FString ADestructGameMode::UpdateNotice() const {
    const FString New = UpdateCheck && !UpdateCheck->NewVersion.IsEmpty() ? UpdateCheck->NewVersion : GDcUpdateVersion;
    if (New.IsEmpty()) return FString();
    return FString::Printf(TEXT("Destructinator %s is out: F9 opens its download page"), *New);
}

void ADestructGameMode::OpenUpdatePage() {
    const FString Url = UpdateCheck && !UpdateCheck->PageUrl.IsEmpty() ? UpdateCheck->PageUrl : GDcUpdateUrl;
    if (!Url.IsEmpty()) FPlatformProcess::LaunchURL(*Url, nullptr, nullptr);
}

TMap<FString, FString> ADestructGameMode::GameStateForReport() const {
    TMap<FString, FString> S;
    S.Add(TEXT("map"), GetWorld()->GetMapName());
    S.Add(TEXT("time_dilation"), FString::SanitizeFloat(GetWorldSettings()->TimeDilation));
    S.Add(TEXT("frame_ms"), FString::Printf(TEXT("%.2f"), FApp::GetDeltaTime() * 1e3));
    FString Bs;
    for (ADestructBuilding* B : Buildings()) {
        int32 Gone = 0;
        for (int32 M = 0; M < B->NumMembers(); ++M) Gone += B->IsMemberGone(M) ? 1 : 0;
        Bs += FString::Printf(TEXT("%s: %d storeys, %d of %d members gone, %s; "), *B->GetName(), B->Floors, Gone,
                              B->NumMembers(), B->IsAtRest() ? TEXT("at rest") : TEXT("moving"));
    }
    S.Add(TEXT("buildings"), Bs);
    return S;
}

void ADestructGameMode::OpenReportDialog() {
    APlayerController* PC = GetWorld()->GetFirstPlayerController();
    UGameViewportClient* VP = GetWorld()->GetGameViewport();
    if (ReportDialog || !PC || !VP) return;
    ReportDialog = SNew(SDestructReportDialog)
                       .GameState(GameStateForReport())
                       .OnClose(FSimpleDelegate::CreateUObject(this, &ADestructGameMode::CloseReportDialog));
    VP->AddViewportWidgetContent(ReportDialog.ToSharedRef(), 1000);
    FInputModeUIOnly Mode;
    Mode.SetWidgetToFocus(ReportDialog->FocusTarget());
    PC->SetInputMode(Mode);
    PC->SetShowMouseCursor(true);
}

void ADestructGameMode::CloseReportDialog() {
    if (!ReportDialog) return;
    if (UGameViewportClient* VP = GetWorld() ? GetWorld()->GetGameViewport() : nullptr)
        VP->RemoveViewportWidgetContent(ReportDialog.ToSharedRef());
    ReportDialog.Reset();
    if (ADestructHUD* H = GetWorld() ? Hud() : nullptr) {
        H->ApplyInputMode();  // back to the menu it was opened from, or to the game
    } else if (APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr) {
        PC->SetInputMode(FInputModeGameOnly());
        PC->SetShowMouseCursor(false);
    }
}

TArray<ADestructBuilding*> ADestructGameMode::Buildings() const {
    TArray<ADestructBuilding*> Out;
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) Out.Add(*It);
    Out.Sort([](const ADestructBuilding& A, const ADestructBuilding& B) { return A.GetName() < B.GetName(); });
    return Out;
}

void ADestructGameMode::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    if (!bStarted) {  // after every actor's BeginPlay
        bStarted = true;
        StartLevel();
    }
    if (bAttract) TickAttract(DeltaSeconds);
    if (TActorIterator<ADestructDebris> It(GetWorld()); It)  // the debris world starts with the first building
        It->MaxPieces = UDestructUserSettings::Get()->MaxDebrisPieces;
    const double Now = FPlatformTime::Seconds();
    if (bBench) {
        BenchFrameMs.Add(static_cast<float>((Now - LastRealTime) * 1e3));
        double Sim = 0;
        for (ADestructBuilding* B : Buildings()) Sim += B->LastSimMs;
        BenchSimMs.Add(static_cast<float>(Sim));
        if (Now >= BenchUntil) FinishBench();
    }
    LastRealTime = Now;
    if (Now < WalkUntil)
        if (APlayerController* PC = GetWorld()->GetFirstPlayerController())
            if (APawn* P = PC->GetPawn()) P->AddMovementInput(WalkDir);
    RunCommands();
}

void ADestructGameMode::RunCommands() {
    const double Now = FPlatformTime::Seconds();
    while (Next < Script.Num()) {
        if (bTravelling) return;  // the rest runs on the next map
        if (bBench && !bBenchAsync) return;
        if (Now < WaitUntil) {
            if (WaitFor == EWait::Time) return;
            if (WaitFor == EWait::Rest) {
                bool bAllRest = true;
                for (ADestructBuilding* B : Buildings()) bAllRest &= B->IsAtRest();
                if (!bAllRest) return;
                const ADestructDebris* D = ADestructDebris::Get(GetWorld());
                UE_LOG(LogDestructScript, Log, TEXT("DcScript: all buildings at rest; %s"),
                       D ? *D->Describe() : TEXT("no debris"));
            } else if (WaitFor == EWait::Record) {
                if (GIsDumpingMovie > 0) return;
                FApp::SetUseFixedTimeStep(false);
                UE_LOG(LogDestructScript, Log, TEXT("DcScript: recording done"));
            } else if (WaitFor == EWait::City) {
                const ADestructCity* City = ADestructCity::Get(GetWorld());
                if (City && City->IsDesigning()) return;
                UE_LOG(LogDestructScript, Log, TEXT("DcScript: city buildings designed; %d live"), City ? City->LiveCount() : 0);
            } else if (WaitFor == EWait::Shaders) {
                if (GShaderCompilingManager && GShaderCompilingManager->GetNumRemainingJobs() > 0) return;
                UE_LOG(LogDestructScript, Log, TEXT("DcScript: shaders compiled"));
            } else if (!bReportAnswered) {
                return;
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
    } else if (Cmd == TEXT("citywait") && A.Num() == 2) {  // until the city's breakable buildings wanted are live
        WaitUntil = Now + F(1);
        WaitFor = EWait::City;
    } else if (Cmd == TEXT("waitshaders") && A.Num() == 2) {
        WaitUntil = Now + F(1);
        WaitFor = EWait::Shaders;
    } else if (Cmd == TEXT("walk") && A.Num() == 4 && Player) {
        Player->SetFlying(false);
        WalkDir = FVector(F(1), F(2), 0.0).GetSafeNormal();
        WalkUntil = WaitUntil = Now + F(3);
    } else if (Cmd == TEXT("cam") && A.Num() == 6 && Player && PC) {
        Player->SetFlying(true);
        Player->SetActorLocation(FVector(F(1), F(2), F(3)) * 100.0);
        // Still, wherever it was going (a blast may have thrown it).
        if (UCharacterMovementComponent* Move = Player->GetCharacterMovement()) Move->StopMovementImmediately();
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
    } else if (Cmd == TEXT("cutbeam") && A.Num() == 6) {
        const TArray<ADestructBuilding*> Bs = Buildings();
        const int32 BI = FCString::Atoi(*A[1]);
        if (!Bs.IsValidIndex(BI)) return false;
        const int32 M = Bs[BI]->Beam(FCString::Atoi(*A[2]), FCString::Atoi(*A[3]), FCString::Atoi(*A[4]), A[5] == TEXT("j"));
        if (M == INDEX_NONE) return false;
        Bs[BI]->SetMemberRemaining(M, 0.0);
    } else if (Cmd == TEXT("slabs") && A.Num() == 2) {
        const TArray<ADestructBuilding*> Bs = Buildings();
        const int32 BI = FCString::Atoi(*A[1]);
        if (!Bs.IsValidIndex(BI)) return false;
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: slabs %d: %s"), BI, *Bs[BI]->DescribeSlabs());
    } else if (Cmd == TEXT("cutrange") && A.Num() == 8) {
        // cutrange B I0 I1 J0 J1 S0 S1: cut every member Column(I, J, S) finds, I0 <= I <= I1 and so on.
        const TArray<ADestructBuilding*> Bs = Buildings();
        const int32 BI = FCString::Atoi(*A[1]);
        if (!Bs.IsValidIndex(BI)) return false;
        int32 Cut = 0;
        for (int32 S = FCString::Atoi(*A[6]); S <= FCString::Atoi(*A[7]); ++S)
            for (int32 I = FCString::Atoi(*A[2]); I <= FCString::Atoi(*A[3]); ++I)
                for (int32 J = FCString::Atoi(*A[4]); J <= FCString::Atoi(*A[5]); ++J)
                    if (const int32 M = Bs[BI]->Column(I, J, S); M != INDEX_NONE) {
                        Bs[BI]->SetMemberRemaining(M, 0.0);
                        ++Cut;
                    }
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: cut %d members"), Cut);
        if (Cut == 0) return false;
    } else if (Cmd == TEXT("aim") && A.Num() == 5 && Player) {
        const TArray<ADestructBuilding*> Bs = Buildings();
        const int32 BI = FCString::Atoi(*A[1]);
        if (!Bs.IsValidIndex(BI)) return false;
        const int32 M = Bs[BI]->Column(FCString::Atoi(*A[2]), FCString::Atoi(*A[3]), FCString::Atoi(*A[4]));
        if (M == INDEX_NONE) return false;
        const FVector At = Bs[BI]->MemberCentre(M);
        Player->LookAt(At);
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: aiming at member %d, (%.1f, %.1f, %.1f) m"), M, At.X / 100, At.Y / 100,
               At.Z / 100);
    } else if (Cmd == TEXT("use") && A.Num() == 2 && Player) {
        Player->BeginUse();
        UsingPlayer = Player;
        WaitUntil = Now + F(1);
    } else if (Cmd == TEXT("hold") && A.Num() == 2 && Player) {
        // hold 1|0: start or stop using the tool, and go straight on (to take screenshots while it works).
        if (FCString::Atoi(*A[1]) != 0) Player->BeginUse();
        else Player->EndUse();
    } else if (Cmd == TEXT("held") && Player) {
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: held: %s"), *Player->ReportHeld());
    } else if (Cmd == TEXT("alt") && Player) {
        Player->AltUse();
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: tool status: %s"), *Player->ToolStatus);
    } else if (Cmd == TEXT("exec") && A.Num() >= 2 && PC) {
        PC->ConsoleCommand(FString::Join(TArrayView<const FString>(A).RightChop(1), TEXT(" ")));
    } else if (Cmd == TEXT("target") && Player) {
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: target: %s"), *Player->DescribeTarget());
    } else if (Cmd == TEXT("crane") && A.Num() >= 2) {
        // crane deliver X Y YAW (m, degrees) | crane place X Y YAW BOOM CABLE (rigged; degrees, m) |
        // crane rig B LEVEL COLUMN ROW (that column's outward face) | crane enter |
        // crane exit | crane remove | crane throttle|steer|slew|luff|hoist|handbrake V (held, through the cab when the
        // player is in it) | crane haul|drop|outriggers 0/1
        ADestructCrane* Crane = ADestructCrane::Get(GetWorld(), true);
        if (!Crane) return false;
        const FString& Sub = A[1];
        const double BallKg = Player ? Player->ToolChoice(EDestructTool::WreckingBall).MassKg : Crane->BallMass();
        FString Why;
        if (Sub == TEXT("deliver") && A.Num() == 5) {
            Why = Crane->Deliver(FVector(F(2), F(3), 0.0) * 100.0, F(4), BallKg);
        } else if (Sub == TEXT("place") && A.Num() == 7) {
            Why = Crane->PlaceRigged(FVector(F(2), F(3), 0.0) * 100.0, F(4), F(5), F(6), BallKg);
        } else if (Sub == TEXT("rig") && A.Num() == 6) {
            const TArray<ADestructBuilding*> Bs = Buildings();
            const int32 BI = FCString::Atoi(*A[2]);
            if (!Bs.IsValidIndex(BI)) return false;
            const int32 M = Bs[BI]->Column(FCString::Atoi(*A[3]), FCString::Atoi(*A[4]), FCString::Atoi(*A[5]));
            if (M == INDEX_NONE) return false;
            // The column's face toward the outside of the building, across the ground.
            const FVector At = Bs[BI]->MemberCentre(M);
            FVector Out = At - Bs[BI]->GetComponentsBoundingBox().GetCenter();
            Out.Z = 0;
            Out = FMath::Abs(Out.X) >= FMath::Abs(Out.Y) ? FVector(FMath::Sign(Out.X), 0, 0) : FVector(0, FMath::Sign(Out.Y), 0);
            Why = Crane->Rig(At + Out * 20.0, Out, BallKg);
        } else if (Sub == TEXT("enter") && Player) {
            if (!Player->EnterCrane()) Why = TEXT("no crane within 8 m");
        } else if (Sub == TEXT("exit") && Player) {
            Player->ExitCrane();
        } else if (Sub == TEXT("remove")) {
            Crane->Remove();
        } else if (A.Num() == 3 && Player && Player->bInCrane && Player->HoldCraneControl(Sub, static_cast<float>(F(2)))) {
        } else if (A.Num() == 3 && Sub == TEXT("throttle")) {
            Crane->SetDrive(static_cast<float>(F(2)), 0, false);
        } else if (A.Num() == 3 && Sub == TEXT("slew")) {
            Crane->SetSlew(static_cast<float>(F(2)));
        } else if (A.Num() == 3 && Sub == TEXT("luff")) {
            Crane->SetLuff(static_cast<float>(F(2)));
        } else if (A.Num() == 3 && Sub == TEXT("hoist")) {
            Crane->SetHoist(static_cast<float>(F(2)));
        } else if (A.Num() == 3 && Sub == TEXT("haul")) {
            Crane->SetHauling(F(2) != 0);
        } else if (A.Num() == 3 && Sub == TEXT("drop")) {
            Crane->SetDropping(F(2) != 0);
        } else if (A.Num() == 3 && Sub == TEXT("outriggers")) {
            Crane->SetOutriggers(F(2) != 0);
        } else {
            return false;
        }
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: crane: %s"), Why.IsEmpty() ? *Crane->Describe() : *Why);
    } else if (Cmd == TEXT("craneinfo")) {
        const ADestructCrane* Crane = ADestructCrane::Get(GetWorld());
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: crane: %s"), Crane ? *Crane->Describe() : TEXT("none"));
    } else if (Cmd == TEXT("car") && A.Num() >= 2) {
        // car spawn KIND X Y YAW (sedan, truck, tanker or bus; m, degrees) | car crash KIND B I J STOREY (standing 6 m
        // off that column's outward face, facing it) | car launch KMH (rolling along its facing) | car payload GROUP
        // KG | car enter | car exit | car remove | car throttle|steer|handbrake V (held, through the driver's seat when
        // the player is in it). The car is the player's, else the last one spawned.
        const FString& Sub = A[1];
        // (or, failing that, the last one the spawn menu put down)
        ADestructVehicle* Car = Player && Player->CurrentVehicle() ? Player->CurrentVehicle() : LastCar.Get();
        if (!Car)
            if (const UDestructSpawner* Sp = UDestructSpawner::Get(this)) Car = Sp->LastVehicle();
        FString Why;
        if (Sub == TEXT("spawn") && A.Num() == 6) {
            Car = ADestructVehicle::Spawn(GetWorld(), A[2], FVector(F(3), F(4), 0.0) * 100.0, F(5), Why);
            if (Car) LastCar = Car;
        } else if (Sub == TEXT("crash") && A.Num() == 7) {
            const TArray<ADestructBuilding*> Bs = Buildings();
            const int32 BI = FCString::Atoi(*A[3]);
            if (!Bs.IsValidIndex(BI)) return false;
            const int32 M = Bs[BI]->Column(FCString::Atoi(*A[4]), FCString::Atoi(*A[5]), FCString::Atoi(*A[6]));
            if (M == INDEX_NONE) return false;
            // The column's face toward the outside of the building, across the ground (as for crane rig).
            const FVector At = Bs[BI]->MemberCentre(M);
            FVector Out = At - Bs[BI]->GetComponentsBoundingBox().GetCenter();
            Out.Z = 0;
            Out = FMath::Abs(Out.X) >= FMath::Abs(Out.Y) ? FVector(FMath::Sign(Out.X), 0, 0) : FVector(0, FMath::Sign(Out.Y), 0);
            const FString Kind = A[2];
            const dc::softbody::VehicleSpec Probe = Kind == TEXT("truck") ? dc::softbody::truck()
                                                    : Kind == TEXT("bus") ? dc::softbody::bus()
                                                                          : dc::softbody::sedan();
            const FVector Ground = FVector(At.X, At.Y, 0.0) + Out * (Probe.length * 50.0 + 650.0);
            Car = ADestructVehicle::Spawn(GetWorld(), Kind, Ground, FMath::RadiansToDegrees(FMath::Atan2(-Out.Y, -Out.X)), Why);
            if (Car) {
                LastCar = Car;
                Car->SetTarget(Bs[BI], M);
            }
        } else if (Sub == TEXT("enter") && Player) {
            // The car the commands drive, or, with none yet, the nearest within 5 m as G takes it.
            if (!Player->EnterVehicle(Car)) Why = Car ? TEXT("couldn't get in") : TEXT("no car within 5 m");
            else LastCar = Player->CurrentVehicle();
        } else if (!Car) {
            Why = TEXT("no car");
        } else if (Sub == TEXT("launch") && A.Num() == 3) {
            Car->Launch(F(2));
        } else if (Sub == TEXT("payload") && A.Num() == 4) {
            Car->SetPayload(FCString::Atoi(*A[2]), F(3));
        } else if (Sub == TEXT("exit") && Player) {
            Player->ExitVehicle();
        } else if (Sub == TEXT("remove")) {
            if (Player && Player->CurrentVehicle() == Car) Player->ExitVehicle();
            Car->Remove();
            Car = nullptr;
            Why = TEXT("removed");
        } else if (A.Num() == 3 && Player && Player->CurrentVehicle() == Car && Player->HoldCraneControl(Sub, static_cast<float>(F(2)))) {
        } else if (A.Num() == 3 && Sub == TEXT("throttle")) {
            Car->SetDrive(static_cast<float>(F(2)), 0, false);
        } else {
            return false;
        }
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: car: %s"), !Why.IsEmpty() || !Car ? *Why : *Car->Describe());
    } else if (Cmd == TEXT("carinfo")) {
        // carinfo: the player's car, else the last one spawned (as the car commands take it); carinfo all: every car.
        ADestructVehicle* Current = Player && Player->CurrentVehicle() ? Player->CurrentVehicle() : LastCar.Get();
        if (!Current)
            if (const UDestructSpawner* Sp = UDestructSpawner::Get(this)) Current = Sp->LastVehicle();
        TArray<ADestructVehicle*> Cars = ADestructVehicle::All(GetWorld());
        if (A.Num() < 2) Cars = Current ? TArray<ADestructVehicle*>{Current} : TArray<ADestructVehicle*>{};
        for (const ADestructVehicle* V : Cars) UE_LOG(LogDestructScript, Log, TEXT("DcScript: car: %s"), *V->Describe());
        if (Cars.IsEmpty()) UE_LOG(LogDestructScript, Log, TEXT("DcScript: car: none"));
    } else if (Cmd == TEXT("tool") && A.Num() == 2 && Player) {
        Player->SelectTool(FCString::Atoi(*A[1]) - 1);
    } else if (Cmd == TEXT("c4delay") && A.Num() == 2 && Player) {
        const int32 Step = DetonatorDelaysMs().Find(FCString::Atoi(*A[1]));
        if (Step == INDEX_NONE) return false;
        Player->SetC4Delay(Step);
    } else if (Cmd == TEXT("toolset") && A.Num() == 2 && Player) {
        const int32 N = FCString::Atoi(*A[1]);
        if (!DestructToolOptions(Player->Tool).IsValidIndex(N - 1)) return false;
        Player->SetToolOption(N - 1);
    } else if (Cmd == TEXT("inspect") && A.Num() == 2 && Player) {
        Player->SetInspect(FCString::Atoi(*A[1]) != 0);
    } else if (Cmd == TEXT("slomo") && A.Num() == 2) {
        UGameplayStatics::SetGlobalTimeDilation(this, static_cast<float>(F(1)));
    } else if (Cmd == TEXT("bench") && (A.Num() == 3 || (A.Num() == 4 && A[3] == TEXT("async")))) {
        if (bBench) FinishBench();
        bBench = true;
        bBenchAsync = A.Num() == 4;
        BenchUntil = Now + F(1);
        BenchName = A[2];
        BenchFrameMs.Reset();
        BenchSimMs.Reset();
        // Marks for tools/csv_summary.py --benches, when a CSV capture runs across the bench.
        CSV_EVENT_GLOBAL(TEXT("bench %s start"), *BenchName);
    } else if (Cmd == TEXT("report") && A.Num() == 2) {
        if (FCString::Atoi(*A[1]))
            OpenReportDialog();
        else
            CloseReportDialog();
    } else if (Cmd == TEXT("debris") && (A.Num() == 4 || A.Num() == 5)) {
        // debris N X Y [KG]: the test pile at (X, Y) m, its pieces KG each (100).
        const TArray<ADestructBuilding*> Bs = Buildings();
        if (Bs.Num() == 0) return false;
        Bs[0]->DropTestDebris(FCString::Atoi(*A[1]), FVector(F(2), F(3), 0) * 100.0, A.Num() == 5 ? F(4) : 100.0);
        const ADestructDebris* D = ADestructDebris::Get(GetWorld());
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: %d debris pieces"), D ? D->NumPieces() : 0);
    } else if (Cmd == TEXT("debrisat") && A.Num() == 5) {
        // debrisat N DX DY DZ: the test pile with its lowest layer 2 m above a point relative to the first
        // building's position (m), e.g. on its roof.
        const TArray<ADestructBuilding*> Bs = Buildings();
        if (Bs.Num() == 0) return false;
        Bs[0]->DropTestDebris(FCString::Atoi(*A[1]), Bs[0]->GetActorLocation() + FVector(F(2), F(3), F(4)) * 100.0);
        const ADestructDebris* D = ADestructDebris::Get(GetWorld());
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: %d debris pieces"), D ? D->NumPieces() : 0);
    } else if (Cmd == TEXT("record") && A.Num() == 3) {
        // record SECONDS FPS: every frame of the next SECONDS of game time, as MovieFrame*.png in
        // Saved/Screenshots/<platform>, with game time stepped 1/FPS per frame however long frames take.
        const double Fps = FMath::Clamp(F(2), 1.0, 240.0);
        FApp::SetFixedDeltaTime(1.0 / Fps);
        FApp::SetUseFixedTimeStep(true);
        GIsDumpingMovie = FMath::Max(1, FMath::RoundToInt(F(1) * Fps));
        WaitFor = EWait::Record;
        WaitUntil = Now + 3600.0;
    } else if (Cmd == TEXT("debrisawake")) {
        if (const ADestructDebris* D = ADestructDebris::Get(GetWorld())) {
            TArray<FString> Lines;
            D->DescribeAwake(FMath::Max(1, static_cast<int32>(F(1)))).ParseIntoArrayLines(Lines);
            for (const FString& L : Lines) UE_LOG(LogDestructScript, Log, TEXT("DcScript:   %s"), *L);
        }
    } else if (Cmd == TEXT("debrisfar") && A.Num() == 4) {
        // debrisfar B R N: pieces further than R m across the ground from building B's centre, N of them listed.
        const TArray<ADestructBuilding*> Bs = Buildings();
        const int32 I = FCString::Atoi(*A[1]);
        if (const ADestructDebris* D = ADestructDebris::Get(GetWorld()); D && Bs.IsValidIndex(I)) {
            TArray<FString> Lines;
            D->DescribeFar(Bs[I]->GetActorLocation(), F(2), FMath::Max(0, FCString::Atoi(*A[3]))).ParseIntoArrayLines(Lines);
            for (const FString& L : Lines) UE_LOG(LogDestructScript, Log, TEXT("DcScript:   %s"), *L);
        }
    } else if (Cmd == TEXT("spread") && A.Num() == 3) {
        // spread B R: where building B's mass is, off its centre (m, world axes): the frame's, the debris pieces'
        // within R m across the ground of it, and both together.
        const TArray<ADestructBuilding*> Bs = Buildings();
        const int32 I = FCString::Atoi(*A[1]);
        if (!Bs.IsValidIndex(I)) return false;
        const FVector O = Bs[I]->GetActorLocation();
        FVector FC, DC = O;
        const double FKg = Bs[I]->FrameMassCentre(FC);
        double DKg = 0;
        int32 Pieces = 0;
        if (const ADestructDebris* D = ADestructDebris::Get(GetWorld())) Pieces = D->MassNear(O, F(2), DKg, DC);
        const double All = FMath::Max(FKg + DKg, 1e-9);
        const FVector C = ((FC - O) * FKg + (DC - O) * DKg) / All / 100.0;
        const FVector FO = (FC - O) / 100.0, DO = (DC - O) / 100.0;
        UE_LOG(LogDestructScript, Log,
               TEXT("DcScript: spread %d: frame %.0f t at (%.1f, %.1f, %.1f) m; %d debris pieces, %.0f t at (%.1f, %.1f, %.1f) m; "
                    "all %.0f t at (%.1f, %.1f, %.1f) m"),
               I, FKg / 1e3, FO.X, FO.Y, FO.Z, Pieces, DKg / 1e3, DO.X, DO.Y, DO.Z, All / 1e3, C.X, C.Y, C.Z);
    } else if (Cmd == TEXT("debrisinfo")) {
        const ADestructDebris* D = ADestructDebris::Get(GetWorld());
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: %s"), D ? *D->Describe() : TEXT("no debris"));
        const TArray<ADestructBuilding*> Bs = Buildings();
        for (int32 I = 0; I < Bs.Num(); ++I)
            UE_LOG(LogDestructScript, Log, TEXT("DcScript:   building %d: %s"), I, *Bs[I]->DescribeMotion());
    } else if (Cmd == TEXT("dust")) {  // dust boxes and rubble (DestructDust.cpp)
        const ADestructEffects* FX = ADestructEffects::Get(GetWorld());
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: dust: %s"), FX ? *FX->DescribeDust() : TEXT("no effects"));
    } else if (Cmd == TEXT("firefx")) {  // the fires' flames, lights and smoke plumes (DestructFireFX.cpp)
        const ADestructEffects* FX = ADestructEffects::Get(GetWorld());
        TArray<FString> Lines;
        (FX ? FX->DescribeFires() : FString(TEXT("no effects"))).ParseIntoArrayLines(Lines);
        for (const FString& L : Lines) UE_LOG(LogDestructScript, Log, TEXT("DcScript: %s"), *L);
    } else if (Cmd == TEXT("sendreport") && A.Num() >= 3) {
        const FString Note = FString::Join(TArrayView<const FString>(A).RightChop(2), TEXT(" "));
        bReportAnswered = false;
        WaitUntil = Now + F(1);
        WaitFor = EWait::Report;
        TWeakObjectPtr<ADestructGameMode> Weak(this);
        DestructReports::SendProblemReport(Note, GameStateForReport(), [Weak](bool bSent) {
            UE_LOG(LogDestructScript, Log, TEXT("DcScript: report %s"), bSent ? TEXT("sent") : TEXT("not sent (queued or reports off)"));
            if (ADestructGameMode* Self = Weak.Get()) Self->bReportAnswered = true;
        });
    } else if (Cmd.StartsWith(TEXT("boat"))) {  // the boat in the test basin (DestructBoat.h)
        if (!ADestructBoat::RunCommand(GetWorld(), A)) return false;
    } else if (Cmd.StartsWith(TEXT("fire"))) {  // a building on fire (DestructFire.h)
        if (!UDestructFire::RunCommand(GetWorld(), A, Buildings())) return false;
    } else if (Cmd == TEXT("playset") || Cmd.StartsWith(TEXT("fuel")) || Cmd == TEXT("lpgtank") || Cmd == TEXT("aimtank")) {
        return RunFuel(A, Player);
    } else if (Cmd == TEXT("ui") && A.Num() >= 2) {
        return RunUi(A);
    } else if (Cmd.StartsWith(TEXT("archetype"))) {  // buildings from map records (DestructBuilding.h)
        if (!ADestructBuilding::RunCommand(GetWorld(), A)) return false;
    } else if (Cmd.StartsWith(TEXT("city")) && Cmd != TEXT("city")) {  // breakable city buildings (DestructCity.h)
        if (!ADestructCity::RunCommand(GetWorld(), A)) return false;
    } else if (Cmd == TEXT("city")) {
        const ADestructCity* City = ADestructCity::Get(GetWorld());
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: %s"), City ? *City->Describe(Player) : TEXT("city none"));
    } else if (Cmd == TEXT("floor") && A.Num() == 3) {
        const ADestructCity* City = ADestructCity::Get(GetWorld());
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: %s"), City ? *City->FloorAt(F(1), F(2)) : TEXT("city none"));
    } else if (Cmd == TEXT("quit")) {
        if (PC) PC->ConsoleCommand(TEXT("quit"));
    } else {
        return false;
    }
    return true;
}

bool ADestructGameMode::RunFuel(const TArray<FString>& A, ADestructCharacter* Player) {
    // Fuel (docs/fuel.md): tanks, spills and fires, for scripted tests. Positions in m, Unreal axes.
    const FString& Cmd = A[0];
    auto F = [&A](int32 I) { return A.IsValidIndex(I) ? FCString::Atod(*A[I]) : 0.0; };
    if (Cmd == TEXT("fuelwind") && A.Num() == 3) {
        // fuelwind SPEED TOWARD_YAW: the world's one wind (dc.Wind.Speed, dc.Wind.Direction), which the fuel world
        // follows; it doesn't make the fuel world, whose clock starts with its first fuel.
        ADestructFuel::SetWorldWind(F(1), F(2));
        return true;
    }
    ADestructFuel* Fuel = ADestructFuel::Get(GetWorld(), true);
    if (!Fuel) return false;
    dc::fuel::ProductId P = dc::fuel::ProductId::Gasoline;
    auto Ground = [&](double X, double Y) {
        const FVector At(X * 100.0, Y * 100.0, 0.0);
        return FVector(At.X, At.Y, Fuel->GroundZ(At));
    };
    if (Cmd == TEXT("playset")) {
        PlacePlaySet(GetWorld());
    } else if (Cmd == TEXT("fueltank") && A.Num() == 7 && ADestructFuel::ParseProduct(A[1], P)) {
        // fueltank PRODUCT X Y DIAMETER HEIGHT FILL: a storage tank standing on the ground.
        Fuel->AddStorageTank(P, Ground(F(2), F(3)), F(4), F(5), F(6));
    } else if (Cmd == TEXT("lpgtank") && A.Num() == 8 && ADestructFuel::ParseProduct(A[1], P)) {
        // lpgtank PRODUCT X Y LENGTH DIAMETER FILL YAW: a pressure tank on saddles 0.6 m high.
        Fuel->AddPressureTank(P, Ground(F(2), F(3)) + FVector(0, 0, 100.0 * (0.5 * F(5) + 0.6)), F(4), F(5), F(6), F(7));
    } else if (Cmd == TEXT("fueltanker") && A.Num() == 6 && ADestructFuel::ParseProduct(A[1], P)) {
        // fueltanker PRODUCT X Y YAW FILL: a road tanker (an LPG truck with a liquefied gas) standing there, loaded;
        // the car commands drive it.
        FString Why;
        ADestructVehicle* V = ADestructVehicle::Spawn(GetWorld(), TEXT("tanker"), Ground(F(2), F(3)), F(4), Why);
        if (!V) {
            UE_LOG(LogDestructScript, Log, TEXT("DcScript: no tanker: %s"), *Why);
            return false;
        }
        LastCar = V;
        if (Fuel->AddVehicleTank(V, P, F(5)) == INDEX_NONE) return false;
    } else if (Cmd == TEXT("fuelload") && A.Num() == 3 && ADestructFuel::ParseProduct(A[1], P)) {
        // fuelload PRODUCT FILL: the car the car commands drive, if it is a tanker, loaded.
        ADestructVehicle* V = Player && Player->CurrentVehicle() ? Player->CurrentVehicle() : LastCar.Get();
        if (!V || Fuel->AddVehicleTank(V, P, F(2)) == INDEX_NONE) return false;
    } else if (Cmd == TEXT("aimtank") && A.Num() == 3 && Player) {
        // aimtank TANK HEIGHT: look at the tank's shell HEIGHT m above its bottom, on the near side.
        const int32 T = FCString::Atoi(*A[1]);
        if (T < 0 || T >= Fuel->NumTanks()) return false;
        const FVector At = Fuel->TankShellPoint(T, F(2), Player->GetPawnViewLocation());
        Player->LookAt(At);
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: aiming at tank %d, (%.1f, %.1f, %.1f) m"), T, At.X / 100, At.Y / 100,
               At.Z / 100);
    } else if (Cmd == TEXT("fuelpour") && A.Num() == 5 && ADestructFuel::ParseProduct(A[1], P)) {
        Fuel->Pour(P, Ground(F(2), F(3)), F(4));  // fuelpour PRODUCT X Y M3
    } else if (Cmd == TEXT("fuelignite") && A.Num() == 4) {
        Fuel->Ignite(FVector(F(1), F(2), F(3)) * 100.0, 0.5);  // fuelignite X Y Z: a burning match
    } else if (Cmd == TEXT("fuelstep") && A.Num() == 2) {
        Fuel->Advance(F(1));  // fuelstep SECONDS: the fuel world that much further at once
    } else if (Cmd == TEXT("fuelwatch") && A.Num() == 5) {
        // fuelwatch BUILDING I J STOREY: log that column's steel temperature with fuelinfo.
        const TArray<ADestructBuilding*> Bs = Buildings();
        const int32 BI = FCString::Atoi(*A[1]);
        if (!Bs.IsValidIndex(BI)) return false;
        const int32 M = Bs[BI]->Column(FCString::Atoi(*A[2]), FCString::Atoi(*A[3]), FCString::Atoi(*A[4]));
        if (M == INDEX_NONE) return false;
        Fuel->Watch(Bs[BI], M);
    } else if (Cmd == TEXT("fuelinfo")) {
        UE_LOG(LogDestructScript, Log, TEXT("DcScript: %s"), *Fuel->Describe());
    } else {
        return false;
    }
    return true;
}

void ADestructGameMode::FinishBench() {
    CSV_EVENT_GLOBAL(TEXT("bench %s end"), *BenchName);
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

// ---- The menu flow (docs/ui.md)

ADestructHUD* ADestructGameMode::Hud() const {
    const APlayerController* PC = GetWorld()->GetFirstPlayerController();
    return PC ? Cast<ADestructHUD>(PC->GetHUD()) : nullptr;
}

TArray<FDestructMapEntry> ADestructGameMode::Maps() {
    TArray<FDestructMapEntry> Out;
    Out.Add({kTestBlockId, TEXT("Test block"),
             TEXT("The proving ground: test buildings in steel, concrete and masonry on an open lot, made in code."), false});
    for (const FDestructMapInfo& M : ADestructCity::ListMaps())
        Out.Add({M.Id, M.Name,
                 FString::Printf(TEXT("%s: %.2f km\u00B2, %d buildings, made from open map data."), *M.Area, M.AreaKm2,
                                 M.Buildings),
                 true});
    return Out;
}

void ADestructGameMode::StartLevel() {
    const bool bMenu = GDcNextStart == EDcStart::Unset ? Script.Num() == 0 || FParse::Param(FCommandLine::Get(), TEXT("DcMenu"))
                                                       : GDcNextStart == EDcStart::Menu;
    GDcNextStart = EDcStart::Play;  // any later change of map (a map card, a city map opening) goes straight to play
    UDestructUserSettings::Get()->ApplyToGame(GetWorld());
    ADestructHUD* H = Hud();
    if (bMenu) {
        StartAttract();
        if (H) H->ShowScreen(EDestructScreen::Main);
    } else if (H) {
        H->ShowScreen(EDestructScreen::None);
    }
    UE_LOG(LogDestructScript, Log, TEXT("DcUI: %s starts %s"), *UWorld::RemovePIEPrefix(GetWorld()->GetMapName()),
           bMenu ? TEXT("at the main menu") : TEXT("in play"));
}

void ADestructGameMode::StartAttract() {
    APlayerController* PC = GetWorld()->GetFirstPlayerController();
    if (!PC) return;
    // A slow orbit round the buildings, from about their roofs.
    FBox Box(ForceInit);
    double Tallest = 0;
    for (const ADestructBuilding* B : Buildings()) {
        Box += B->GetActorLocation();
        Tallest = FMath::Max(Tallest, B->Floors * 350.0);
    }
    if (!Box.IsValid) Box = FBox(FVector(-3000, -3000, 0), FVector(3000, 3000, 0));
    AttractCentre = Box.GetCenter() + FVector(0, 0, Tallest * 0.35);
    AttractRadius = FMath::Clamp(Box.GetExtent().Size2D() + 6000.0, 6000.0, 50000.0);
    AttractHeight = FMath::Max(Tallest * 0.9, 2500.0);
    AttractAngle = FMath::DegreesToRadians(-135.0);
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    ACameraActor* Cam = GetWorld()->SpawnActor<ACameraActor>(ACameraActor::StaticClass(), FTransform::Identity, Params);
    if (!Cam) return;
    Cam->GetCameraComponent()->SetFieldOfView(60.f);
    Cam->GetCameraComponent()->SetConstraintAspectRatio(false);
    AttractCamera = Cam;
    bAttract = true;
    TickAttract(0.f);
    PC->SetViewTarget(Cam);
}

void ADestructGameMode::TickAttract(float DeltaSeconds) {
    ACameraActor* Cam = AttractCamera.Get();
    if (!Cam) return;
    AttractAngle += DeltaSeconds * 0.04;  // a turn in about two and a half minutes
    const FVector At =
        AttractCentre + FVector(FMath::Cos(AttractAngle) * AttractRadius, FMath::Sin(AttractAngle) * AttractRadius, AttractHeight);
    Cam->SetActorLocationAndRotation(At, (AttractCentre - At).Rotation());
}

void ADestructGameMode::StartPlaying() {
    bAttract = false;
    if (APlayerController* PC = GetWorld()->GetFirstPlayerController())
        if (APawn* P = PC->GetPawn()) PC->SetViewTarget(P);
    if (ACameraActor* Cam = AttractCamera.Get()) Cam->Destroy();
    AttractCamera.Reset();
    if (ADestructHUD* H = Hud()) H->ShowScreen(EDestructScreen::None);
    UE_LOG(LogDestructScript, Log, TEXT("DcUI: playing %s"), *UWorld::RemovePIEPrefix(GetWorld()->GetMapName()));
}

void ADestructGameMode::Play() {
    if (ADestructCity::Get(GetWorld())) {  // a city behind the menu (the game started with -DcMap=): that one
        StartPlaying();
        return;
    }
    const FString Last = UDestructUserSettings::Get()->LastMap;
    for (const FDestructMapEntry& M : Maps())
        if (M.bCity && M.Id == Last) {
            PlayMap(Last);
            return;
        }
    StartPlaying();  // the map on screen
}

void ADestructGameMode::PlayMap(const FString& Id) {
    UDestructUserSettings* S = UDestructUserSettings::Get();
    if (S->LastMap != Id) {
        S->LastMap = Id;
        S->SaveSettings();
    }
    const ADestructCity* City = ADestructCity::Get(GetWorld());
    const bool bHere = City ? City->Info.Id == Id : Id == kTestBlockId && UWorld::RemovePIEPrefix(GetWorld()->GetMapName()) == kTestBlockId;
    if (bHere && bAttract) {  // on screen behind the menu and untouched: no need to load it again
        StartPlaying();
        return;
    }
    GDcNextStart = EDcStart::Play;
    if (Id == kTestBlockId) {
        Travel(kTestBlock);
        return;
    }
    for (const FDestructMapInfo& M : ADestructCity::ListMaps())
        if (M.Id == Id) {
            UGameplayStatics::SetGamePaused(this, false);
            UE_LOG(LogDestructScript, Log, TEXT("DcUI: opening city map %s"), *Id);
            ADestructCity::OpenMap(this, Id);
            StartPlaying();  // if its loader builds it in this world rather than opening a level
            return;
        }
    if (ADestructHUD* H = Hud()) H->Notice(FString::Printf(TEXT("There's no map called %s"), *Id));
}

void ADestructGameMode::BackToMenu() {
    GDcNextStart = EDcStart::Menu;
    Travel(kTestBlock);
}

void ADestructGameMode::Travel(const FString& Map) {
    UGameplayStatics::SetGamePaused(this, false);
    bTravelling = true;
    UE_LOG(LogDestructScript, Log, TEXT("DcUI: opening %s"), *Map);
    UGameplayStatics::OpenLevel(this, FName(*Map));
}

void ADestructGameMode::QuitGame() {
    UKismetSystemLibrary::QuitGame(this, GetWorld()->GetFirstPlayerController(), EQuitPreference::Quit, false);
}

bool ADestructGameMode::RunUi(const TArray<FString>& A) {
    ADestructHUD* H = Hud();
    APlayerController* PC = GetWorld()->GetFirstPlayerController();
    ADestructCharacter* Player = PC ? Cast<ADestructCharacter>(PC->GetPawn()) : nullptr;
    UDestructUserSettings* Settings = UDestructUserSettings::Get();
    const FString& Sub = A[1];
    const FString Rest = FString::Join(TArrayView<const FString>(A).RightChop(2), TEXT(" "));
    auto Num = [&A](int32 I) { return A.IsValidIndex(I) ? FCString::Atod(*A[I]) : 0.0; };
    auto Fail = [](const FString& Why) {
        UE_LOG(LogDestructScript, Warning, TEXT("DcUI: %s"), *Why);
        return false;
    };
    if (!H) return Fail(TEXT("no HUD"));
    FString Why;
    if (Sub == TEXT("state")) {
        UE_LOG(LogDestructScript, Log, TEXT("DcUI: %s"), *H->Describe());
    } else if (Sub == TEXT("hint")) {  // the HUD's hint line, and the view mode (F1-F5 mustn't change it)
        const UGameViewportClient* VC = GetWorld()->GetGameViewport();
        const int32 Mode = VC ? VC->ViewModeIndex : -1;
        UE_LOG(LogDestructScript, Log, TEXT("DcUI: hint \"%s\", view mode %s"), *H->HudText().Hint,
               Mode == VMI_Lit ? TEXT("lit") : Mode == VMI_Wireframe || Mode == VMI_BrushWireframe ? TEXT("wireframe")
                                                                                           : *FString::FromInt(Mode));
    } else if (Sub == TEXT("menu") && A.Num() == 3) {
        EDestructScreen S;
        if (!ADestructHUD::ScreenFromName(A[2], S)) return Fail(FString::Printf(TEXT("no screen called %s"), *A[2]));
        H->ShowScreen(S);
    } else if ((Sub == TEXT("press") || Sub == TEXT("click")) && !Rest.IsEmpty()) {
        const bool bPress = Sub == TEXT("press");
        if (!(bPress ? H->Press(Rest, Why) : H->Click(Rest, Why)))
            return Fail(FString::Printf(TEXT("can't %s '%s': %s"), *Sub, *Rest, *Why));
        UE_LOG(LogDestructScript, Log, TEXT("DcUI: %s '%s'"), bPress ? TEXT("pressed") : TEXT("clicked"), *Rest);
    } else if (Sub == TEXT("key") && A.Num() == 3) {
        FString With, Name;
        if (!A[2].Split(TEXT("+"), &With, &Name)) Name = A[2];
        const FKey Held = With == TEXT("Shift") ? EKeys::LeftShift : With == TEXT("Ctrl") ? EKeys::LeftControl : EKeys::Invalid;
        if (!H->Key(FKey(*Name), Why, Held)) return Fail(FString::Printf(TEXT("can't send key %s: %s"), *A[2], *Why));
    } else if (Sub == TEXT("lines")) {
        for (const FString& L : H->ScreenLines()) UE_LOG(LogDestructScript, Log, TEXT("DcUI: line %s"), *L);
    } else if (Sub == TEXT("wheel") && A.Num() >= 3) {
        if (A[2] == TEXT("open")) {
            H->OpenWheel();
        } else if (A[2] == TEXT("aim") && A.Num() == 5) {
            H->AimWheel(FVector2D(Num(3), Num(4)));
            const int32 S = H->WheelHover();
            UE_LOG(LogDestructScript, Log, TEXT("DcUI: wheel points at %s"),
                   S == INDEX_NONE ? TEXT("nothing") : DestructToolSpec(static_cast<EDestructTool>(S)).Name);
        } else if (A[2] == TEXT("close")) {
            H->CloseWheel(true);
        } else {
            return false;
        }
    } else if (Sub == TEXT("set") && A.Num() == 4) {
        if (!Settings->SetValue(A[2], Num(3), GetWorld())) return Fail(FString::Printf(TEXT("no setting called %s"), *A[2]));
        UE_LOG(LogDestructScript, Log, TEXT("DcUI: %s is now %s"), *A[2], *Settings->ValueText(A[2]).ToString());
    } else if (Sub == TEXT("reset")) {
        Settings->ResetAll(GetWorld());
    } else if (Sub == TEXT("settings")) {
        UE_LOG(LogDestructScript, Log, TEXT("DcUI: settings file %s (%s)"), *Settings->FilePath(),
               UDestructUserSettings::UsesSavedSettings() ? TEXT("loaded and saved") : TEXT("defaults, not saved"));
        for (const FString& L : Settings->Describe(GetWorld())) UE_LOG(LogDestructScript, Log, TEXT("DcUI: setting %s"), *L);
    } else if (Sub == TEXT("look") && A.Num() == 4 && Player && PC) {
        LookFrom = PC->GetControlRotation();
        const FVector2D Turn = Player->ApplyLook(FVector2D(Num(2), Num(3)));
        UE_LOG(LogDestructScript, Log, TEXT("DcUI: look %.2f %.2f went to the view as %.3f %.3f"), Num(2), Num(3), Turn.X, Turn.Y);
    } else if (Sub == TEXT("turned") && PC) {
        const FRotator R = PC->GetControlRotation();
        UE_LOG(LogDestructScript, Log, TEXT("DcUI: turned yaw %.3f pitch %.3f"), FRotator::NormalizeAxis(R.Yaw - LookFrom.Yaw),
               FRotator::NormalizeAxis(R.Pitch - LookFrom.Pitch));
    } else if (Sub == TEXT("notice") && !Rest.IsEmpty()) {
        H->Notice(Rest);
    } else if ((Sub == TEXT("spawn") || Sub == TEXT("spawnfail")) && A.Num() == 3) {
        // ui spawn ID: what the spawn menu would put where the player looks (UDestructSpawner::Catalog; a number is a
        // prop); ui spawnfail ID: that it can't, and why.
        UDestructSpawner* Sp = UDestructSpawner::Get(this);
        const FString Id = A[2].IsNumeric() ? TEXT("prop") + A[2] : A[2];
        FString What;
        const bool bDone = Sp && Sp->Spawn(Id, What);
        if (Sub == TEXT("spawn") && !bDone) return Fail(FString::Printf(TEXT("can't spawn %s: %s"), *Id, *What));
        if (Sub == TEXT("spawnfail") && bDone) return Fail(FString::Printf(TEXT("spawned %s, which should have failed"), *Id));
        UE_LOG(LogDestructScript, Log, TEXT("DcUI: %s %s: %s"), bDone ? TEXT("spawned") : TEXT("can't spawn"), *Id, *What);
    } else if (Sub == TEXT("remove") && A.Num() == 3) {  // ui remove last|all
        UDestructSpawner* Sp = UDestructSpawner::Get(this);
        FString What;
        if (!Sp) return false;
        if (A[2] == TEXT("last")) Sp->RemoveLast(What);
        else if (A[2] == TEXT("all")) Sp->RemoveAll(What);
        else return false;
        UE_LOG(LogDestructScript, Log, TEXT("DcUI: remove %s: %s; %d spawned things left"), *A[2], *What, Sp->NumSpawned());
    } else {
        return false;
    }
    return true;
}
