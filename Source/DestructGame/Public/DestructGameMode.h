// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Game mode: the player and HUD, and a small command script for unattended runs (screenshots,
// scripted cuts, frame-time benchmarks), given on the command line:
//   -DcScript="cam -40 -40 20 -15 45; wait 3; shot start; cut 0 2 2 0; wait 5; shot after; quit"
//   -DcScriptFile=path/to/script.txt   (one command per line or ';'-separated)
// Commands:
//   cam X Y Z PITCH YAW   put the camera there (metres, Unreal axes) in free-camera mode
//   walk DX DY S          leave free-camera mode and walk towards (DX, DY) (Unreal axes) for S seconds
//   wait S                wait S real seconds
//   waitrest S            wait until every building is at rest, at most S seconds
//   waitshaders S         wait until shader compiling is done, at most S seconds
//   shot NAME             screenshot to Saved/Screenshots/NAME.png (with the HUD)
//   cut B I J S           cut column (I, J) of storey S of building B (buildings sorted by name; a walk-up's or a
//                         block of flats' wall I, piece J)
//   cutrange B I0 I1 J0 J1 S0 S1   cut what cut finds for every I, J, S in those ranges (inclusive)
//   spread B R            log where building B's mass is off its centre: its frame's, its debris within R m, both
//   tool N / inspect 0|1 / slomo X
//   aim B I J S           turn the camera to the middle of that column
//   use S                 hold the tool on what the crosshair is on for S seconds (C4: place a charge; wrecking
//                         ball: bring the crane in there and haul the ball back for S seconds, then let go)
//   hold 1|0              start / stop using the tool and go on at once (screenshots of a tool at work)
//   held                  log the tool in the hands, its parts and how it has moved since the last `held`
//   alt                   the tool's second action (C4: detonate; wrecking ball: send the crane away)
//   target                log what the crosshair is on (building, member, distance, the hit)
//   craneinfo             log the wrecking ball's state, its hardest blow and what it has broken
//   exec CMD...           run a console command
//   report 1|0            open / close the "Report a problem" dialog
//   debris N X Y          drop N test debris pieces over world (X, Y) m (docs/spikes/debris.md); 0 clears
//   debrisat N DX DY DZ   drop N test debris pieces at (DX, DY, DZ) m from the first building's origin
//   debrisinfo            log the debris (count, heights, fastest) and each building's motion and debris load
//   record S FPS          save every frame of the next S seconds of game time as MovieFrame*.png, game time
//                         stepped 1/FPS a frame (tools/video.sh makes an MP4 of them)
//   sendreport S TEXT...  send TEXT as a problem report and wait (at most S seconds) for the server's answer
// The update check runs only without a script, or with -DcUpdateCheck.
//   bench S NAME [async]  record frame times for S seconds into Saved/Bench/NAME.csv and the log; the script
//                         waits for it, or with async goes on meanwhile (to bench a tool in use)
//   quit
// Each command is logged with "DcScript:" so test runners can follow it.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "DestructGameMode.generated.h"

class ADestructBuilding;

UCLASS()
class DESTRUCTGAME_API ADestructGameMode : public AGameModeBase {
    GENERATED_BODY()

public:
    ADestructGameMode();

    // F8: "Report a problem". F9: open the page of a newer release, if the update check found one.
    void OpenReportDialog();
    void OpenUpdatePage();
    static FString Version();
    FString UpdateNotice() const;  // empty when there is nothing newer (or the check hasn't answered)

protected:
    // Loads a city map (ADestructCity) when the level URL or the command line says DcMap=<id>, before the player spawns.
    virtual void InitGame(const FString& MapName, const FString& Options, FString& ErrorMessage) override;
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    virtual void Tick(float DeltaSeconds) override;

private:
    void RunCommands();
    bool RunOne(const TArray<FString>& Args);
    bool RunFuel(const TArray<FString>& Args, class ADestructCharacter* Player);  // fuel* commands (docs/fuel.md)
    TArray<ADestructBuilding*> Buildings() const;
    void FinishBench();
    void CloseReportDialog();
    TMap<FString, FString> GameStateForReport() const;

    TSharedPtr<class SDestructReportDialog> ReportDialog;
    TSharedPtr<class FDestructUpdateCheck> UpdateCheck;

    TArray<FString> Script;
    int32 Next = 0;
    double WaitUntil = 0;
    enum class EWait : uint8 { Time, Rest, Shaders, Report, Record };
    bool bReportAnswered = false;
    EWait WaitFor = EWait::Time;
    double LastRealTime = 0;
    TWeakObjectPtr<class ADestructCharacter> UsingPlayer;  // released when the use wait ends
    FVector WalkDir = FVector::ZeroVector;
    double WalkUntil = 0;

    bool bBench = false;
    bool bBenchAsync = false;
    double BenchUntil = 0;
    FString BenchName;
    TArray<float> BenchFrameMs, BenchSimMs;
};
