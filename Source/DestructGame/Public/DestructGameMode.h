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
//   cutbeam B I J L i|j   cut tower B's beam at floor L (1: the first above the ground) from grid point (I, J) one
//                         bay along i or j; slabs B logs how many of its slabs stand and how far any sag
//   cutrange B I0 I1 J0 J1 S0 S1   cut what cut finds for every I, J, S in those ranges (inclusive)
//   spread B R            log where building B's mass is off its centre: its frame's, its debris within R m, both
//   tool N / inspect 0|1 / slomo X
//   toolset N             the held tool's setting (1 the smallest), as Shift and the mouse wheel step it
//   c4delay MS            the detonators of the C4 charges placed next (DetonatorDelaysMs), as Ctrl and the wheel set them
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
//   ui state              log the screen, pause, map, tool, wheel, mouse cursor, view and view angles ("DcUI:")
//   ui menu NAME          open a screen: main, maps, settings, credits, pause, spawn, none
//   ui press LABEL...     run a menu button by its label; ui click LABEL... clicks it through Slate (needs a frame)
//   ui key KEY            a key (Escape, B, T...) to the open menu, or else to the player for two frames;
//                         Shift+KEY or Ctrl+KEY presses it with Left Shift or Left Ctrl held
//   ui lines              log the open screen's text and buttons, or the HUD's when no menu is open
//   ui wheel open|close / ui wheel aim DX DY   the tool wheel, aimed as the mouse aims it (look input)
//   ui set KEY VALUE / ui reset / ui settings  change, reset or log the settings (and what the engine holds)
//   ui look DX DY / ui turned   look as the mouse does; log how far the view has turned since
//   ui notice TEXT / ui spawn N show a notice; spawn prop N where the camera looks
// Each command is logged with "DcScript:" so test runners can follow it. Scripted runs start in play; -DcMenu starts
// them at the main menu as the game does. A script carries on across a change of map.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "DestructGameMode.generated.h"

class ADestructBuilding;

// A map the map picker lists: the test block, then the city maps (ADestructCity::ListMaps).
struct FDestructMapEntry {
    FString Id, Name, Detail;
    bool bCity = false;
};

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

    // The menu flow (docs/ui.md): the game starts at the main menu over a slow orbit of the map; Play, or a map card,
    // starts playing; "Back to the menu" reopens the test block at the main menu.
    static TArray<FDestructMapEntry> Maps();
    void Play();                      // the main menu's Play: the last map picked, the one on screen if that's it
    void PlayMap(const FString& Id);  // a map picker card
    void BackToMenu();
    void QuitGame();
    bool SpawnProp(int32 Index, FString& What);  // a DestructProps() prop where the player looks, as loose debris
    bool IsReportOpen() const { return ReportDialog.IsValid(); }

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
    class ADestructHUD* Hud() const;
    void StartLevel();
    void StartAttract();
    void TickAttract(float DeltaSeconds);
    void StartPlaying();
    void Travel(const FString& Map);
    bool RunUi(const TArray<FString>& Args);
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
    bool bStarted = false;     // the first tick has decided between the main menu and play
    bool bTravelling = false;  // a map is opening: the script waits for the new one
    bool bAttract = false;     // the main menu's camera orbits the map
    TWeakObjectPtr<class ACameraActor> AttractCamera;
    FVector AttractCentre = FVector::ZeroVector;
    double AttractRadius = 0, AttractHeight = 0, AttractAngle = 0;
    FRotator LookFrom = FRotator::ZeroRotator;  // ui look / ui turned
    FDelegateHandle SpawnedHandle;
};
