// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The player's screen, all in Slate (made in code, no widget assets): the HUD (crosshair, the tool and what it's doing,
// the inspect readout, time scale, notices, frame and solver cost), the tool wheel, and the menus (main, map picker,
// settings, credits, pause, spawn). The menu flow itself (start at the main menu, play a map, back to the menu) is in
// ADestructGameMode; docs/ui.md describes both.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "InputCoreTypes.h"
#include "DestructHUD.generated.h"

class ADestructCharacter;
class ADestructGameMode;
class SDestructMenu;
class SDestructHudOverlay;
class SDestructToolWheel;

enum class EDestructScreen : uint8 { None, Main, Maps, Settings, Credits, Pause, Spawn, Keys };

UCLASS()
class DESTRUCTGAME_API ADestructHUD : public AHUD {
    GENERATED_BODY()

public:
    ADestructHUD();

    // Menus. The pause menu pauses the game (and settings opened from it keep it paused); the others don't.
    void ShowScreen(EDestructScreen Screen);
    EDestructScreen Screen() const { return Current; }
    bool IsMenuOpen() const { return Current != EDestructScreen::None; }
    bool PausedByMenu() const { return bPausedByMenu; }
    void TogglePauseMenu();  // Esc while playing
    void ToggleKeys();       // F1: the key list, over whatever is showing, and back
    void ApplyInputMode();   // the game's, or the menu's with the mouse cursor, as things stand
    static const TCHAR* ScreenName(EDestructScreen Screen);
    static bool ScreenFromName(const FString& Name, EDestructScreen& Out);

    // Short messages at the top of the screen.
    struct FNotice {
        FString Text;
        double Until = 0;  // FPlatformTime seconds
    };
    void Notice(const FString& Text, float Seconds = 4.f);
    TArray<FString> LiveNotices() const;

    // The tool wheel: open while its key is held, aimed by the mouse; letting go picks the tool it points at.
    void OpenWheel();
    void AimWheel(const FVector2D& LookInput);
    int32 CloseWheel(bool bSelect = true);  // the tool picked, or INDEX_NONE
    bool IsWheelOpen() const { return bWheel; }
    int32 WheelHover() const;  // the tool the wheel points at, INDEX_NONE inside its dead zone
    FVector2D WheelCursor() const { return Cursor; }
    // In look input, which is 0.07 a mouse count (BaseInput.ini): about 30 and 85 counts.
    static constexpr double WheelDeadZone = 2.0, WheelReach = 6.0;
    // The slot (0 at the top, clockwise) a cursor in screen axes (x right, y down) points at, or INDEX_NONE.
    static int32 WheelSlotAt(const FVector2D& Cursor, int32 Slots, double DeadZone);

    // What the HUD shows, as text: the overlay draws it and tests read it (made once a frame).
    struct FHudText {
        int32 ToolNumber = 0;  // 1 to 9; 0 without a player
        FString ToolName, ToolSetting, ToolNote, ToolStatus;  // the setting: 5" (125 mm), what Shift and the wheel change
        TArray<TPair<FString, bool>> Modes;  // (text, a warning): time scale, frozen, free camera, crane, inspect
        bool bInspect = false;
        FString Inspect;  // what the crosshair is on, in inspect mode
        FString Stats;    // frame and solver cost; empty when the setting is off
        FString Hint, Version, Update;
    };
    const FHudText& HudText() const;

    // What the settings screen's key list shows: (what it does, keys), from the player's own input mapping.
    TArray<TPair<FString, FString>> KeyRows() const;

    // Tests drive the UI as a player would: a button by its label (Press runs what its click runs; Click sends Slate a
    // mouse click at it, so it needs a drawn frame), and a key routed as Slate routes it: to the open menu if there is
    // one, else to the player's input.
    bool Press(const FString& Label, FString& Why);
    bool Click(const FString& Label, FString& Why);
    bool Key(const FKey& Key, FString& Why, const FKey& With = EKeys::Invalid);  // With: held as it is pressed (Shift, Ctrl)
    TArray<FString> ScreenLines() const;  // the open screen's text and buttons
    FString Describe() const;

    ADestructCharacter* Player() const;
    ADestructGameMode* GameMode() const;

protected:
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    virtual void Tick(float DeltaSeconds) override;

private:
    void EnsureWidgets();
    FHudText MakeHudText() const;
    void SendKey(const FKey& Key, EInputEvent Event);

    TSharedPtr<SDestructMenu> Menu;
    TSharedPtr<SDestructHudOverlay> Overlay;
    TSharedPtr<SDestructToolWheel> Wheel;
    EDestructScreen Current = EDestructScreen::None;
    EDestructScreen KeysFrom = EDestructScreen::None;
    bool bPausedByMenu = false;
    bool bWidgetsShown = false;  // in the viewport (a headless run may have none: the menus still work for tests)
    bool bWheel = false;
    FVector2D Cursor = FVector2D::ZeroVector;
    TArray<FNotice> Notices;
    struct FTestKey {
        FKey Key;
        uint64 Frame = 0;
    };
    TArray<FTestKey> KeysToRelease;  // keys a test pressed, let go two frames on (once the player has seen them)
    double SmoothedFrameMs = 0;
    mutable FHudText CachedText;
    mutable uint64 CachedFrame = ~0ull;
};
