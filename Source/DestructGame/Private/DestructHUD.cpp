// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructHUD.h"
#include "DestructBuilding.h"
#include "DestructCharacter.h"
#include "DestructFire.h"
#include "DestructGameMode.h"
#include "DestructHudWidgets.h"
#include "DestructMenu.h"
#include "DestructTools.h"
#include "DestructUserSettings.h"
#include "DestructVehicle.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "HAL/PlatformTime.h"
#include "InputAction.h"
#include "InputKeyEventArgs.h"
#include "InputMappingContext.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/App.h"
#include "UnrealClient.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructUI, Log, All);

ADestructHUD::ADestructHUD() {
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.bTickEvenWhenPaused = true;  // the pause menu, notices and test keys go on while paused
}

ADestructCharacter* ADestructHUD::Player() const { return Cast<ADestructCharacter>(GetOwningPawn()); }

ADestructGameMode* ADestructHUD::GameMode() const {
    return GetWorld() ? GetWorld()->GetAuthGameMode<ADestructGameMode>() : nullptr;
}

void ADestructHUD::BeginPlay() {
    Super::BeginPlay();
    EnsureWidgets();
}

void ADestructHUD::EndPlay(const EEndPlayReason::Type Reason) {
    if (UGameViewportClient* VP = bWidgetsShown && GetWorld() ? GetWorld()->GetGameViewport() : nullptr) {
        if (Menu) VP->RemoveViewportWidgetContent(Menu.ToSharedRef());
        if (Wheel) VP->RemoveViewportWidgetContent(Wheel.ToSharedRef());
        if (Overlay) VP->RemoveViewportWidgetContent(Overlay.ToSharedRef());
    }
    Menu.Reset();
    Wheel.Reset();
    Overlay.Reset();
    Super::EndPlay(Reason);
}

void ADestructHUD::EnsureWidgets() {
    if (!Menu) {
        if (!FSlateApplication::IsInitialized()) return;
        const TWeakObjectPtr<ADestructHUD> Self(this);
        Overlay = SNew(SDestructHudOverlay).Hud(Self);
        Wheel = SNew(SDestructToolWheel).Hud(Self);
        Menu = SNew(SDestructMenu).Hud(Self);
    }
    UGameViewportClient* VP = GetWorld() ? GetWorld()->GetGameViewport() : nullptr;
    if (bWidgetsShown || !VP) return;
    bWidgetsShown = true;
    VP->AddViewportWidgetContent(Overlay.ToSharedRef(), 10);
    VP->AddViewportWidgetContent(Wheel.ToSharedRef(), 20);
    VP->AddViewportWidgetContent(Menu.ToSharedRef(), 50);  // the report dialog goes above, at 1000
}

void ADestructHUD::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    EnsureWidgets();
    const double FrameMs = FApp::GetDeltaTime() * 1e3;
    SmoothedFrameMs = SmoothedFrameMs <= 0 ? FrameMs : FMath::Lerp(SmoothedFrameMs, FrameMs, 0.05);
    for (int32 I = KeysToRelease.Num() - 1; I >= 0; --I)
        if (GFrameCounter >= KeysToRelease[I].Frame + 2) {
            SendKey(KeysToRelease[I].Key, IE_Released);
            KeysToRelease.RemoveAt(I);
        }
    const double Now = FPlatformTime::Seconds();
    Notices.RemoveAll([Now](const FNotice& N) { return N.Until <= Now; });
}

// ---- Menus

const TCHAR* ADestructHUD::ScreenName(EDestructScreen Screen) {
    switch (Screen) {
        case EDestructScreen::Main: return TEXT("main");
        case EDestructScreen::Maps: return TEXT("maps");
        case EDestructScreen::Settings: return TEXT("settings");
        case EDestructScreen::Credits: return TEXT("credits");
        case EDestructScreen::Pause: return TEXT("pause");
        case EDestructScreen::Spawn: return TEXT("spawn");
        case EDestructScreen::Keys: return TEXT("keys");
        default: return TEXT("none");
    }
}

bool ADestructHUD::ScreenFromName(const FString& Name, EDestructScreen& Out) {
    for (uint8 S = 0; S <= static_cast<uint8>(EDestructScreen::Keys); ++S)
        if (Name.Equals(ScreenName(static_cast<EDestructScreen>(S)), ESearchCase::IgnoreCase)) {
            Out = static_cast<EDestructScreen>(S);
            return true;
        }
    return false;
}

void ADestructHUD::ShowScreen(EDestructScreen Screen) {
    EnsureWidgets();
    if (bWheel) CloseWheel(false);
    // The pause menu pauses, and so do the settings opened from it; every other screen leaves the world running.
    const bool bPause = Screen == EDestructScreen::Pause ||
                        (bPausedByMenu && (Screen == EDestructScreen::Settings || Screen == EDestructScreen::Keys));
    if (bPause != bPausedByMenu) {
        UGameplayStatics::SetGamePaused(this, bPause);
        bPausedByMenu = bPause;
    }
    if (Screen != EDestructScreen::None && Current == EDestructScreen::None)
        if (ADestructCharacter* P = Player()) P->EndUse();  // its button's release would go to the menu
    Current = Screen;
    if (Menu) Menu->SetScreen(Screen);
    ApplyInputMode();
    UE_LOG(LogDestructUI, Log, TEXT("DcUI: screen %s%s"), ScreenName(Screen), bPausedByMenu ? TEXT(" (paused)") : TEXT(""));
}

void ADestructHUD::ToggleKeys() {
    if (Current == EDestructScreen::Keys) {
        ShowScreen(KeysFrom);
    } else {
        KeysFrom = Current;
        ShowScreen(EDestructScreen::Keys);
    }
}

void ADestructHUD::TogglePauseMenu() {
    if (Current == EDestructScreen::None)
        ShowScreen(EDestructScreen::Pause);
    else if (Menu)
        Menu->HandleKey(EKeys::Escape);
}

void ADestructHUD::ApplyInputMode() {
    APlayerController* PC = GetOwningPlayerController();
    if (!PC) return;
    if (const ADestructGameMode* GM = GameMode(); GM && GM->IsReportOpen()) return;  // the dialog keeps the keyboard
    if (IsMenuOpen() && Menu) {
        FInputModeUIOnly Mode;
        Mode.SetWidgetToFocus(Menu->FocusTarget());
        Mode.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
        PC->SetInputMode(Mode);
        PC->SetShowMouseCursor(true);
    } else {
        PC->SetInputMode(FInputModeGameOnly());
        PC->SetShowMouseCursor(false);
    }
    PC->FlushPressedKeys();  // a key held as the mode changes would otherwise stay down
}

// ---- Notices

void ADestructHUD::Notice(const FString& Text, float Seconds) {
    Notices.Add({Text, FPlatformTime::Seconds() + Seconds});
    if (Notices.Num() > 4) Notices.RemoveAt(0);
    UE_LOG(LogDestructUI, Log, TEXT("DcUI: notice: %s"), *Text);
}

TArray<FString> ADestructHUD::LiveNotices() const {
    TArray<FString> Out;
    const double Now = FPlatformTime::Seconds();
    for (const FNotice& N : Notices)
        if (N.Until > Now) Out.Add(N.Text);
    return Out;
}

// ---- The tool wheel

void ADestructHUD::OpenWheel() {
    if (bWheel || IsMenuOpen()) return;
    bWheel = true;
    Cursor = FVector2D::ZeroVector;
    UE_LOG(LogDestructUI, Log, TEXT("DcUI: wheel open"));
}

void ADestructHUD::AimWheel(const FVector2D& LookInput) {
    if (!bWheel) return;
    Cursor += LookInput;
    if (Cursor.Size() > WheelReach) Cursor = Cursor.GetSafeNormal() * WheelReach;
}

int32 ADestructHUD::CloseWheel(bool bSelect) {
    if (!bWheel) return INDEX_NONE;
    const int32 Slot = bSelect ? WheelHover() : INDEX_NONE;
    bWheel = false;
    ADestructCharacter* P = Player();
    if (Slot != INDEX_NONE && P) P->SelectTool(Slot);
    UE_LOG(LogDestructUI, Log, TEXT("DcUI: wheel closed: %s"),
           Slot == INDEX_NONE ? TEXT("no change")
                              : *FString::Printf(TEXT("tool %d, %s"), Slot + 1, DestructToolSpec(static_cast<EDestructTool>(Slot)).Name));
    return Slot;
}

int32 ADestructHUD::WheelHover() const {
    return bWheel ? WheelSlotAt(Cursor, static_cast<int32>(EDestructTool::Count), WheelDeadZone) : INDEX_NONE;
}

int32 ADestructHUD::WheelSlotAt(const FVector2D& At, int32 Slots, double DeadZone) {
    if (Slots <= 0 || At.Size() < DeadZone) return INDEX_NONE;
    double Angle = FMath::Atan2(At.X, -At.Y);  // clockwise from the top; screen y is down
    if (Angle < 0) Angle += 2 * UE_DOUBLE_PI;
    const double Sector = 2 * UE_DOUBLE_PI / Slots;
    return static_cast<int32>(FMath::FloorToDouble((Angle + Sector / 2) / Sector)) % Slots;
}

// ---- What the HUD shows

const ADestructHUD::FHudText& ADestructHUD::HudText() const {
    if (CachedFrame != GFrameCounter) {
        CachedText = MakeHudText();
        CachedFrame = GFrameCounter;
    }
    return CachedText;
}

ADestructHUD::FHudText ADestructHUD::MakeHudText() const {
    FHudText T;
    T.Version = FString::Printf(TEXT("Destructinator %s"), *ADestructGameMode::Version());
    if (const ADestructGameMode* GM = GameMode()) T.Update = GM->UpdateNotice();
    if (const ADestructCharacter* P = Player()) {
        const FDestructToolSpec& Spec = DestructToolSpec(P->Tool);
        T.ToolNumber = static_cast<int32>(P->Tool) + 1;
        T.ToolName = Spec.Name;
        T.ToolSetting = P->ToolSettingText(P->Tool);
        T.ToolNote = P->ToolChoice(P->Tool).Note;
        T.ToolStatus = P->ToolStatus;
        const float TS = P->TimeScale();
        if (FMath::Abs(TS - 1.f) > 1e-3f)
            T.Modes.Add({FString::Printf(TEXT("TIME x%.2f  %s"), TS, TS < 1 ? TEXT("SLOW MOTION") : TEXT("FAST")), true});
        if (P->bFrozen) T.Modes.Add({TEXT("STRUCTURES FROZEN  P"), true});
        if (P->bFlying) T.Modes.Add({TEXT("FREE CAMERA  F"), false});
        if (P->bInCrane) T.Modes.Add({TEXT("IN THE CRANE  G"), false});
        if (P->bInVehicle) T.Modes.Add({TEXT("DRIVING  G"), false});
        if (P->bInspect) T.Modes.Add({TEXT("INSPECT  I"), false});
        // Fire (docs/fire.md): buildings with a room alight.
        if (const int32 Burning = UDestructFire::BurningCount(GetWorld()))
            T.Modes.Add({Burning == 1 ? FString(TEXT("A BUILDING IS ON FIRE"))
                                      : FString::Printf(TEXT("%d BUILDINGS ON FIRE"), Burning),
                         true});
        T.bInspect = P->bInspect;
        if (P->bInspect) {
            const ADestructBuilding* B = P->TargetBuilding.Get();
            T.Inspect = B && P->TargetMember != INDEX_NONE
                            ? FString::Printf(TEXT("%s, %.1f m away\n%s"), *B->GetActorNameOrLabel(), P->TargetDistance / 100.f,
                                              *B->DescribeMember(P->TargetMember))
                            : FString(TEXT("Aim at a column, beam or wall to see what it carries."));
        }
        T.Hint = P->bInVehicle ? TEXT("W drive   S brake, reverse   AD steer   Space hand brake   G get out   F1 keys   Esc menu")
                 : P->bInCrane ? TEXT("WS drive   AD steer   Space hand brake   O outriggers   Q/E slew   R/F boom   "
                                    "Shift/Ctrl hoist   LMB drag line   RMB drop   G get out   Esc menu")
                             : TEXT("Esc menu   F1 keys   T or middle mouse: tool wheel   1-0, wheel: tools   Shift+wheel: setting   "
                                    "LMB use   RMB detonate / crane away   "
                                    "I inspect   B spawn   F fly   G car or crane   , . / time   P freeze");
        // Beside a vehicle: how to get in.
        if (!P->bInVehicle && !P->bInCrane)
            if (const ADestructVehicle* Near = ADestructVehicle::Nearest(GetWorld(), P->GetActorLocation(), 500.0))
                T.Hint = FString::Printf(TEXT("G get in the %s   "), *Near->Kind()) + T.Hint;
    }
    if (UDestructUserSettings::Get()->bShowFrameStats) {
        double SimMs = 0;
        int32 Steps = 0, Moving = 0, Buildings = 0;
        for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) {
            SimMs += It->LastSimMs;
            Steps += It->LastSteps;
            Moving += It->IsAtRest() ? 0 : 1;
            ++Buildings;
        }
        T.Stats = FString::Printf(TEXT("%.0f fps (%.1f ms)\nstructure %.2f ms, %d steps\n%d of %d buildings moving"),
                                  1000.0 / FMath::Max(SmoothedFrameMs, 0.01), SmoothedFrameMs, SimMs, Steps, Moving, Buildings);
    }
    return T;
}

namespace {
FString KeyName(const FKey& Key) {
    if (Key == EKeys::Mouse2D) return TEXT("Mouse");
    if (Key == EKeys::LeftMouseButton) return TEXT("Left mouse");
    if (Key == EKeys::RightMouseButton) return TEXT("Right mouse");
    if (Key == EKeys::MiddleMouseButton) return TEXT("Middle mouse");
    if (Key == EKeys::MouseScrollUp) return TEXT("Wheel up");
    if (Key == EKeys::MouseScrollDown) return TEXT("Wheel down");
    return Key.GetDisplayName(true).ToString();
}
}  // namespace

TArray<TPair<FString, FString>> ADestructHUD::KeyRows() const {
    TArray<TPair<FString, FString>> Rows;
    const ADestructCharacter* P = Player();
    const UInputMappingContext* Mapping = P ? P->InputMapping() : nullptr;
    if (!Mapping) return Rows;
    TMap<FName, TArray<FString>> Keys;
    for (const FEnhancedActionKeyMapping& M : Mapping->GetMappings())
        if (M.Action) Keys.FindOrAdd(M.Action->GetFName()).AddUnique(KeyName(M.Key));
    // In the order a player looks for them; the tools by name.
    TArray<TPair<FString, FString>> Known = {
        {TEXT("Move"), TEXT("Walk; in a car, W drives, S brakes then reverses, A D steer")},
        {TEXT("Look"), TEXT("Look around")},
        {TEXT("Jump"), TEXT("Jump; in a car or the crane, the hand brake")},
        {TEXT("Fly"), TEXT("Free camera on or off")},
        {TEXT("UpDown"), TEXT("Free camera up / down; slew the crane")},
        {TEXT("Use"), TEXT("Use the tool; the crane's drag line")},
        {TEXT("Alt"), TEXT("Detonate the charges; send the crane away")},
        {TEXT("Wheel"), TEXT("Tool wheel: hold, point with the mouse, let go")},
        {TEXT("NextTool"), TEXT("Next tool")},
        {TEXT("PrevTool"), TEXT("Previous tool")},
    };
    for (int32 K = 0; K < static_cast<int32>(EDestructTool::Count); ++K)
        Known.Add({FString::Printf(TEXT("Tool%d"), K + 1),
                   FString::Printf(TEXT("Tool: %s"), DestructToolSpec(static_cast<EDestructTool>(K)).Name)});
    Known.Append(TArray<TPair<FString, FString>>{
        {TEXT("Inspect"), TEXT("Inspect: loads in colour, and what the crosshair is on")},
        {TEXT("Slower"), TEXT("Slow time down")},
        {TEXT("Faster"), TEXT("Speed time up")},
        {TEXT("RealTime"), TEXT("Back to real time")},
        {TEXT("Freeze"), TEXT("Freeze the structures")},
        {TEXT("Spawn"), TEXT("Spawn menu: props, vehicles, fuel tanks, the boat")},
        {TEXT("Keys"), TEXT("This key list")},
        {TEXT("Crane"), TEXT("Get in a car (within 5 m of it) or the crane; get out")},
        {TEXT("Luff"), TEXT("Crane: boom up / down")},
        {TEXT("Hoist"), TEXT("Crane: hoist up / down")},
        {TEXT("Outriggers"), TEXT("Crane: outriggers out / in")},
        {TEXT("Pause"), TEXT("Pause menu")},
        {TEXT("Report"), TEXT("Report a problem")},
        {TEXT("Update"), TEXT("Open a newer version's download page")},
    });
    for (const TPair<FString, FString>& K : Known)
        if (const TArray<FString>* Found = Keys.Find(FName(*K.Key))) {
            Rows.Add({K.Value, FString::Join(*Found, TEXT(", "))});
            Keys.Remove(FName(*K.Key));
            if (K.Key == TEXT("PrevTool")) {  // the same keys, with Shift or Ctrl held
                Rows.Add({TEXT("The tool's setting: disc, head, tip, rod, charge, ball, bottle or tank size"), TEXT("Shift + Wheel up / down")});
                Rows.Add({TEXT("C4: its detonator's delay"), TEXT("Ctrl + Wheel up / down")});
            }
        } else if (K.Key.StartsWith(TEXT("Tool"))) {  // more tools than digits
            Rows.Add({K.Value, TEXT("Tool wheel, Wheel up / down")});
        }
    for (const TPair<FName, TArray<FString>>& Left : Keys) Rows.Add({Left.Key.ToString(), FString::Join(Left.Value, TEXT(", "))});
    return Rows;
}

// ---- Tests drive the UI

bool ADestructHUD::Press(const FString& Label, FString& Why) {
    if (!Menu || !IsMenuOpen()) {
        Why = TEXT("no menu open");
        return false;
    }
    return Menu->Press(Label, Why);
}

bool ADestructHUD::Click(const FString& Label, FString& Why) {
    if (!Menu || !IsMenuOpen()) {
        Why = TEXT("no menu open");
        return false;
    }
    const TSharedPtr<SWidget> Button = Menu->FindButton(Label, Why);
    if (!Button) return false;
    const FGeometry Geometry = Button->GetTickSpaceGeometry();
    if (Geometry.GetAbsoluteSize().X < 1 || Geometry.GetAbsoluteSize().Y < 1) {
        Why = TEXT("it hasn't been drawn yet");
        return false;
    }
    // Through Slate, as a real click goes: hit testing, hover, press and release.
    const FVector2D At = Geometry.GetAbsolutePositionAtCoordinates(FVector2D(0.5, 0.5));
    FSlateApplication& App = FSlateApplication::Get();
    const FVector2D From = App.GetCursorPos();
    const uint32 Pointer = FSlateApplicationBase::CursorPointerIndex;
    App.SetCursorPos(At);
    App.ProcessMouseMoveEvent(FPointerEvent(Pointer, At, From, TSet<FKey>(), EKeys::Invalid, 0.f, FModifierKeysState()));
    App.ProcessMouseButtonDownEvent(nullptr, FPointerEvent(Pointer, At, At, TSet<FKey>({EKeys::LeftMouseButton}),
                                                           EKeys::LeftMouseButton, 0.f, FModifierKeysState()));
    App.ProcessMouseButtonUpEvent(
        FPointerEvent(Pointer, At, At, TSet<FKey>(), EKeys::LeftMouseButton, 0.f, FModifierKeysState()));
    return true;
}

void ADestructHUD::SendKey(const FKey& Key, EInputEvent Event) {
    APlayerController* PC = GetOwningPlayerController();
    if (!PC) return;
    UGameViewportClient* VP = GetWorld() ? GetWorld()->GetGameViewport() : nullptr;
    PC->InputKey(FInputKeyEventArgs(VP ? VP->Viewport : nullptr, FInputDeviceId::CreateFromInternalId(0), Key, Event,
                                    Event == IE_Pressed ? 1.f : 0.f, false, FPlatformTime::Cycles64()));
}

bool ADestructHUD::Key(const FKey& InKey, FString& Why, const FKey& With) {
    if (!InKey.IsValid()) {
        Why = TEXT("no such key");
        return false;
    }
    if (IsMenuOpen() && Menu) {  // as Slate routes it: the menu has the keyboard
        Menu->HandleKey(InKey);
        return true;
    }
    if (!GetOwningPlayerController()) {
        Why = TEXT("no player");
        return false;
    }
    if (With.IsValid()) {
        SendKey(With, IE_Pressed);
        KeysToRelease.Add({With, GFrameCounter});
    }
    SendKey(InKey, IE_Pressed);
    KeysToRelease.Add({InKey, GFrameCounter});
    return true;
}

TArray<FString> ADestructHUD::ScreenLines() const {
    if (Menu && IsMenuOpen()) return Menu->Lines();
    TArray<FString> L;
    const FHudText& T = HudText();
    if (T.ToolNumber) {
        L.Add(FString::Printf(TEXT("tool [%d] %s, %s"), T.ToolNumber, *T.ToolName, *T.ToolSetting));
        L.Add(T.ToolNote);
        if (!T.ToolStatus.IsEmpty()) L.Add(T.ToolStatus);
    }
    for (const TPair<FString, bool>& M : T.Modes) L.Add(TEXT("mode ") + M.Key);
    if (T.bInspect) {
        TArray<FString> Parts;
        T.Inspect.ParseIntoArrayLines(Parts);
        for (const FString& Part : Parts) L.Add(TEXT("inspect ") + Part);
    }
    if (bWheel) {
        const int32 H = WheelHover();
        L.Add(H == INDEX_NONE ? FString(TEXT("wheel: none"))
                              : FString::Printf(TEXT("wheel: %s, %s"), DestructToolSpec(static_cast<EDestructTool>(H)).Name,
                                                Player() ? *Player()->ToolSettingText(static_cast<EDestructTool>(H)) : TEXT("")));
    }
    for (const FString& N : LiveNotices()) L.Add(TEXT("notice ") + N);
    if (!T.Update.IsEmpty()) L.Add(T.Update);
    L.Add(T.Version);
    return L;
}

FString ADestructHUD::Describe() const {
    const APlayerController* PC = GetOwningPlayerController();
    const ADestructCharacter* P = Player();
    const FRotator R = PC ? PC->GetControlRotation() : FRotator::ZeroRotator;
    const AActor* View = PC ? PC->GetViewTarget() : nullptr;
    const FString ViewName = !View ? FString(TEXT("none")) : View == P ? FString(TEXT("player")) : View->GetClass()->GetName();
    return FString::Printf(TEXT("screen %s%s, map %s, tool %d, wheel %s, cursor %s, view %s, yaw %.2f, pitch %.2f"),
                           ScreenName(Current), UGameplayStatics::IsGamePaused(this) ? TEXT(" (paused)") : TEXT(""),
                           *UWorld::RemovePIEPrefix(GetWorld()->GetMapName()), P ? static_cast<int32>(P->Tool) + 1 : 0,
                           bWheel ? TEXT("open") : TEXT("closed"),
                           PC && PC->ShouldShowMouseCursor() ? TEXT("shown") : TEXT("hidden"), *ViewName, R.Yaw, R.Pitch);
}
