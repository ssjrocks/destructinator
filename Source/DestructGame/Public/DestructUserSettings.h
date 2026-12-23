// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The player's settings: Unreal's own (graphics scalability, resolution, frame rate) and the game's (mouse, tool power,
// simulation detail ceilings), kept together in Saved/Config/<platform>/GameUserSettings.ini. Every change applies at
// once and is saved at once; the settings screen and the test scripts (`ui set`) go through the same SetValue.
//
// Scripted runs (-DcScript / -DcScriptFile) start from the defaults and save nothing, so what a player chose never
// changes a test or a benchmark. -DcUserSettings makes a scripted run load and save as the game does (the settings
// test runs with it and -saveddirsuffix=UiTest, so it never touches the player's own file).
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameUserSettings.h"
#include "DestructUserSettings.generated.h"

// One setting as the settings screen and the scripts see it.
struct FDestructSettingInfo {
    FString Key;      // its name in scripts, e.g. "ToolPower"
    FString Section;  // the settings screen's tab: Graphics, Display, Controls, Tools, Simulation
    FText Label;
    FText Help;
    TArray<TPair<FText, double>> Choices;  // (label, value); empty for a slider from Min to Max
    double Min = 0, Max = 1, Step = 0.1;
};

UCLASS(config = GameUserSettings, configdonotcheckdefaults)
class DESTRUCTGAME_API UDestructUserSettings : public UGameUserSettings {
    GENERATED_BODY()

public:
    // The engine's settings object (DefaultEngine.ini names this class). Never null.
    static UDestructUserSettings* Get();

    // Mouse: a multiple of Unreal's look rate; up and down swapped.
    UPROPERTY(config)
    float MouseSensitivity = 1.f;
    UPROPERTY(config)
    bool bInvertMouseY = false;
    // Tools cut at this multiple of their real rate (dc.ToolPower; docs/decisions.md, project start).
    UPROPERTY(config)
    float ToolPower = 1.f;
    // Simulation detail ceilings (DESIGN.md section 11): debris pieces kept (the oldest go beyond it), Jolt's worker
    // threads (0: the CPU's threads less four, at most 16), and how much building motion is simulated in one frame
    // (a building that can't keep up runs slow rather than making frames longer).
    UPROPERTY(config)
    int32 MaxDebrisPieces = 20000;
    UPROPERTY(config)
    int32 DebrisThreads = 0;
    UPROPERTY(config)
    float StructureBudget = 1.f / 30.f;
    // r.AntiAliasingMethod: 4 TSR (upscales from the render scale), 2 TAA, 1 FXAA, 0 none.
    UPROPERTY(config)
    int32 AntiAliasing = 4;
    UPROPERTY(config)
    bool bShowFrameStats = true;
    // The map Play starts (the map picker's id).
    UPROPERTY(config)
    FString LastMap;

    static const TArray<FDestructSettingInfo>& Infos();
    static const FDestructSettingInfo* FindInfo(const FString& Key);
    double GetValue(const FString& Key) const;
    FText ValueText(const FString& Key) const;
    // Sets it, applies it to the engine and the running game, and saves (bSave false: a slider being dragged).
    bool SetValue(const FString& Key, double Value, UWorld* World, bool bSave = true);
    void ResetAll(UWorld* World);
    // The game's side in a world: tool power, debris and structure ceilings (the mouse is read as it is used).
    void ApplyToGame(UWorld* World) const;
    // One line per setting: its value and what the engine or game now holds for it (to check it took effect).
    TArray<FString> Describe(UWorld* World) const;
    FString FilePath() const;
    static bool UsesSavedSettings();

    // UGameUserSettings
    virtual void SetToDefaults() override;
    virtual void LoadSettings(bool bForceReload = false) override;
    virtual void SaveSettings() override;
    virtual void ApplyNonResolutionSettings() override;

private:
    void ApplyCVars() const;
};
