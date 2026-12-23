// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructUserSettings.h"

#include "DestructBuilding.h"
#include "DestructDebris.h"

#include "CoreGlobals.h"
#include "Misc/ConfigCacheIni.h"
#include "Engine/Engine.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "Kismet/KismetSystemLibrary.h"
#include "Misc/CommandLine.h"
#include "Misc/Paths.h"
#include "UnrealEngine.h"

#define LOCTEXT_NAMESPACE "DestructSettings"

DEFINE_LOG_CATEGORY_STATIC(LogDestructSettings, Log, All);

namespace {

using FChoices = TArray<TPair<FText, double>>;

FChoices Levels() {
    return {{LOCTEXT("Low", "Low"), 0}, {LOCTEXT("Medium", "Medium"), 1}, {LOCTEXT("High", "High"), 2},
            {LOCTEXT("Epic", "Epic"), 3}, {LOCTEXT("Cinematic", "Cinematic"), 4}};
}

FChoices OffOn() { return {{LOCTEXT("Off", "Off"), 0}, {LOCTEXT("On", "On"), 1}}; }

// A resolution as one number for the choice lists: width * 100000 + height.
double PackResolution(FIntPoint R) { return double(R.X) * 100000.0 + double(R.Y); }
FIntPoint UnpackResolution(double V) {
    const int64 E = FMath::RoundToInt64(V);
    return FIntPoint(int32(E / 100000), int32(E % 100000));
}

void SetCVar(const TCHAR* Name, float Value, EConsoleVariableFlags Priority) {
    if (IConsoleVariable* C = IConsoleManager::Get().FindConsoleVariable(Name)) C->Set(Value, Priority);
}

float CVarValue(const TCHAR* Name) {
    const IConsoleVariable* C = IConsoleManager::Get().FindConsoleVariable(Name);
    return C ? C->GetFloat() : -1.f;
}

bool Scripted() {
    FString S;
    return FParse::Value(FCommandLine::Get(), TEXT("DcScriptFile="), S) || FParse::Value(FCommandLine::Get(), TEXT("DcScript="), S);
}

}  // namespace

UDestructUserSettings* UDestructUserSettings::Get() {
    if (UDestructUserSettings* S = Cast<UDestructUserSettings>(GEngine ? GEngine->GetGameUserSettings() : nullptr)) return S;
    static bool bWarned = false;
    if (!bWarned) {
        bWarned = true;
        UE_LOG(LogDestructSettings, Warning,
               TEXT("GameUserSettingsClassName isn't DestructUserSettings (Config/DefaultEngine.ini): settings won't be kept"));
    }
    return GetMutableDefault<UDestructUserSettings>();
}

bool UDestructUserSettings::UsesSavedSettings() { return !Scripted() || FParse::Param(FCommandLine::Get(), TEXT("DcUserSettings")); }

const TArray<FDestructSettingInfo>& UDestructUserSettings::Infos() {
    static const TArray<FDestructSettingInfo> All = [] {
        TArray<FDestructSettingInfo> I;
        auto Add = [&I](const TCHAR* Key, const TCHAR* Section, const FText& Label, const FText& Help, FChoices Choices) {
            FDestructSettingInfo& S = I.AddDefaulted_GetRef();
            S.Key = Key;
            S.Section = Section;
            S.Label = Label;
            S.Help = Help;
            S.Choices = MoveTemp(Choices);
            return &S;
        };
        Add(TEXT("Quality"), TEXT("Graphics"), LOCTEXT("Quality", "Overall quality"),
            LOCTEXT("QualityHelp", "Sets every group below at once. Lumen's global illumination and reflections need High or above."),
            Levels());
        Add(TEXT("GlobalIllumination"), TEXT("Graphics"), LOCTEXT("GI", "Global illumination"),
            LOCTEXT("GIHelp", "Lumen bounce light. Low and Medium turn Lumen off: broken pieces then get no bounce light."), Levels());
        Add(TEXT("Reflections"), TEXT("Graphics"), LOCTEXT("Refl", "Reflections"), LOCTEXT("ReflHelp", "Lumen reflections."), Levels());
        Add(TEXT("Shadows"), TEXT("Graphics"), LOCTEXT("Shadows", "Shadows"), LOCTEXT("ShadowsHelp", "Virtual shadow maps."), Levels());
        Add(TEXT("ViewDistance"), TEXT("Graphics"), LOCTEXT("View", "View distance"), FText::GetEmpty(), Levels());
        Add(TEXT("Effects"), TEXT("Graphics"), LOCTEXT("Effects", "Effects"), LOCTEXT("EffectsHelp", "Dust, smoke and fire."), Levels());
        Add(TEXT("PostProcessing"), TEXT("Graphics"), LOCTEXT("Post", "Post processing"), FText::GetEmpty(), Levels());
        Add(TEXT("Textures"), TEXT("Graphics"), LOCTEXT("Textures", "Textures"), FText::GetEmpty(), Levels());
        Add(TEXT("Shading"), TEXT("Graphics"), LOCTEXT("Shading", "Shading"), FText::GetEmpty(), Levels());
        Add(TEXT("Foliage"), TEXT("Graphics"), LOCTEXT("Foliage", "Foliage"), FText::GetEmpty(), Levels());

        Add(TEXT("Resolution"), TEXT("Display"), LOCTEXT("Res", "Resolution"), FText::GetEmpty(), [] {
            TArray<FIntPoint> Sizes;
            UKismetSystemLibrary::GetSupportedFullscreenResolutions(Sizes);
            const FIntPoint Desktop = UGameUserSettings::GetGameUserSettings()->GetDesktopResolution();
            for (const FIntPoint Common : {FIntPoint(1280, 720), FIntPoint(1600, 900), FIntPoint(1920, 1080), FIntPoint(2560, 1440),
                                           FIntPoint(3840, 2160)})
                if (Desktop.X <= 0 || (Common.X <= Desktop.X && Common.Y <= Desktop.Y)) Sizes.AddUnique(Common);
            Sizes.Sort([](const FIntPoint& A, const FIntPoint& B) { return A.X != B.X ? A.X < B.X : A.Y < B.Y; });
            FChoices C;
            for (const FIntPoint& S : Sizes) C.Add({FText::FromString(FString::Printf(TEXT("%d x %d"), S.X, S.Y)), PackResolution(S)});
            return C;
        }());
        Add(TEXT("WindowMode"), TEXT("Display"), LOCTEXT("Window", "Window"), FText::GetEmpty(),
            {{LOCTEXT("Fullscreen", "Fullscreen"), double(EWindowMode::Fullscreen)},
             {LOCTEXT("Borderless", "Borderless"), double(EWindowMode::WindowedFullscreen)},
             {LOCTEXT("Windowed", "Windowed"), double(EWindowMode::Windowed)}});
        Add(TEXT("Upscaler"), TEXT("Display"), LOCTEXT("Upscaler", "Upscaler / anti-aliasing"),
            LOCTEXT("UpscalerHelp", "TSR draws at the render scale and upscales to the screen (the 120 fps target draws 1440p for "
                                    "a 4K screen). TAA and FXAA draw at the render scale and stretch it."),
            {{LOCTEXT("TSR", "TSR"), 4}, {LOCTEXT("TAA", "TAA"), 2}, {LOCTEXT("FXAA", "FXAA"), 1}, {LOCTEXT("NoAA", "Off"), 0}});
        Add(TEXT("RenderScale"), TEXT("Display"), LOCTEXT("Scale", "Render scale"),
            LOCTEXT("ScaleHelp", "Share of the screen's resolution the 3D view is drawn at, along each side. Auto: the "
                                 "engine's choice for the screen's resolution."),
            {{LOCTEXT("SAuto", "Auto"), 0}, {LOCTEXT("S100", "100 % (native)"), 100}, {LOCTEXT("S75", "75 %"), 75}, {LOCTEXT("S67", "67 % (quality)"), 67},
             {LOCTEXT("S58", "58 % (balanced)"), 58}, {LOCTEXT("S50", "50 % (performance)"), 50}, {LOCTEXT("S33", "33 %"), 33}});
        Add(TEXT("VSync"), TEXT("Display"), LOCTEXT("VSync", "Vertical sync"), FText::GetEmpty(), OffOn());
        Add(TEXT("FrameLimit"), TEXT("Display"), LOCTEXT("Limit", "Frame rate limit"), FText::GetEmpty(),
            {{LOCTEXT("Unlimited", "Unlimited"), 0}, {FText::FromString(TEXT("30")), 30}, {FText::FromString(TEXT("60")), 60},
             {FText::FromString(TEXT("120")), 120}, {FText::FromString(TEXT("144")), 144}, {FText::FromString(TEXT("240")), 240}});
        Add(TEXT("FrameStats"), TEXT("Display"), LOCTEXT("Stats", "Frame and solver times"),
            LOCTEXT("StatsHelp", "The top right corner of the screen."), OffOn());

        FDestructSettingInfo* Sens = Add(TEXT("MouseSensitivity"), TEXT("Controls"), LOCTEXT("Sens", "Mouse sensitivity"),
                                         LOCTEXT("SensHelp", "A multiple of the engine's look rate."), {});
        Sens->Min = 0.1, Sens->Max = 5.0, Sens->Step = 0.05;
        Add(TEXT("InvertMouseY"), TEXT("Controls"), LOCTEXT("Invert", "Invert mouse up and down"), FText::GetEmpty(), OffOn());

        Add(TEXT("ToolPower"), TEXT("Tools"), LOCTEXT("Power", "Tool power"),
            LOCTEXT("PowerHelp", "Hand and power tools cut at this multiple of their real rate (a jackhammer takes about eight "
                                 "minutes through a concrete column at x1). C4 and the wrecking ball always act at their real size."),
            {{LOCTEXT("P1", "x1 (real)"), 1}, {FText::FromString(TEXT("x2")), 2}, {FText::FromString(TEXT("x5")), 5},
             {FText::FromString(TEXT("x10")), 10}, {FText::FromString(TEXT("x20")), 20}, {FText::FromString(TEXT("x50")), 50},
             {FText::FromString(TEXT("x100")), 100}});

        Add(TEXT("DebrisPieces"), TEXT("Simulation"), LOCTEXT("Pieces", "Debris pieces kept"),
            LOCTEXT("PiecesHelp", "The oldest debris goes beyond this. A 30-storey tower brought down makes about 1 800."),
            {{FText::FromString(TEXT("2 500")), 2500}, {FText::FromString(TEXT("5 000")), 5000}, {FText::FromString(TEXT("10 000")), 10000},
             {FText::FromString(TEXT("20 000")), 20000}});
        Add(TEXT("DebrisThreads"), TEXT("Simulation"), LOCTEXT("Threads", "Debris physics threads"),
            LOCTEXT("ThreadsHelp", "Worker threads for Jolt. Auto: the CPU's threads less four, at most 16."),
            {{LOCTEXT("Auto", "Auto"), 0}, {FText::FromString(TEXT("2")), 2}, {FText::FromString(TEXT("4")), 4},
             {FText::FromString(TEXT("8")), 8}, {FText::FromString(TEXT("12")), 12}, {FText::FromString(TEXT("16")), 16}});
        Add(TEXT("StructureBudget"), TEXT("Simulation"), LOCTEXT("Budget", "Building motion per frame"),
            LOCTEXT("BudgetHelp", "The most simulated time a building steps in one frame. When the solver can't keep up, the "
                                  "building runs slower than real time rather than making frames longer."),
            {{LOCTEXT("B60", "1/60 s"), 1.0 / 60.0}, {LOCTEXT("B30", "1/30 s"), 1.0 / 30.0}, {LOCTEXT("B15", "1/15 s"), 1.0 / 15.0}});
        return I;
    }();
    return All;
}

const FDestructSettingInfo* UDestructUserSettings::FindInfo(const FString& Key) {
    return Infos().FindByPredicate([&Key](const FDestructSettingInfo& S) { return S.Key.Equals(Key, ESearchCase::IgnoreCase); });
}

double UDestructUserSettings::GetValue(const FString& Key) const {
    const FDestructSettingInfo* Info = FindInfo(Key);
    if (!Info) return 0;
    const FString& K = Info->Key;
    if (K == TEXT("Quality")) {  // the groups the screen shows, all at one level; -1 when they differ
        const Scalability::FQualityLevels& Q = ScalabilityQuality;
        for (const int32 V : {Q.ShadowQuality, Q.GlobalIlluminationQuality, Q.ReflectionQuality, Q.PostProcessQuality,
                              Q.TextureQuality, Q.EffectsQuality, Q.FoliageQuality, Q.ShadingQuality})
            if (V != Q.ViewDistanceQuality) return -1;
        return Q.ViewDistanceQuality;
    }
    if (K == TEXT("GlobalIllumination")) return GetGlobalIlluminationQuality();
    if (K == TEXT("Reflections")) return GetReflectionQuality();
    if (K == TEXT("Shadows")) return GetShadowQuality();
    if (K == TEXT("ViewDistance")) return GetViewDistanceQuality();
    if (K == TEXT("Effects")) return GetVisualEffectQuality();
    if (K == TEXT("PostProcessing")) return GetPostProcessingQuality();
    if (K == TEXT("Textures")) return GetTextureQuality();
    if (K == TEXT("Shading")) return GetShadingQuality();
    if (K == TEXT("Foliage")) return GetFoliageQuality();
    if (K == TEXT("Resolution")) return PackResolution(GetScreenResolution());
    if (K == TEXT("WindowMode")) return double(GetFullscreenMode());
    if (K == TEXT("Upscaler")) return AntiAliasing;
    if (K == TEXT("RenderScale")) {
        float Normalized = 0, Value = 100, Min = 0, Max = 100;
        GetResolutionScaleInformationEx(Normalized, Value, Min, Max);
        return Value;
    }
    if (K == TEXT("VSync")) return IsVSyncEnabled() ? 1 : 0;
    if (K == TEXT("FrameLimit")) return GetFrameRateLimit();
    if (K == TEXT("FrameStats")) return bShowFrameStats ? 1 : 0;
    if (K == TEXT("MouseSensitivity")) return MouseSensitivity;
    if (K == TEXT("InvertMouseY")) return bInvertMouseY ? 1 : 0;
    if (K == TEXT("ToolPower")) return ToolPower;
    if (K == TEXT("DebrisPieces")) return MaxDebrisPieces;
    if (K == TEXT("DebrisThreads")) return DebrisThreads;
    if (K == TEXT("StructureBudget")) return StructureBudget;
    return 0;
}

FText UDestructUserSettings::ValueText(const FString& Key) const {
    const FDestructSettingInfo* Info = FindInfo(Key);
    if (!Info) return FText::GetEmpty();
    const double V = GetValue(Key);
    if (Info->Key == TEXT("Quality") && V < 0) return LOCTEXT("Custom", "Custom");
    for (const TPair<FText, double>& C : Info->Choices)
        if (FMath::Abs(C.Value - V) <= 1e-4 * FMath::Max(1.0, FMath::Abs(V))) return C.Key;
    if (Info->Key == TEXT("Resolution")) {
        const FIntPoint R = UnpackResolution(V);
        return FText::FromString(FString::Printf(TEXT("%d x %d"), R.X, R.Y));
    }
    if (Info->Choices.Num() == 0) return FText::FromString(FString::Printf(TEXT("x%.2f"), V));
    return FText::FromString(FString::SanitizeFloat(V));
}

bool UDestructUserSettings::SetValue(const FString& Key, double V, UWorld* World, bool bSave) {
    const FDestructSettingInfo* Info = FindInfo(Key);
    if (!Info) return false;
    if (Info->Choices.Num() == 0) V = FMath::Clamp(V, Info->Min, Info->Max);
    const FString& K = Info->Key;
    const int32 Level = FMath::Clamp(FMath::RoundToInt32(V), 0, 4);
    bool bEngine = false, bResolution = false;
    if (K == TEXT("Quality")) {  // the render scale is a setting of its own: the overall level leaves it alone
        const float Scale = ScalabilityQuality.ResolutionQuality;
        SetOverallScalabilityLevel(Level);
        ScalabilityQuality.ResolutionQuality = Scale;
        bEngine = true;
    }
    else if (K == TEXT("GlobalIllumination")) SetGlobalIlluminationQuality(Level), bEngine = true;
    else if (K == TEXT("Reflections")) SetReflectionQuality(Level), bEngine = true;
    else if (K == TEXT("Shadows")) SetShadowQuality(Level), bEngine = true;
    else if (K == TEXT("ViewDistance")) SetViewDistanceQuality(Level), bEngine = true;
    else if (K == TEXT("Effects")) SetVisualEffectQuality(Level), bEngine = true;
    else if (K == TEXT("PostProcessing")) SetPostProcessingQuality(Level), bEngine = true;
    else if (K == TEXT("Textures")) SetTextureQuality(Level), bEngine = true;
    else if (K == TEXT("Shading")) SetShadingQuality(Level), bEngine = true;
    else if (K == TEXT("Foliage")) SetFoliageQuality(Level), bEngine = true;
    else if (K == TEXT("Resolution")) SetScreenResolution(UnpackResolution(V)), bResolution = true;
    else if (K == TEXT("WindowMode"))
        SetFullscreenMode(static_cast<EWindowMode::Type>(FMath::Clamp(FMath::RoundToInt32(V), 0, 2))), bResolution = true;
    else if (K == TEXT("Upscaler")) AntiAliasing = FMath::Clamp(FMath::RoundToInt32(V), 0, 4), bEngine = true;
    else if (K == TEXT("RenderScale")) SetResolutionScaleValueEx(float(V)), bEngine = true;
    else if (K == TEXT("VSync")) SetVSyncEnabled(V != 0), bEngine = true;
    else if (K == TEXT("FrameLimit")) SetFrameRateLimit(float(V)), bEngine = true;
    else if (K == TEXT("FrameStats")) bShowFrameStats = V != 0;
    else if (K == TEXT("MouseSensitivity")) MouseSensitivity = float(V);
    else if (K == TEXT("InvertMouseY")) bInvertMouseY = V != 0;
    else if (K == TEXT("ToolPower")) ToolPower = float(FMath::Clamp(V, 1.0, 100.0));
    else if (K == TEXT("DebrisPieces")) MaxDebrisPieces = FMath::Clamp(FMath::RoundToInt32(V), 500, 20000);
    else if (K == TEXT("DebrisThreads")) DebrisThreads = FMath::Clamp(FMath::RoundToInt32(V), 0, 64);
    else if (K == TEXT("StructureBudget")) StructureBudget = float(FMath::Clamp(V, 1.0 / 120.0, 0.1));
    else return false;
    if (bResolution) ApplyResolutionSettings(false);
    if (bEngine) ApplyNonResolutionSettings();
    ApplyToGame(World);
    if (bSave) SaveSettings();
    return true;
}

void UDestructUserSettings::ResetAll(UWorld* World) {
    // The window stays as it is: a reset shouldn't throw the player out of the window they're in.
    const FIntPoint Res = GetScreenResolution();
    const EWindowMode::Type Mode = GetFullscreenMode();
    SetToDefaults();
    SetScreenResolution(Res);
    SetFullscreenMode(Mode);
    ApplyNonResolutionSettings();
    ApplyToGame(World);
    SaveSettings();
}

void UDestructUserSettings::SetToDefaults() {
    Super::SetToDefaults();
    // From the code, not the class default object: the engine loads the saved file's values into that (it is a config
    // class), so copying it would bring the player's settings back, and into scripted runs. The ceilings' defaults
    // are their owners'.
    MouseSensitivity = 1.f;
    bInvertMouseY = false;
    ToolPower = 1.f;
    MaxDebrisPieces = GetDefault<ADestructDebris>()->MaxPieces;
    DebrisThreads = 0;
    StructureBudget = GetDefault<ADestructBuilding>()->MaxSimPerFrame;
    AntiAliasing = 4;
    bShowFrameStats = true;
    LastMap.Reset();
}

void UDestructUserSettings::LoadSettings(bool bForceReload) {
    Super::LoadSettings(bForceReload);
    if (UsesSavedSettings()) return;
    // A scripted run: the defaults, whatever the file says, in the window the command line asked for.
    SetToDefaults();
    if (GSystemResolution.ResX > 0 && GSystemResolution.ResY > 0) {
        SetScreenResolution(FIntPoint(GSystemResolution.ResX, GSystemResolution.ResY));
        SetFullscreenMode(GSystemResolution.WindowMode);
    }
}

void UDestructUserSettings::SaveSettings() {
    if (!UsesSavedSettings()) return;  // scripted runs never write the player's settings
    Super::SaveSettings();
}

void UDestructUserSettings::ApplyNonResolutionSettings() {
    Super::ApplyNonResolutionSettings();
    ApplyCVars();
}

void UDestructUserSettings::ApplyCVars() const {
    // r.AntiAliasingMethod is also a project setting (DefaultEngine.ini), which outranks a game setting, so it's set as
    // code sets it. A console command (a script's `exec`) outranks both, so scripts keep the values they set.
    SetCVar(TEXT("r.AntiAliasingMethod"), float(AntiAliasing), ECVF_SetByCode);
    SetCVar(TEXT("dc.ToolPower"), ToolPower, ECVF_SetByGameSetting);
    SetCVar(TEXT("dc.Debris.Threads"), float(DebrisThreads), ECVF_SetByGameSetting);
}

void UDestructUserSettings::ApplyToGame(UWorld* World) const {
    ApplyCVars();
    if (!World || !World->IsGameWorld()) return;
    for (TActorIterator<ADestructBuilding> It(World); It; ++It) It->MaxSimPerFrame = StructureBudget;
    // The debris world starts with the first building or piece; the game mode caps it then too (Tick).
    if (TActorIterator<ADestructDebris> It(World); It) It->MaxPieces = MaxDebrisPieces;
}

FString UDestructUserSettings::FilePath() const {
    // GGameUserSettingsIni is the config branch's name; the config system knows its file.
    return FPaths::ConvertRelativePathToFull(
        FConfigCacheIni::GetDestIniFilename(TEXT("GameUserSettings"), nullptr, *FPaths::GeneratedConfigDir()));
}

TArray<FString> UDestructUserSettings::Describe(UWorld* World) const {
    TArray<FString> Out;
    const ADestructDebris* D = nullptr;
    if (World)
        if (TActorIterator<ADestructDebris> It(World); It) D = *It;
    const ADestructBuilding* B = nullptr;
    if (World)
        for (TActorIterator<ADestructBuilding> It(World); It && !B; ++It) B = *It;
    for (const FDestructSettingInfo& Info : Infos()) {
        const FString& K = Info.Key;
        FString Effect;
        auto Sg = [&Effect](const TCHAR* Name) { Effect = FString::Printf(TEXT("%s %.0f"), Name, CVarValue(Name)); };
        if (K == TEXT("Quality")) Effect = FString::Printf(TEXT("sg.ShadowQuality %.0f, sg.GlobalIlluminationQuality %.0f"),
                                                           CVarValue(TEXT("sg.ShadowQuality")), CVarValue(TEXT("sg.GlobalIlluminationQuality")));
        else if (K == TEXT("GlobalIllumination")) Sg(TEXT("sg.GlobalIlluminationQuality"));
        else if (K == TEXT("Reflections")) Sg(TEXT("sg.ReflectionQuality"));
        else if (K == TEXT("Shadows")) Sg(TEXT("sg.ShadowQuality"));
        else if (K == TEXT("ViewDistance")) Sg(TEXT("sg.ViewDistanceQuality"));
        else if (K == TEXT("Effects")) Sg(TEXT("sg.EffectsQuality"));
        else if (K == TEXT("PostProcessing")) Sg(TEXT("sg.PostProcessQuality"));
        else if (K == TEXT("Textures")) Sg(TEXT("sg.TextureQuality"));
        else if (K == TEXT("Shading")) Sg(TEXT("sg.ShadingQuality"));
        else if (K == TEXT("Foliage")) Sg(TEXT("sg.FoliageQuality"));
        else if (K == TEXT("Resolution") || K == TEXT("WindowMode"))
            Effect = FString::Printf(TEXT("window %u x %u, mode %d"), GSystemResolution.ResX, GSystemResolution.ResY,
                                     int32(GSystemResolution.WindowMode));
        else if (K == TEXT("Upscaler")) Sg(TEXT("r.AntiAliasingMethod"));
        else if (K == TEXT("RenderScale")) Sg(TEXT("r.ScreenPercentage"));
        else if (K == TEXT("VSync")) Sg(TEXT("r.VSync"));
        else if (K == TEXT("FrameLimit")) Sg(TEXT("t.MaxFPS"));
        else if (K == TEXT("ToolPower")) Sg(TEXT("dc.ToolPower"));
        else if (K == TEXT("DebrisThreads")) Sg(TEXT("dc.Debris.Threads"));
        else if (K == TEXT("DebrisPieces")) Effect = D ? FString::Printf(TEXT("debris world keeps %d"), D->MaxPieces) : TEXT("no debris world");
        else if (K == TEXT("StructureBudget"))
            Effect = B ? FString::Printf(TEXT("buildings step %.1f ms a frame"), B->MaxSimPerFrame * 1e3) : TEXT("no buildings");
        Out.Add(FString::Printf(TEXT("%s = %s [%g] (%s)"), *K, *ValueText(K).ToString(), GetValue(K), *Effect));
    }
    return Out;
}

#undef LOCTEXT_NAMESPACE
