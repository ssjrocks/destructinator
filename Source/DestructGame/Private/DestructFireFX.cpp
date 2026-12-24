// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
// What fires look like (docs/effects.md, "Flames and smoke"): flames, their smoke and their light, from what the fuel
// world (DestructFuel.h: pool fires, fireballs, flash fires) and the buildings' fires (DestructFire.h: the flames out
// of their windows and the smoke their rooms push out) say is burning. Read a few times a second; nothing here
// changes the fires.
#include "DestructBuilding.h"
#include "DestructEffects.h"
#include "DestructFire.h"
#include "DestructFuel.h"
#include "Effects/Blackbody.h"
#include "Effects/DustField.h"
#include "Effects/Plume.h"

#include "Components/PointLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/CollisionProfile.h"
#include "Engine/StaticMesh.h"
#include "Engine/VolumeTexture.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "RenderingThread.h"
#include "TextureResource.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructFireFX, Log, All);

namespace {
TAutoConsoleVariable<int32> CVarFireFX(TEXT("dc.FireFX"), 1,
                                       TEXT("1 (default): fires' flames, smoke plumes and light are drawn; 0: not."));
TAutoConsoleVariable<int32> CVarFlameDebug(TEXT("dc.FireFX.Debug"), 0,
                                           TEXT("Flames: 0 as they are; 1 where there is flame (white); 2 its smoke-shrouded "
                                                "parts (white); 4 their boxes tinted; 6 none drawn."));

constexpr float kStep = 0.5f;  // s between the plumes' steps and drawings
constexpr double kSigma = 5.670374419e-8;
// Hydrocarbon pool fires (Mudan & Croce, SFPE Handbook): the emissive power of their clear, luminous flame and of the
// black smoke that shrouds more of it the bigger the fire is, W/m^2.
constexpr double kClearSEP = 140e3, kSmokeSEP = 20e3;
constexpr double kHeatOfCombustion = 44e6;  // J/kg: gasoline 43.7, diesel 44.4 MJ/kg
constexpr double kPropaneSoot = 0.024;      // kg of soot a kg of propane (SFPE Handbook), for LPG fireballs
constexpr double kSootExtinction = 8700;    // m^2/kg (Effects/Plume.h)
// Flaming soot scatters about a fifth of the light it takes out of the beam (0.2-0.3 measured): black smoke, grey
// where the sun is on it.
const FLinearColor kSootAlbedo(0.22f, 0.21f, 0.20f);
constexpr double kAmbient = 293.15;

FVector WindNow() {
    float S = 3, D = 30;
    if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("dc.Wind.Speed"))) S = V->GetFloat();
    if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("dc.Wind.Direction"))) D = V->GetFloat();
    const float R = FMath::DegreesToRadians(D);
    return FVector(S * FMath::Cos(R), S * FMath::Sin(R), 0);
}

float SeedOf(const FVector& P) { return FMath::Frac(FMath::Abs(P.X * 0.000731 + P.Y * 0.000419 + P.Z * 0.000113)) * 37.f; }

// The mean luminance (cd/m^2) of a flame's surface as the material draws it: its clear soot, normally spread round its
// mean temperature by 11 % (one standard deviation), times the clear share (the smoke-shrouded rest is too cool to
// count), at its emissivity.
double FlameLuminance(double Kelvin, double Clear, double Emissivity) {
    static constexpr double Z[5] = {-2, -1, 0, 1, 2}, W[5] = {0.054, 0.242, 0.399, 0.242, 0.054};
    double L = 0;
    for (int32 I = 0; I < 5; ++I) L += W[I] / 0.991 * dc::effects::blackbody(Kelvin * (1 + 0.11 * Z[I])).luminance;
    return L * Clear * Emissivity;
}

// The normal distribution's quantile of P (logistic approximation, within 0.05 between 2 and 98 %).
float Probit(double P) {
    P = FMath::Clamp(P, 0.01, 0.99);
    return float(FMath::Loge(P / (1 - P)) / 1.702);
}
}  // namespace

void ADestructEffects::GatherFires(TArray<FFlameDraw>& Flames, TArray<FFireSmoke>& Smoke, TArray<FVector4>& RoomGlows) const {
    UWorld* W = GetWorld();
    if (ADestructFuel* Fuel = ADestructFuel::Get(W, false)) {
        for (const ADestructFuel::FPoolFireView& P : Fuel->PoolFires()) {
            if (P.HrrW <= 0 || P.FlameLengthM <= 0) continue;
            const double D = FMath::Max(P.DiameterM, 0.2);
            FFlameDraw F;
            F.What = TEXT("pool");
            // An ellipse of the burning area, in its bounding box's proportions.
            const double BX = FMath::Max(P.Hi.X - P.Lo.X, 20.0), BY = FMath::Max(P.Hi.Y - P.Lo.Y, 20.0);
            const double K = FMath::Min(1.0, FMath::Sqrt(FMath::Max(P.AreaM2, 0.03) * 1e4 / (PI * 0.25 * BX * BY)));
            F.Base = P.Base;
            F.HalfW = float(0.5 * BX * K);
            F.HalfD = float(0.5 * BY * K);
            F.Length = float(100 * P.FlameLengthM);
            const FVector T = P.TiltDir.GetSafeNormal2D();
            F.Lean = FVector2D(T.X, T.Y) * FMath::Tan(P.TiltRad);
            const double E = P.EmissivePowerWm2;
            F.Clear = float(FMath::Clamp((E - kSmokeSEP) / (kClearSEP - kSmokeSEP), 0.08, 1.0));
            F.Kelvin = float(FMath::Pow(FMath::Max(E, kClearSEP) / kSigma, 0.25));
            F.Kappa = 2.0f;  // gasoline's k beta (Babrauskas): a 10 m flame is black-body thick
            F.PuffHz = float(1.5 / FMath::Sqrt(D));  // Cetegen & Ahmed 1993
            F.Seed = SeedOf(P.Base);
            F.Power = P.HrrW;
            Flames.Add(F);
            // Its smoke: from the flames' tip, with what they don't radiate.
            const double L = P.FlameLengthM;
            const double Radiated = FMath::Clamp(E * (PI * D * L + 0.25 * PI * D * D) / P.HrrW, 0.1, 0.45);
            FFireSmoke S;
            S.Top = P.Base / 100.0 + FVector(T.X * L * FMath::Sin(P.TiltRad), T.Y * L * FMath::Sin(P.TiltRad), L * FMath::Cos(P.TiltRad));
            S.Diameter = D;
            S.Hrr = P.HrrW;
            S.Convective = 1 - Radiated;
            S.Soot = P.SootYield * P.HrrW / kHeatOfCombustion;
            Smoke.Add(S);
        }
        for (const ADestructFuel::FFireballView& B : Fuel->Fireballs()) {
            if (B.AgeS > B.DurationS || B.DiameterM <= 0) continue;
            FFlameDraw F;
            F.What = TEXT("fireball");
            F.Kind = 1;
            F.Base = B.Centre();
            F.HalfW = F.HalfD = float(50 * B.DiameterM);
            F.Length = float(100 * B.DiameterM);
            const double A = FMath::Clamp(B.AgeS / FMath::Max(B.DurationS, 0.1), 0.0, 1.0);
            F.Kelvin = float(FMath::Pow(FMath::Max(B.EmissivePowerWm2, 1e3) / kSigma, 0.25));
            F.Clear = float(1 - 0.7 * A * A);  // it smokes over as it burns out
            F.Kappa = 2.5f;
            F.PuffHz = 0;
            // A fireball radiates about a third of its heat (Roberts 1981: 0.25-0.4); the rest rises.
            const double Q = B.EmissivePowerWm2 * PI * B.DiameterM * B.DiameterM / 0.3;
            F.Seed = SeedOf(B.Ground);
            F.Power = Q;
            Flames.Add(F);
            FFireSmoke S;
            S.Top = B.Centre() / 100.0;
            S.Diameter = B.DiameterM;
            S.Hrr = Q;
            S.Soot = kPropaneSoot * Q / 46e6;
            Smoke.Add(S);
        }
        for (const ADestructFuel::FFlashFireView& FF : Fuel->FlashFires()) {
            // The flame front: the cells it reached in the last second and a half, newest first, at most 16.
            const double Burn = 1.5;
            int32 Drawn = 0;
            for (int32 I = FF.Cells.Num() - 1; I >= 0 && Drawn < 16; --I) {
                if (!FF.Arrival.IsValidIndex(I) || FF.Arrival[I] > FF.AgeS || FF.Arrival[I] < FF.AgeS - Burn) continue;
                FFlameDraw F;
                F.What = TEXT("flash");
                F.Base = FF.Cells[I] - FVector(0, 0, 50 * FF.CellM);
                F.HalfW = F.HalfD = float(60 * FF.CellM);
                F.Length = float(200 * FF.CellM * (1 - (FF.AgeS - FF.Arrival[I]) / Burn));
                F.Kelvin = 1300;
                F.Clear = 0.85f;
                F.Kappa = 0.6f;  // a premixed front: thin, bluish where it is clean, yellow where it is rich
                F.PuffHz = 2;
                F.Seed = SeedOf(FF.Cells[I]);
                F.Power = 1e6 * FF.CellM * FF.CellM;  // about a MW a square metre of front
                Flames.Add(F);
                ++Drawn;
            }
        }
    }
    for (TActorIterator<ADestructBuilding> It(W); It; ++It) {
        const UDestructFire* Fire = UDestructFire::Find(*It);
        if (!Fire || !Fire->IsBurning()) continue;
        TArray<FFireRoomView> Rooms;
        TArray<FFireOpeningView> Openings;
        Fire->Rooms(Rooms);
        Fire->Openings(Openings);
        // The rooms' own flames, as the fire model's stand-ins draw them (DestructFire.cpp, which leaves them out while
        // the effects draw fires): glows round where it started, or all over a fully involved room's floor.
        for (const FFireRoomView& R : Rooms) {
            if (R.HrrW < 2e4) continue;
            const bool bAll = R.Phase == dc::fire::FirePhase::Developed || R.Phase == dc::fire::FirePhase::Decay;
            const double Mw = R.HrrW / 1e6, Spread = 100.0 * FMath::Sqrt(Mw);
            const int32 N = FMath::Clamp(static_cast<int32>(Mw / 0.5) + 1, 1, 6);
            for (int32 K = 0; K < N; ++K) {
                const FVector P = bAll ? FVector(FMath::FRandRange(R.Box.Min.X, R.Box.Max.X), FMath::FRandRange(R.Box.Min.Y, R.Box.Max.Y),
                                                 R.Box.Min.Z + FMath::FRandRange(20.0, 150.0))
                                       : R.FireAt + FVector(FMath::FRandRange(-Spread, Spread), FMath::FRandRange(-Spread, Spread),
                                                            FMath::FRandRange(20.0, 40.0 + 80.0 * FMath::Sqrt(Mw)));
                RoomGlows.Add(FVector4(P, FMath::Clamp(40.0 + 60.0 * FMath::Sqrt(Mw), 40.0, 200.0)));
            }
        }
        // Its smoke, all one plume: what leaves through every opening to outside, at the heat-weighted top of its
        // flames (or of the openings, before there are any).
        FFireSmoke Smk;
        Smk.Key = *It;
        FVector TopSum = FVector::ZeroVector;
        double TopW = 0, Width2 = 0;
        // Flames out of windows side by side on one storey and facade make one flame (they merge above the soffit).
        struct FRun {
            FVector N = FVector::ZeroVector, T = FVector::ZeroVector, Origin = FVector::ZeroVector;
            double A0 = 0, A1 = 0, Sill = 0, Soffit = 0, Neutral = 0, LengthW = 0, OutW = 0, DepthW = 0, KW = 0, W = 0;
        };
        TArray<FRun> Runs;
        for (const FFireOpeningView& O : Openings) {
            if (!O.bOpen || !O.bOutside || O.WidthCm <= 0) continue;
            const FVector N = O.Normal.GetSafeNormal2D();
            const FVector Inside = O.Centre - N * 50.0;
            const FFireRoomView* R = nullptr;
            for (const FFireRoomView& Room : Rooms)
                if (Room.Box.IsInsideOrOn(Inside)) R = &Room;
            const double Tu = R ? R->UpperK : kAmbient;
            const double Out = FMath::Max(O.OutflowKgS, 0.0);
            // Soot out: the smoke's volume flow (its density from its temperature) times its soot (its extinction
            // over soot's mass extinction).
            if (R) Smk.Soot += Out * Tu / (kAmbient * 1.204) * R->Extinction / kSootExtinction;
            // The flames' heat: the fire model's burning outside, or, for a room burning short of air, the Annex B flame
            // its length stands for (B.4.1 turned round: Q = Av 0.45 sqrt(g heq) ((LL/heq + 1)/2.37)^1.5 MW).
            const double Heq = FMath::Max(O.SoffitZ - O.SillZ, 10.0) / 100.0, LL = FMath::Max(O.FlameLengthCm, 0.0) / 100.0;
            const double Flame = LL > 0.1 ? FMath::Max(O.FlameW, 1e6 * O.WidthCm / 100.0 * Heq * 0.45 * FMath::Sqrt(9.81 * Heq) *
                                                                   FMath::Pow((LL / Heq + 1) / 2.37, 1.5))
                                          : 0.0;
            const double Heat = Out * 1005 * FMath::Max(Tu - kAmbient, 0.0) + Flame;
            Smk.Hrr += Heat;
            Width2 += FMath::Square(O.WidthCm / 100.0);
            FVector Top(O.Centre.X, O.Centre.Y, O.SoffitZ + FMath::Max(O.FlameLengthCm, 0.0));
            TopSum += Top * Heat;
            TopW += Heat;
            if (Flame <= 0) continue;
            const FVector T(-N.Y, N.X, 0);
            FRun* Run = nullptr;
            for (FRun& Q : Runs) {
                if (FVector::DotProduct(Q.N, N) < 0.95 || FMath::Abs(Q.Soffit - O.SoffitZ) > 30 ||
                    FMath::Abs(FVector::DotProduct(O.Centre - Q.Origin, N)) > 60)
                    continue;
                const double A = FVector::DotProduct(O.Centre - Q.Origin, Q.T);
                if (A - 0.5 * O.WidthCm < Q.A1 + 250 && A + 0.5 * O.WidthCm > Q.A0 - 250) {
                    Run = &Q;
                    Q.A0 = FMath::Min(Q.A0, A - 0.5 * O.WidthCm);
                    Q.A1 = FMath::Max(Q.A1, A + 0.5 * O.WidthCm);
                    break;
                }
            }
            if (!Run) {
                Run = &Runs.AddDefaulted_GetRef();
                Run->N = N, Run->T = T, Run->Origin = O.Centre;
                Run->A0 = -0.5 * O.WidthCm, Run->A1 = 0.5 * O.WidthCm;
                Run->Sill = O.SillZ, Run->Soffit = O.SoffitZ;
            }
            Run->Neutral += FMath::Clamp(O.NeutralZ, O.SillZ, O.SoffitZ) * Flame;
            Run->LengthW += O.FlameLengthCm * Flame;
            Run->OutW += O.FlameOutCm * Flame;
            Run->DepthW += O.FlameDepthCm * Flame;
            Run->KW += O.FlameK * Flame;
            Run->W += Flame;
        }
        for (const FRun& Q : Runs) {
            // EN 1991-1-2 Annex B, no forced draught, a wall above: out of the openings' upper part (above the neutral
            // plane), the axis as far off the wall and the flame as deep as the fire model gives them (B.4.1: a third
            // and two thirds of the opening's height for a wide one).
            const double H = FMath::Max(Q.Soffit - Q.Sill, 50.0);
            const double Off = Q.OutW > 0 ? Q.OutW / Q.W : H / 3, Depth = Q.DepthW > 0 ? Q.DepthW / Q.W : 2 * H / 3;
            const double Z0 = FMath::Min(Q.Neutral / Q.W, Q.Soffit - 0.2 * H);
            FFlameDraw F;
            F.What = TEXT("window");
            F.HalfW = float(0.5 * (Q.A1 - Q.A0));
            F.HalfD = float(FMath::Max(0.5 * Depth, 20.0));
            F.Axis = FVector2D(Q.T.X, Q.T.Y);
            const FVector Mid = Q.Origin + Q.T * 0.5 * (Q.A0 + Q.A1);
            F.Base = FVector(Mid.X, Mid.Y, Z0) + Q.N * Off;
            F.Length = float(Q.Soffit + Q.LengthW / Q.W - Z0);
            F.Kelvin = float(FMath::Max(Q.KW / Q.W, 900.0));
            F.Clear = 0.55f;  // flames out of a room burning short of air carry its black smoke
            F.Kappa = 1.2f;
            F.PuffHz = float(1.5 / FMath::Sqrt(FMath::Max(H / 100.0, 0.3)));
            F.Seed = SeedOf(Mid);
            F.Power = Q.W;
            Flames.Add(F);
        }
        if (Smk.Hrr < 2e4 && Smk.Soot < 1e-5) continue;
        Smk.Top = (TopW > 0 ? TopSum / TopW : It->GetActorLocation()) / 100.0;
        Smk.Diameter = FMath::Max(FMath::Sqrt(Width2), 0.5);
        Smk.Hrr /= 0.7;  // all the heat that leaves is convected (the plume takes Convective's 0.7 of this)
        Smoke.Add(Smk);
    }
    Flames.Sort([](const FFlameDraw& A, const FFlameDraw& B) { return A.Power > B.Power; });
}

void ADestructEffects::StreamFlames(const TArray<FVector>& Path, TFunctionRef<double(double)> RadiusCm, double PowerW) {
    if (!DrawsFires() || Path.Num() < 2) return;
    double Length = 0;
    for (int32 I = 1; I < Path.Num(); ++I) Length += FVector::Dist(Path[I - 1], Path[I]);
    constexpr double kBare = 60;  // cm: the fuel leaves the nozzle faster than flame can stand on it
    if (Length <= kBare) return;
    // A row of flames standing on the stream, each as wide as its stretch of it, leaning the way it goes.
    const int32 N = FMath::Clamp(FMath::CeilToInt32((Length - kBare) / 180.0), 1, 12);
    auto At = [&](double Along) {
        for (int32 I = 1; I < Path.Num(); ++I) {
            const double Step = FVector::Dist(Path[I - 1], Path[I]);
            if (Along <= Step) return FVector(FMath::Lerp(Path[I - 1], Path[I], Along / FMath::Max(Step, 1e-3)));
            Along -= Step;
        }
        return Path.Last();
    };
    const double Each = (Length - kBare) / N;
    for (int32 K = 0; K < N; ++K) {
        const double Out = kBare + (K + 0.5) * Each, R = RadiusCm(Out);
        const FVector A = At(Out - 0.5 * Each), B = At(Out + 0.5 * Each);
        const FVector Way = (B - A).GetSafeNormal2D(1e-4, FVector::ForwardVector);
        FFlameDraw F;
        F.What = TEXT("stream");
        F.Base = FVector(0.5 * (A.X + B.X), 0.5 * (A.Y + B.Y), FMath::Min(A.Z, B.Z) - 0.5 * R);
        F.Axis = FVector2D(Way.X, Way.Y);
        F.HalfW = float(0.6 * FVector::Dist2D(A, B) + R);
        F.HalfD = float(1.3 * R);
        F.Length = float(FMath::Abs(A.Z - B.Z) + R + FMath::Min(0.12 * Out, 160.0));  // billowing up more the longer it has burnt
        F.Lean = FVector2D(Way.X, Way.Y) * 0.6;
        F.Kelvin = 1330;
        F.Clear = float(FMath::Clamp(1.0 - 0.02 * Out / 100.0, 0.6, 1.0));
        F.Kappa = 3;
        F.PuffHz = float(1.5 / FMath::Sqrt(FMath::Max(2 * R / 100.0, 0.05)));
        F.Seed = SeedOf(FVector(137.0 * K, 0, 0));
        F.Power = PowerW / N;
        ToolFlames.Add(F);
    }
}

void ADestructEffects::MoltenSpot(const FVector& At, float RadiusCm, float Kelvin) {
    if (!DrawsFires()) return;
    FFlameDraw F;
    F.What = TEXT("molten");
    F.Kind = 1;
    F.Base = At;
    F.HalfW = F.HalfD = RadiusCm;
    F.Length = 2 * RadiusCm;
    F.Kelvin = Kelvin;
    F.Clear = 1;
    F.Kappa = 100.0f / RadiusCm * 3.0f;  // as good as solid
    F.PuffHz = 4;
    F.Seed = SeedOf(At);
    ToolFlames.Add(F);
}

void ADestructEffects::DrawFlames(const TArray<FFlameDraw>& Flames) {
    const int32 N = FMath::Min(Flames.Num(), kMaxFlames);
    if (N > 0 && !FlameMaterial) {
        if (!bFlamesMissing) UE_LOG(LogDestructFireFX, Warning, TEXT("M_FlameVolume is missing (tools/editor/make_effects.py): no flames"));
        bFlamesMissing = true;
        return;
    }
    if (N > 0 && !NoiseTexture) NoiseTexture = MakeNoise();
    const float Debug = float(CVarFlameDebug.GetValueOnGameThread());
    while (FlameBoxes.Num() < N) {
        UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(FlameMaterial, this);
        if (NoiseTexture) M->SetTextureParameterValue(TEXT("Noise"), NoiseTexture);
        UStaticMeshComponent* Box = NewObject<UStaticMeshComponent>(this);
        Box->SetMobility(EComponentMobility::Movable);
        Box->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube")));
        Box->SetMaterial(0, M);
        Box->SetCollisionProfileName(UCollisionProfile::NoCollision_ProfileName);
        Box->SetCanEverAffectNavigation(false);
        Box->SetCastShadow(false);
        Box->bForceDisableNanite = true;  // (as the dust boxes: not through AVBOIT)
        Box->bVisibleInRayTracing = false;
        Box->bAffectDynamicIndirectLighting = false;
        Box->bAffectDistanceFieldLighting = false;
        // Over the smoke (each box is sorted as one); the march dithers, so the smoke shows through the flame's thin
        // parts (make_effects.py).
        Box->SetTranslucentSortPriority(2);
        Box->SetupAttachment(RootComponent);
        Box->RegisterComponent();
        FlameBoxes.Add(Box);
        FlameMaterials.Add(M);
    }
    for (int32 I = 0; I < FlameBoxes.Num(); ++I) {
        UStaticMeshComponent* Box = FlameBoxes[I];
        if (I >= N) {
            if (Box->IsVisible()) Box->SetVisibility(false);
            continue;
        }
        const FFlameDraw& F = Flames[I];
        FVector Lo, Hi;
        if (F.Kind == 1) {
            const FVector R(1.35 * F.HalfW);
            Lo = F.Base - R, Hi = F.Base + R;
        } else {
            const double R = 1.35 * FMath::Max(F.HalfW, F.HalfD), Top = 1.4 * F.Length;
            const FVector Tip(F.Lean.X * Top, F.Lean.Y * Top, 0);
            Lo = F.Base + FVector(FMath::Min(0.0, Tip.X) - R, FMath::Min(0.0, Tip.Y) - R, -0.05 * F.Length);
            Hi = F.Base + FVector(FMath::Max(0.0, Tip.X) + R, FMath::Max(0.0, Tip.Y) + R, Top);
        }
        const FVector Size = Hi - Lo;
        Box->SetWorldTransform(FTransform(FQuat::Identity, 0.5 * (Lo + Hi), Size / 100.0));
        if (!Box->IsVisible()) Box->SetVisibility(true);
        UMaterialInstanceDynamic* M = FlameMaterials[I];
        M->SetVectorParameterValue(TEXT("BoxMin"), FLinearColor(Lo.X, Lo.Y, Lo.Z, 0));
        M->SetVectorParameterValue(TEXT("BoxSize"), FLinearColor(Size.X, Size.Y, Size.Z, 0));
        M->SetVectorParameterValue(TEXT("Base"), FLinearColor(F.Base.X, F.Base.Y, F.Base.Z, 0));
        M->SetVectorParameterValue(TEXT("Shape"), FLinearColor(F.HalfW, F.HalfD, F.Length, float(F.Kind)));
        M->SetVectorParameterValue(TEXT("Axis"), FLinearColor(float(F.Axis.X), float(F.Axis.Y), float(F.Lean.X), float(F.Lean.Y)));
        M->SetVectorParameterValue(TEXT("Heat"), FLinearColor(F.Kelvin, Probit(F.Clear), F.Kappa, F.PuffHz));
        M->SetScalarParameterValue(TEXT("Seed"), F.Seed);
        M->SetScalarParameterValue(TEXT("Debug"), Debug);
    }
    // Light: the brightest few, as points at their middle, in candela from their luminous flux (a Lambertian
    // surface: pi x area x mean luminance), flickering at their puffing rate.
    TArray<TPair<double, int32>> ByFlux;
    for (int32 I = 0; I < N; ++I) {
        const FFlameDraw& F = Flames[I];
        const double A = F.Kind == 1 ? 4 * PI * FMath::Square(F.HalfW / 100.0)
                                     : PI * (F.HalfW + F.HalfD) / 100.0 * F.Length / 100.0 * 0.7 + PI * F.HalfW * F.HalfD / 1e4;
        const double Thick = 1 - FMath::Exp(-F.Kappa * 2 * FMath::Max(F.HalfW, F.HalfD) / 100.0);
        ByFlux.Add({PI * A * FlameLuminance(F.Kelvin, F.Clear, Thick), I});
    }
    ByFlux.Sort([](const TPair<double, int32>& A, const TPair<double, int32>& B) { return A.Key > B.Key; });
    while (FireLights.Num() < FMath::Min(kFireLights, N)) {
        UPointLightComponent* L = NewObject<UPointLightComponent>(this);
        L->SetMobility(EComponentMobility::Movable);
        L->SetIntensityUnits(ELightUnits::Candelas);
        L->SetCastShadows(false);
        L->SetupAttachment(RootComponent);
        L->RegisterComponent();
        FireLights.Add(L);
    }
    for (int32 K = 0; K < FireLights.Num(); ++K) {
        UPointLightComponent* L = FireLights[K];
        if (K >= ByFlux.Num() || ByFlux[K].Key <= 0) {
            if (L->IsVisible()) L->SetVisibility(false);
            continue;
        }
        const FFlameDraw& F = Flames[ByFlux[K].Value];
        const double Flicker = 1 + 0.15 * FMath::Sin(2 * PI * FMath::Max(F.PuffHz, 0.3f) * FireTime + F.Seed);
        const double Cd = ByFlux[K].Key / (4 * PI) * Flicker;
        const Eigen::Vector3d Col = dc::effects::blackbody(F.Kelvin * 1.1).colour;
        const FVector C(Col.x(), Col.y(), Col.z());
        const double Top = FMath::Max3(C.X, C.Y, C.Z);
        L->SetWorldLocation(F.Kind == 1 ? F.Base : F.Base + FVector(F.Lean.X, F.Lean.Y, 1.0) * 0.4 * F.Length);
        L->SetLightColor(FLinearColor(float(C.X / Top), float(C.Y / Top), float(C.Z / Top)));
        L->SetIntensity(float(Cd));
        // Out to where it lights things to 0.05 lux (a little under full moonlight).
        L->SetAttenuationRadius(float(FMath::Clamp(FMath::Sqrt(Cd / 0.05), 20.0, 3000.0) * 100.0));
        L->SetSourceRadius(FMath::Max(F.HalfW, F.HalfD));
        if (!L->IsVisible()) L->SetVisibility(true);
    }
}

void ADestructEffects::OpenSmoke(const FFireSmoke& S) {
    if (!DustMaterial) return;
    if (!NoiseTexture) NoiseTexture = MakeNoise();
    FSmokeSite Site;
    Site.Plume = MakeShared<dc::effects::SmokePlume>(dc::effects::PlumeSettings());
    Site.At = S.Top;
    Site.Key = S.Key;
    Site.Diameter = S.Diameter;
    FHitResult Hit;
    FCollisionQueryParams Q(SCENE_QUERY_STAT(DcSmokeGround), false);
    if (S.Key) Q.AddIgnoredActor(static_cast<const AActor*>(S.Key));
    const FVector At = S.Top * 100.0;
    Site.Ground = GetWorld()->LineTraceSingleByChannel(Hit, At, At - FVector(0, 0, 50000), ECC_WorldStatic, Q) ? Hit.ImpactPoint.Z / 100.0 : 0.0;
    // To start with, a box from 1.5 m cells for a room's smoke to 5 m for a big pool's, the fire a fifth of the way in
    // from its upwind side; the worker grows it as the smoke spreads.
    Site.Cell = FMath::Clamp(1.5 + 0.25 * S.Diameter, 1.5, 5.0);
    const FVector Wind = WindNow().GetSafeNormal2D();
    const double Half = 0.5 * kSmokeNX * Site.Cell;
    Site.Min = FVector(S.Top.X - Half + Wind.X * 0.6 * Half, S.Top.Y - Half + Wind.Y * 0.6 * Half, Site.Ground);
    Site.BakedMin = Site.Min * 100.0;
    Site.BakedCell = Site.Cell;
    UVolumeTexture* T = UVolumeTexture::CreateTransient(kSmokeNX, kSmokeNX, kSmokeNZ, PF_FloatRGBA);
    if (!T) return;
    T->SRGB = false;
    T->AddressMode = TA_Clamp;
    T->Filter = TF_Bilinear;
    T->UpdateResource();
    UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(DustMaterial, this);
    M->SetTextureParameterValue(TEXT("Dust"), T);
    if (NoiseTexture) M->SetTextureParameterValue(TEXT("Noise"), NoiseTexture);
    M->SetVectorParameterValue(TEXT("Dims"), FLinearColor(kSmokeNX, kSmokeNX, kSmokeNZ, 0));
    M->SetVectorParameterValue(TEXT("Albedo"), kSootAlbedo);
    UStaticMeshComponent* Box = NewObject<UStaticMeshComponent>(this);
    Box->SetMobility(EComponentMobility::Movable);
    Box->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube")));
    Box->SetMaterial(0, M);
    Box->SetCollisionProfileName(UCollisionProfile::NoCollision_ProfileName);
    Box->SetCanEverAffectNavigation(false);
    Box->SetCastShadow(false);
    Box->bForceDisableNanite = true;  // (as the dust boxes: not through AVBOIT)
    Box->bVisibleInRayTracing = false;
    Box->bAffectDynamicIndirectLighting = false;
    Box->bAffectDistanceFieldLighting = false;
    Box->SetupAttachment(RootComponent);
    Box->RegisterComponent();
    Box->SetVisibility(false);  // until the first step's data are in
    UE_LOG(LogDestructFireFX, Log, TEXT("smoke plume %d: from (%.0f, %.0f, %.0f) m%s, %.1f MW, %.0f g/s of soot"), SmokeSites.Num(), S.Top.X,
           S.Top.Y, S.Top.Z, S.Key ? *FString::Printf(TEXT(" (%s)"), *static_cast<const AActor*>(S.Key)->GetName()) : TEXT(""), S.Hrr / 1e6,
           1e3 * S.Soot);
    SmokeSites.Add(MoveTemp(Site));
    SmokeTextures.Add(T);
    SmokeMaterials.Add(M);
    SmokeBoxes.Add(Box);
}

void ADestructEffects::CloseSmoke(int32 I) {
    const FSmokeSite& S = SmokeSites[I];
    UE_LOG(LogDestructFireFX, Log, TEXT("smoke plume %d gone after %.0f s: %.1f kg of soot let out"), I, S.Plume->time(), S.Plume->put());
    if (UStaticMeshComponent* Box = SmokeBoxes[I]) Box->DestroyComponent();
    SmokeSites.RemoveAt(I);
    SmokeTextures.RemoveAt(I);
    SmokeMaterials.RemoveAt(I);
    SmokeBoxes.RemoveAt(I);
}

void ADestructEffects::FeedSmoke(const TArray<FFireSmoke>& Smoke) {
    // Fires within 8 m of each other make one plume (the windows of one burning floor, the pools of one spill).
    TArray<FFireSmoke> Merged;
    for (const FFireSmoke& S : Smoke) {
        FFireSmoke* Near = nullptr;
        for (FFireSmoke& M : Merged)
            if (S.Key ? M.Key == S.Key : !M.Key && FVector::Dist(M.Top, S.Top) < 8.0) Near = &M;
        if (!Near) {
            Merged.Add(S);
            continue;
        }
        const double H = Near->Hrr + S.Hrr;
        if (H > 0) {
            Near->Top = (Near->Top * Near->Hrr + S.Top * S.Hrr) / H;
            Near->Convective = (Near->Convective * Near->Hrr + S.Convective * S.Hrr) / H;
        }
        Near->Hrr = H;
        Near->Diameter = FMath::Sqrt(FMath::Square(Near->Diameter) + FMath::Square(S.Diameter));
        Near->Soot += S.Soot;
    }
    for (FSmokeSite& Site : SmokeSites) Site.bFed = false;
    TArray<dc::effects::PlumeSource> Sources;
    Sources.SetNum(SmokeSites.Num());
    for (const FFireSmoke& S : Merged) {
        // Its plume: the building's, or the nearest fuel fire's within two of its diameters (a spill's fire moves as
        // it spreads and leans).
        int32 Best = INDEX_NONE;
        for (int32 I = 0; I < SmokeSites.Num(); ++I) {
            const FSmokeSite& Site = SmokeSites[I];
            if (Site.Key != S.Key) continue;
            const double D = FVector::Dist(Site.At, S.Top);
            if (!S.Key && D > FMath::Max(15.0, 2 * FMath::Max(S.Diameter, Site.Diameter))) continue;
            if (Best == INDEX_NONE || D < FVector::Dist(SmokeSites[Best].At, S.Top)) Best = I;
        }
        if (Best == INDEX_NONE && SmokeSites.Num() < kMaxSmoke) {
            OpenSmoke(S);
            Best = SmokeSites.Num() - 1;
            Sources.SetNum(SmokeSites.Num());
        }
        if (Best == INDEX_NONE) {  // full: to the nearest
            for (int32 I = 0; I < SmokeSites.Num(); ++I)
                if (Best == INDEX_NONE || FVector::Dist(SmokeSites[I].At, S.Top) < FVector::Dist(SmokeSites[Best].At, S.Top)) Best = I;
            if (Best == INDEX_NONE) continue;
        }
        dc::effects::PlumeSource& P = Sources[Best];
        const double H = P.hrr + S.Hrr;
        const Eigen::Vector3d Top(S.Top.X, S.Top.Y, S.Top.Z);
        P.top = P.hrr > 0 && H > 0 ? Eigen::Vector3d((P.top * P.hrr + Top * S.Hrr) / H) : Top;
        P.convective = H > 0 ? (P.convective * P.hrr + S.Convective * S.Hrr) / H : S.Convective;
        P.diameter = P.hrr > 0 ? FMath::Sqrt(P.diameter * P.diameter + S.Diameter * S.Diameter) : S.Diameter;
        P.hrr = H;
        P.soot += S.Soot;
        SmokeSites[Best].bFed = true;
        SmokeSites[Best].At = FVector(P.top.x(), P.top.y(), P.top.z());
        SmokeSites[Best].Diameter = P.diameter;
    }
    for (int32 I = 0; I < SmokeSites.Num(); ++I) {
        FSmokeSite& Site = SmokeSites[I];
        Site.Plume->setSource(Site.bFed ? Sources[I] : dc::effects::PlumeSource());
        Site.Hrr = Site.bFed ? Sources[I].hrr : 0.0;
    }
}

void ADestructEffects::JoinFires() {
    if (SmokeTask.IsValid()) SmokeTask.Wait();
    SmokeTask = UE::Tasks::FTask();
}

void ADestructEffects::StepFires(float Dt) {
    FireTime += Dt;
    // The fire model's stand-in glows step aside while the effects draw its flames (set on each change only, so a
    // console setting holds until then).
    if (const int8 Want = DrawsFires() ? 0 : 1; Want != StandInsSet) {
        static IConsoleVariable* const StandIns = IConsoleManager::Get().FindConsoleVariable(TEXT("dc.Fire.StandInFlames"));
        if (StandIns) StandIns->Set(int32(Want), ECVF_SetByCode);
        StandInsSet = Want;
    }
    if (CVarFireFX.GetValueOnGameThread() == 0) {
        if (LastFlames.Num() || NumToolFlames) {
            LastFlames.Reset();
            NumToolFlames = 0;
            DrawFlames(LastFlames);
        }
        ToolFlames.Reset();
        for (UStaticMeshComponent* Box : SmokeBoxes)
            if (Box && Box->IsVisible()) Box->SetVisibility(false);  // (shown again at the next bake)
        return;
    }
    FireClock += Dt;
    const bool bRound = FireClock >= kStep;
    if (bRound) {
        JoinFires();
        // What the last step drew, to the smoke boxes' textures.
        for (int32 I = 0; I < SmokeSites.Num(); ++I) {
            FSmokeSite& S = SmokeSites[I];
            if (!S.bBaked) continue;
            S.bBaked = false;
            UMaterialInstanceDynamic* M = SmokeMaterials[I];
            const FVector Size = FVector(kSmokeNX, kSmokeNX, kSmokeNZ) * S.BakedCell * 100.0;
            M->SetVectorParameterValue(TEXT("BoxMin"), FLinearColor(S.BakedMin.X, S.BakedMin.Y, S.BakedMin.Z, 0));
            M->SetVectorParameterValue(TEXT("BoxSize"), FLinearColor(Size.X, Size.Y, Size.Z, 0));
            M->SetVectorParameterValue(TEXT("CloudLo"), FLinearColor(S.BakedLo.X, S.BakedLo.Y, S.BakedLo.Z, 0));
            M->SetVectorParameterValue(TEXT("CloudHi"), FLinearColor(S.BakedHi.X, S.BakedHi.Y, S.BakedHi.Z, 0));
            if (UStaticMeshComponent* Box = SmokeBoxes[I]) {
                Box->SetWorldTransform(FTransform(FQuat::Identity, S.BakedMin + 0.5 * Size, Size / 100.0));
                Box->SetVisibility(S.bAny);
            }
            UVolumeTexture* T = SmokeTextures[I];
            TArray<FFloat16>* Data = new TArray<FFloat16>(MoveTemp(S.Baked));
            const int32 NX = kSmokeNX, NY = kSmokeNX, NZ = kSmokeNZ;
            ENQUEUE_RENDER_COMMAND(DcSmokeUpload)([T, Data, NX, NY, NZ](FRHICommandListImmediate& RHICmdList) {
                const FTextureResource* Res = T ? T->GetResource() : nullptr;
                if (Res && Res->TextureRHI && Data->Num() == 4 * NX * NY * NZ) {
                    const FUpdateTextureRegion3D Box(0, 0, 0, 0, 0, 0, NX, NY, NZ);
                    RHICmdList.UpdateTexture3D(Res->TextureRHI, 0, Box, NX * 8, NX * NY * 8, reinterpret_cast<const uint8*>(Data->GetData()));
                }
                delete Data;
            });
        }
        // Smoke that has all drifted away.
        for (int32 I = SmokeSites.Num() - 1; I >= 0; --I)
            if (!SmokeSites[I].bFed && SmokeSites[I].Plume->time() > 5 && (!SmokeSites[I].bAny || SmokeSites[I].Plume->elements().empty())) CloseSmoke(I);
        LastFlames.Reset();
        TArray<FFireSmoke> Smoke;
        TArray<FVector4> RoomGlows;  // where and how big (cm)
        GatherFires(LastFlames, Smoke, RoomGlows);
        FeedSmoke(Smoke);
        for (const FVector4& G : RoomGlows) Glow(FVector(G), float(G.W), FLinearColor(1.0f, 0.45f, 0.1f), 5e3f, kStep + 0.1f);
    }
    // The fire tools' first, so that a big fire's many flames don't leave them out.
    NumToolFlames = ToolFlames.Num();
    if (NumToolFlames) {
        ToolFlames.Append(LastFlames);
        DrawFlames(ToolFlames);
        ToolFlames.Reset();
    } else {
        DrawFlames(LastFlames);
    }
    if (SmokeSites.Num() == 0) return;
    UpdateLight();
    const FVector W = WindNow();
    for (UMaterialInstanceDynamic* M : SmokeMaterials) {
        M->SetVectorParameterValue(TEXT("Sun"), FLinearColor(SunDir.X, SunDir.Y, SunDir.Z, 0));
        M->SetVectorParameterValue(TEXT("SunE"), SunLux);
        M->SetVectorParameterValue(TEXT("Wind"), FLinearColor(W.X, W.Y, 0, 0));
    }
    if (!bRound) return;
    const double Step = FMath::Min(double(FireClock), 2.0 * kStep);
    FireClock = 0;
    const Eigen::Vector3d Wind(W.X, W.Y, 0), ToSun(SunDir.X, SunDir.Y, SunDir.Z);
    SmokeTask = UE::Tasks::Launch(
        UE_SOURCE_LOCATION,
        [this, Step, Wind, ToSun] {
            const double T0 = FPlatformTime::Seconds();
            std::vector<float> Out;
            const int32 N = kSmokeNX, NZ = kSmokeNZ;
            for (FSmokeSite& S : SmokeSites) {
                S.Plume->step(Step, Wind, S.Ground);
                Eigen::Vector3d Lo, Hi;
                S.bAny = S.Plume->bounds(Lo, Hi);
                if (S.bAny) {
                    // The smoke near a side of the box (but the ground): it grows by a quarter at a time, to 12 m
                    // cells, and moves to have it in the middle (its noise jumps then, a few times a fire).
                    const Eigen::Vector3d Org(S.Min.X, S.Min.Y, S.Min.Z);
                    const Eigen::Vector3d A = (Lo - Org) / S.Cell, B = (Hi - Org) / S.Cell;
                    // Once at its largest it stays where it is: smoke past its sides is not drawn.
                    if (S.Cell < 12 && (A.x() < 2 || A.y() < 2 || B.x() > N - 2 || B.y() > N - 2 || B.z() > NZ - 2)) {
                        const Eigen::Vector3d Need = (Hi - Lo) * 1.15 + Eigen::Vector3d::Constant(4 * S.Cell);
                        double Cell = S.Cell;
                        while (Cell < 12 && (Need.x() > N * Cell || Need.y() > N * Cell || Hi.z() - S.Ground > (NZ - 3) * Cell)) Cell *= 1.25;
                        S.Cell = FMath::Min(Cell, 12.0);
                        const Eigen::Vector3d C = 0.5 * (Lo + Hi);
                        S.Min = FVector(C.x() - 0.5 * N * S.Cell, C.y() - 0.5 * N * S.Cell, S.Ground);
                    }
                }
                Out.assign(std::size_t(4) * N * N * NZ, 0.f);
                const Eigen::Vector3d Origin(S.Min.X, S.Min.Y, S.Min.Z);
                if (S.bAny) S.Plume->splat(Origin, S.Cell, N, N, NZ, Out);
                dc::effects::bakeLight(Out, N, N, NZ, S.Cell, ToSun);
                S.Baked.SetNumUninitialized(int32(Out.size()));
                for (int32 K = 0; K < S.Baked.Num(); ++K) S.Baked[K] = FFloat16(Out[std::size_t(K)]);
                const Eigen::Vector3d Size = Eigen::Vector3d(N, N, NZ) * S.Cell;
                const Eigen::Vector3d L = S.bAny ? Eigen::Vector3d((Lo - Origin).cwiseMax(0.0) * 100.0) : Eigen::Vector3d::Zero();
                const Eigen::Vector3d H = S.bAny ? Eigen::Vector3d((Hi - Origin).cwiseMin(Size) * 100.0) : Eigen::Vector3d::Zero();
                S.BakedLo = FVector(L.x(), L.y(), L.z());
                S.BakedHi = FVector(H.x(), H.y(), H.z());
                S.BakedMin = S.Min * 100.0;
                S.BakedCell = S.Cell;
                S.bBaked = true;
            }
            SmokeStepMs = (FPlatformTime::Seconds() - T0) * 1e3;
        },
        UE::Tasks::ETaskPriority::BackgroundHigh);
}

bool ADestructEffects::DrawsFires() const { return FlameMaterial && CVarFireFX.GetValueOnGameThread() != 0; }

FString ADestructEffects::DescribeFires() const {
    if (SmokeTask.IsValid()) SmokeTask.Wait();  // the plumes are being stepped
    int32 Pool = 0, Window = 0, Ball = 0, Flash = 0;
    for (const FFlameDraw& F : LastFlames) {
        const FString W(F.What);
        Pool += W == TEXT("pool");
        Window += W == TEXT("window");
        Ball += W == TEXT("fireball");
        Flash += W == TEXT("flash");
    }
    int32 Lit = 0;
    double Brightest = 0;
    for (const UPointLightComponent* L : FireLights)
        if (L && L->IsVisible()) ++Lit, Brightest = FMath::Max(Brightest, double(L->Intensity));
    FString S = FString::Printf(TEXT("fires: %d flames (%d pool, %d window, %d fireball, %d flash front), %d lights (brightest %.3g cd), "
                                     "%d smoke plumes (a step %.1f ms)"),
                                LastFlames.Num(), Pool, Window, Ball, Flash, Lit, Brightest, SmokeSites.Num(), SmokeStepMs);
    if (NumToolFlames) S += FString::Printf(TEXT("; %d flames of the fire tools"), NumToolFlames);
    for (int32 I = 0; I < SmokeSites.Num(); ++I) {
        const FSmokeSite& Site = SmokeSites[I];
        const dc::effects::SmokePlume& P = *Site.Plume;
        double Top = 0, Reach = 0;
        for (const dc::effects::SmokePlume::Element& E : P.elements()) {
            if (P.settings().sootExtinction * E.soot / (PI * E.b * E.b * FMath::Max(E.h, 0.1)) < 0.01) continue;
            Top = FMath::Max(Top, E.x.z() - Site.Ground);
            Reach = FMath::Max(Reach, FMath::Sqrt(FMath::Square(E.x.x() - Site.At.X) + FMath::Square(E.x.y() - Site.At.Y)));
        }
        S += FString::Printf(TEXT("\n  plume %d: %s %.1f MW, %.1f kg of soot in the air (%.1f let out), smoke up to %.0f m and %.0f m downwind"),
                             I, Site.bFed ? TEXT("fed") : TEXT("out,"), Site.Hrr / 1e6, P.airborne(), P.put(), Top, Reach);
    }
    return S;
}
