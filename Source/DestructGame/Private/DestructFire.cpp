// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructFire.h"

#include "DcConvert.h"
#include "DestructCharacter.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "GameFramework/PlayerController.h"
#include "DestructBuilding.h"
#include "DestructEffects.h"
#include "DestructFuel.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "EngineUtils.h"
#include "Fuel/Bleve.h"
#include "Physics/Blast.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "Fire/FireCurves.h"
#include "Fire/FireMaterials.h"
#include "Fire/FireTools.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Structure/DynamicFrame.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructFire, Log, All);

using namespace dc::fire;

namespace {

TAutoConsoleVariable<float> CVarFireSpeed(TEXT("dc.Fire.Speed"), 1.f,
                                          TEXT("Fire seconds per game second (fires take tens of minutes; 60: a minute a second)."));
TAutoConsoleVariable<int32> CVarFireDebug(TEXT("dc.Fire.Debug"), 0,
                                          TEXT("1: draw each building's rooms on fire, their smoke, open windows, flames and hot members."));

TAutoConsoleVariable<int32> CVarStandInFlames(TEXT("dc.Fire.StandInFlames"), 1,
                                              TEXT("0: leave out the simple glows for building fires (something else draws their flames)."));

constexpr double kStep = 1.0;          // s of fire time per core step
constexpr double kHold = 2.0;          // s: an AddExposure holds this long without a fresh one
constexpr double kBudget = 0.004;      // s of wall clock per tick at most
constexpr double kMaxOwed = 120.0;     // s of fire time a building may fall behind before it is dropped
constexpr double kLogEvery = 60.0;     // s of fire time between progress lines

double C(double K) { return K - 273.15; }
// A building's box in the world. (Its meshes have no collision, and the default box counts only colliding parts.)
FBox Bounds(const ADestructBuilding* B) { return B->GetComponentsBoundingBox(true); }

// Fires outside buildings (UDestructFireWorld).
constexpr double kOutsideStep = 1.0;  // s of game time between fires outside handed to the buildings
constexpr double kOutsideMin = 2.5e3; // W/m^2 over the surroundings' below which a window is let go (far below
                                      // what cracks glass or lights wood: 12 kW/m^2 piloted, Babrauskas)
constexpr double kReachFlux = 5e3;    // W/m^2: a pool fire reaches a building as far as its flames give this, point-source
constexpr double kFlashLocal = 2.0;   // s a flash fire burns at a point as its front goes by (a few seconds: TNO, CPR 14E)
constexpr double kFlashSep = 173e3;   // W/m^2: a hydrocarbon flash fire's surface emissive power (TNO Yellow Book)
constexpr double kFlameGasK = 273.15 + 900.0;  // in a hydrocarbon flame: EN 1991-1-2 Annex C's cap

// The player's fire tools (UDestructFireWorld::ToolFlame, Burst). An oxy-fuel cutting flame is about 3,100 C and puts
// MW/m^2 on the spot it plays on; the thermal lance's burning iron is hotter and its flame far bigger.
constexpr double kGlassTorchS = 2.0;   // s on float glass before its cracks run and it falls out (6 mm heated 400 K
constexpr double kGlassLanceS = 1.0;   // takes about 5 MJ/m^2: a second or two at such a flux)
constexpr double kContentsS = 1.0;     // paper, fabric and foam under it light in well under a second (piloted, thermally
                                       // thick: t = pi/4 k rho c (Tig - T0)^2 / q^2, milliseconds at 1 MW/m^2); held 1 s
constexpr double kTimberTorchS = 6.0;  // a timber member's face: its char started and a flame on it that stays
constexpr double kTimberLanceS = 3.0;
constexpr double kContentsHigh = 1.5;  // m over the floor that a room's contents reach (desks, chairs, shelves, bins)
constexpr double kByWindow = 1.0;      // m in from a window: its blinds and curtains, the desks by it
// The flamethrower's burning gasoline (UDestructFireWorld::Stream), 100 kW/m^2 on what it runs over.
constexpr double kGlassStreamS = 3.0;   // s on a window until its glass cracks out (the liquid hits it hard and hot)
constexpr double kRoomStreamS = 0.5;    // s into a room: litres of it alight on the floor
constexpr double kTimberStreamS = 1.0;  // s on timber
constexpr double kStreamStep = 0.03;    // s of flight between points of its arc
// Thermite (PlaceThermite).
constexpr double kFuseS = 2.0;           // s from lighting it to its burning
constexpr double kThermiteLightsS = 2.0; // s of it on timber, or by a room's contents, until they catch

const TCHAR* PhaseName(FirePhase P) {
    switch (P) {
        case FirePhase::Growing: return TEXT("alight");
        case FirePhase::Developed: return TEXT("fully involved");
        case FirePhase::Decay: return TEXT("dying down");
        case FirePhase::Out: return TEXT("burnt out");
        default: return TEXT("not burning");
    }
}

const TCHAR* RoleName(dc::structure::MemberRole R) {
    switch (R) {
        case dc::structure::MemberRole::Column: return TEXT("column");
        case dc::structure::MemberRole::Beam: return TEXT("beam");
        case dc::structure::MemberRole::Brace: return TEXT("brace");
        case dc::structure::MemberRole::SlabStrip: return TEXT("slab strip");
        default: return TEXT("wall");
    }
}

const TCHAR* OccupancyName(Occupancy U) {
    static const TCHAR* Names[] = {TEXT("dwelling"), TEXT("hospital"), TEXT("hotel"), TEXT("library"), TEXT("office"),
                                   TEXT("classroom"), TEXT("shopping"), TEXT("theatre"), TEXT("transport")};
    return Names[static_cast<int>(U)];
}

FColor HeatColour(double K) {  // dark red at 300 C, through orange, to pale yellow at 1000 C
    const float A = FMath::Clamp(static_cast<float>((C(K) - 100.0) / 900.0), 0.f, 1.f);
    return FLinearColor::LerpUsingHSV(FLinearColor(0.4f, 0.05f, 0.f), FLinearColor(1.f, 0.95f, 0.6f), A).ToFColor(true);
}

}  // namespace

UDestructFire::UDestructFire() {
    PrimaryComponentTick.bCanEverTick = true;
    PrimaryComponentTick.bStartWithTickEnabled = true;
    bAutoActivate = true;
}

UDestructFire::~UDestructFire() = default;

ADestructBuilding* UDestructFire::Building() const { return Cast<ADestructBuilding>(GetOwner()); }

UDestructFire* UDestructFire::Find(const ADestructBuilding* B) { return B ? B->FindComponentByClass<UDestructFire>() : nullptr; }

UDestructFire* UDestructFire::For(ADestructBuilding* B) {
    if (!B || !B->FireFrame()) return nullptr;
    if (UDestructFire* F = Find(B)) return F;
    UDestructFire* F = NewObject<UDestructFire>(B);
    F->RegisterComponent();
    return F;
}

double UDestructFire::Speed() { return FMath::Max(0.f, CVarFireSpeed.GetValueOnGameThread()); }

void UDestructFire::Make() {
    ADestructBuilding* B = Building();
    const dc::structure::DynamicFrame* Frame = B ? B->FireFrame() : nullptr;
    if (Fire && Frame != MadeFor) {
        // The building was built again: what burnt was in the old frame.
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: its frame was rebuilt; the fire in it is gone"), *B->GetName());
        Fire.Reset();
        Held.Reset();
        Time = Owed = 0;
        bQuiet = true;
    }
    if (Fire || !Frame) return;
    MadeFor = Frame;
    const dc::structure::Model& M = Frame->model();
    BuildingFireSpec Spec = fireSpecFor(M);
    if (bUseSet) Spec.use = Use;
    Use = Spec.use;
    const double T0 = FPlatformTime::Seconds();
    Fire = MakeUnique<BuildingFire>(M, Spec);
    if (bProtectSet) Fire->setProtection(bProtect);
    bProtect = Fire->protection();
    PlanMin = FVector2D(1e30, 1e30), PlanMax = FVector2D(-1e30, -1e30);
    for (const auto& N : M.nodes) {
        PlanMin.X = FMath::Min(PlanMin.X, N.pos.x()), PlanMin.Y = FMath::Min(PlanMin.Y, N.pos.y());
        PlanMax.X = FMath::Max(PlanMax.X, N.pos.x()), PlanMax.Y = FMath::Max(PlanMax.Y, N.pos.y());
    }
    const ZoneFire& Z = Fire->zones();
    RoomPhase.Init(0, Z.compartmentCount());
    VentOpen.Init(0, Z.ventCount());
    int32 Windows = 0;
    for (int32 V = 0; V < Z.ventCount(); ++V) {
        Windows += Z.ventSpec(V).kind == VentKind::Window;
        VentOpen[V] = Z.vent(V).open;
    }
    MemberGone.Init(0, Fire->memberCount());
    MemberYield.Init(0, Fire->memberCount());
    for (int32 I = 0; I < MemberGone.Num(); ++I) MemberGone[I] = Frame->member(I).failed;
    PanelGone.Init(0, M.panels.size());
    for (int32 P = 0; P < PanelGone.Num(); ++P) PanelGone[P] = !Frame->panelActive(P);
    UE_LOG(LogDestructFire, Log,
           TEXT("DcFire: %s laid out in %d rooms on %d storeys, %d openings (%d windows); %s fuel, steel protection %s (%.1f ms)"),
           *B->GetName(), Z.compartmentCount(), Fire->storeyCount(), Z.ventCount(), Windows, OccupancyName(Use),
           bProtect ? TEXT("on") : TEXT("off"), (FPlatformTime::Seconds() - T0) * 1e3);
    // Where its rooms stand in the world, for scripts placing fires against it.
    FBox W(ForceInit);
    for (int32 C = 0; C < Z.compartmentCount(); ++C) {
        const CompartmentSpec& S = Z.spec(C);
        W += B->ModelToWorld(FVector(S.x0, S.y0, S.z0));
        W += B->ModelToWorld(FVector(S.x1, S.y1, S.z1));
    }
    UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s stands from (%.1f, %.1f) to (%.1f, %.1f) m, up to %.1f m"), *B->GetName(),
           W.Min.X / 100, W.Min.Y / 100, W.Max.X / 100, W.Max.Y / 100, W.Max.Z / 100);
}

void UDestructFire::AddExposure(int32 Member, double QInc, double GasT, double Hc) {
    Make();
    if (!Fire || Member < 0 || Member >= static_cast<int32>(Fire->memberCount())) return;
    const Exposure E{GasT, Hc, QInc};
    FHeld& H = Held.FindOrAdd(Member);
    H.E = H.Tick == TickCount && H.At > 0 ? combine(H.E, E) : E;  // more than one fire this tick: they add up
    H.At = FMath::Max(GameTime, 1e-9);
    H.Tick = TickCount;
    bQuiet = false;
}

bool UDestructFire::Ignite(const FVector& WorldCm, bool bThroughWindow) {
    Make();
    ADestructBuilding* B = Building();
    if (!Fire || !B) return false;
    const FVector P = B->WorldToModel(WorldCm);
    const Eigen::Vector3d At(P.X, P.Y, P.Z);
    const int32 Room = Fire->compartmentAt(At);
    if (!Fire->ignite(At, bThroughWindow)) {
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: no room at (%.1f, %.1f, %.1f) m to light"), *B->GetName(), P.X, P.Y, P.Z);
        return false;
    }
    bQuiet = false;
    UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: fire lit in room %d of storey %d at (%.1f, %.1f) m%s, at %.1f min"),
           *B->GetName(), Room, Fire->storeyOf(Room), P.X, P.Y, bThroughWindow ? TEXT(", thrown in through its window") : TEXT(""),
           Time / 60.0);
    for (int32 V = 0; V < VentOpen.Num(); ++V) VentOpen[V] = Fire->zones().vent(V).open;  // (the window it broke)
    return true;
}

bool UDestructFire::IgniteStorey(int32 Storey, double FX, double FY, bool bThroughWindow) {
    Make();
    ADestructBuilding* B = Building();
    if (!Fire || !B || Storey < 0 || Storey >= Fire->storeyCount()) return false;
    const FVector P(PlanMin.X + FX * (PlanMax.X - PlanMin.X), PlanMin.Y + FY * (PlanMax.Y - PlanMin.Y), Fire->storeyFloor(Storey) + 0.5);
    return Ignite(B->ModelToWorld(P), bThroughWindow);
}

void UDestructFire::SetProtection(bool bOn) {
    bProtect = bOn;
    bProtectSet = true;
    if (Fire) Fire->setProtection(bOn);
    if (ADestructBuilding* B = Building()) {
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: steel fire protection %s"), *B->GetName(), bOn ? TEXT("on") : TEXT("stripped"));
    }
}

bool UDestructFire::SetOccupancy(Occupancy U) {
    if (Fire && Fire->zones().active()) return false;
    Use = U;
    bUseSet = true;
    Fire.Reset();  // laid out again with that fuel
    Make();
    return true;
}

bool UDestructFire::IsBurning() const {
    if (!Fire) return false;
    const ZoneFire& Z = Fire->zones();
    for (int32 R = 0; R < Z.compartmentCount(); ++R) {
        const FirePhase P = Z.state(R).phase;
        if (P == FirePhase::Growing || P == FirePhase::Developed || P == FirePhase::Decay) return true;
    }
    return false;
}

void UDestructFire::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) {
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
    GameTime += DeltaTime;
    ++TickCount;
    if (!Fire) return;
    if (const ADestructBuilding* B = Building(); B && B->FireFrame() != MadeFor) {
        Make();
        return;
    }
    const double FireSeconds = DeltaTime * Speed();
    for (auto It = Held.CreateIterator(); It; ++It) {
        if (GameTime - It.Value().At > kHold) {
            It.RemoveCurrent();
            continue;
        }
        // In game time: the fires outside (fuel's) burn at the game's speed, not the building fire's.
        Fire->addExposure(static_cast<uint32>(It.Key()), It.Value().E, DeltaTime);
    }
    if (!bQuiet) Advance(FireSeconds, kBudget);
    if (CVarFireDebug.GetValueOnGameThread()) DrawDebug();
    if (Fire && Fire->zones().active()) DrawFlames(DeltaTime);
}

bool UDestructFire::HeatFromOutside(const TArray<dc::fuel::PoolFire>& Pools, const ADestructFuel& Fuel) {
    Make();
    ADestructBuilding* B = Building();
    if (!Fire || !B) return false;
    using dc::ue::DirToCore;
    using dc::ue::ToCore;
    const ZoneFire& Z = Fire->zones();
    const double Sky = kSigma * std::pow(kAmbient, 4);
    // Flash fires burning now, and the cells of them inside the building's bounds.
    const FBox Box = Bounds(B).ExpandBy(300.0);
    TArray<TPair<FVector, double>> Flash;  // cell centre (world cm), its half size (cm)
    for (const ADestructFuel::FFlashFireView& F : Fuel.FlashFires())
        for (int32 K = 0; K < F.Cells.Num(); ++K)
            if (F.AgeS >= F.Arrival[K] && F.AgeS <= F.Arrival[K] + kFlashLocal && Box.IsInside(F.Cells[K]))
                Flash.Add({F.Cells[K], 50.0 * F.CellM});
    TArray<int32> Now;
    double Most = 0;
    for (int32 V = 0; V < Z.ventCount(); ++V) {
        const VentSpec& S = Z.ventSpec(V);
        if (Z.isLeak(V) || S.b != kOutside) continue;
        const double Zm = 0.5 * (S.sill + S.soffit);
        const FVector Mid = B->ModelToWorld(FVector(S.x, S.y, Zm));
        const FVector Nw = (B->ModelToWorld(FVector(S.x + S.nx, S.y + S.ny, Zm)) - Mid).GetSafeNormal();
        const Eigen::Vector3d P = ToCore(Mid), N = DirToCore(Nw);
        dc::fuel::HeatExposure E;
        if (Pools.Num()) E = dc::fuel::surfaceExposure(Pools.GetData(), Pools.Num(), P, N);
        for (const ADestructFuel::FFireballView& F : Fuel.Fireballs()) {
            const Eigen::Vector3d Cc = ToCore(F.Centre());
            E.irradiance += dc::fuel::fireballIrradiance(F.DiameterM, F.EmissivePowerWm2, Cc, P, N);
            if ((Cc - P).norm() < 0.5 * F.DiameterM) {  // inside it: its flame's gas
                E.gasTempC = FMath::Max(E.gasTempC, C(std::pow(F.EmissivePowerWm2 / kSigma, 0.25)));
                E.hc = FMath::Max(E.hc, 50.0);
            }
        }
        for (const auto& [Cell, Half] : Flash)
            if (FVector::Dist(Cell, Mid) < 2.0 * Half) {  // the flash fire's flame at the opening
                E.irradiance = FMath::Max(E.irradiance, kFlashSep + Sky);
                E.gasTempC = FMath::Max(E.gasTempC, C(kFlameGasK));
                E.hc = FMath::Max(E.hc, 50.0);
            }
        if (E.irradiance - Sky < kOutsideMin && E.gasTempC < 40.0) continue;
        Fire->setOutsideFire(V, Exposure{E.gasTempC + 273.15, E.hc, E.irradiance});
        Now.Add(V);
        Most = FMath::Max(Most, E.irradiance - Sky);
    }
    for (int32 V : OutsideSet)
        if (!Now.Contains(V)) Fire->setOutsideFire(V, ambientExposure());
    if (Now.Num() && !OutsideSet.Num()) {
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: a fire outside on %d of its windows and doors, up to %.0f kW/m2"),
               *B->GetName(), Now.Num(), Most / 1e3);
    }
    // A flash fire whose flame goes into a room through an open window or door lights what is in it.
    for (const auto& [Cell, Half] : Flash) {
        const FVector M = B->WorldToModel(Cell);
        const int32 R = Fire->compartmentAt(Eigen::Vector3d(M.X, M.Y, M.Z));
        if (R < 0 || Z.alight(R)) continue;
        bool bOpen = false;
        for (int32 V = 0; V < Z.ventCount() && !bOpen; ++V)
            bOpen = !Z.isLeak(V) && Z.ventSpec(V).a == R && Z.ventSpec(V).b == kOutside && Z.vent(V).open;
        if (!bOpen) continue;
        Fire->ignite(Eigen::Vector3d(M.X, M.Y, M.Z));
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the flash fire came in and lit room %d (storey %d)"), *B->GetName(), R,
               Fire->storeyOf(R));
    }
    OutsideSet = MoveTemp(Now);
    if (OutsideSet.Num()) bQuiet = false;
    return OutsideSet.Num() > 0;
}

void UDestructFire::OnBlast(ADestructBuilding* Building, const FVector& At, double KgTnt) {
    if (!Building || KgTnt <= 0 || !Building->FireFrame()) return;
    // Only a building the blast can break glass on: the weakest pane's overpressure at its nearest point.
    const double R = FMath::Sqrt(Bounds(Building).ComputeSquaredDistanceToPoint(At)) / 100.0;
    if (dc::physics::blastOverpressure(FMath::Max(R, 0.1), KgTnt) < kGlassBlastLo) return;
    UDestructFire* F = For(Building);
    if (F) F->Make();
    if (!F || !F->Fire) return;
    const FVector P = Building->WorldToModel(At);
    const int32 N = F->Fire->blast(Eigen::Vector3d(P.X, P.Y, P.Z), KgTnt);
    if (N > 0) {
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: a blast of %.1f kg TNT broke %d of its windows"), *Building->GetName(),
               KgTnt, N);
    }
}

FString UDestructFire::InspectLine(int32 Member) const {
    if (!Fire || Member < 0 || Member >= static_cast<int32>(Fire->memberCount()) ||
        !Fire->memberHeated(static_cast<uint32>(Member)))
        return FString();
    const MemberFire& F = Fire->memberFire(static_cast<uint32>(Member));
    return FString::Printf(TEXT("fire: %.0f C, strength %.0f %%, stiffness %.0f %% left"),
                           C(Fire->memberTemperature(static_cast<uint32>(Member))), 100.0 * F.strength, 100.0 * F.stiffness);
}

int32 UDestructFire::BurningCount(UWorld* World) {
    int32 N = 0;
    if (!World) return 0;
    for (TActorIterator<ADestructBuilding> It(World); It; ++It)
        if (const UDestructFire* F = Find(*It); F && F->IsBurning()) ++N;
    return N;
}

void UDestructFire::DrawFlames(float Dt) {
    if (CVarStandInFlames.GetValueOnGameThread() == 0) return;
    FlameTimer += Dt;
    if (FlameTimer < 0.2f) return;
    FlameTimer = 0;
    ADestructEffects* FX = ADestructEffects::Get(GetWorld());
    if (!FX) return;
    const FLinearColor Flame(1.0f, 0.45f, 0.1f);
    TArray<FFireRoomView> Rs;
    Rooms(Rs);
    for (const FFireRoomView& R : Rs) {
        if (R.HrrW < 2e4) continue;
        // Growing: flames round where it started, as big as its heat release; fully involved: all over the floor.
        const bool bAll = R.Phase == FirePhase::Developed || R.Phase == FirePhase::Decay;
        const double Mw = R.HrrW / 1e6, Spread = 100.0 * FMath::Sqrt(Mw);
        const int32 N = FMath::Clamp(static_cast<int32>(Mw / 0.5) + 1, 1, 6);
        for (int32 K = 0; K < N; ++K) {
            const FVector P = bAll ? FVector(FMath::FRandRange(R.Box.Min.X, R.Box.Max.X), FMath::FRandRange(R.Box.Min.Y, R.Box.Max.Y),
                                             R.Box.Min.Z + FMath::FRandRange(20.0, 150.0))
                                   : R.FireAt + FVector(FMath::FRandRange(-Spread, Spread), FMath::FRandRange(-Spread, Spread),
                                                        FMath::FRandRange(20.0, 40.0 + 80.0 * FMath::Sqrt(Mw)));
            FX->Glow(P, static_cast<float>(FMath::Clamp(40.0 + 60.0 * FMath::Sqrt(Mw), 40.0, 200.0)), Flame, 5e3f, 0.3f);
        }
    }
    TArray<FFireOpeningView> Os;
    Openings(Os);
    for (const FFireOpeningView& O : Os) {
        if (O.FlameW <= 0 || O.FlameLengthCm <= 0) continue;
        // Flames out of the window, up the facade, as long, as far out and as deep as EN 1991-1-2 Annex B has them.
        const int32 N = FMath::Clamp(static_cast<int32>(O.FlameLengthCm / 100.0) + 1, 1, 5);
        const FVector Side = FVector::CrossProduct(O.Normal, FVector::UpVector).GetSafeNormal();
        for (int32 K = 0; K < N; ++K) {
            const double Along = FMath::FRand() * O.FlameLengthCm;
            const FVector P = FVector(O.Centre.X, O.Centre.Y, O.SoffitZ) + O.Normal * (O.FlameOutCm + FMath::FRandRange(-0.4, 0.4) * O.FlameDepthCm) +
                              FVector::UpVector * Along + Side * FMath::FRandRange(-0.4, 0.4) * O.WidthCm;
            FX->Glow(P, static_cast<float>(60.0 + 0.2 * O.WidthCm), Flame, 6e3f, 0.3f);
        }
    }
}

UDestructFireWorld* UDestructFireWorld::Get(const UWorld* World) {
    return World ? World->GetSubsystem<UDestructFireWorld>() : nullptr;
}

double UDestructFireWorld::HeldOn(ADestructBuilding* B, int32 What, double Dt) {
    const double Now = GetWorld()->GetTimeSeconds();
    if (Dwell.Building.Get() != B || Dwell.What != What || Now - Dwell.Last > 0.5) Dwell = FDwell{B, What, 0.0, Now};
    Dwell.Seconds += Dt;
    Dwell.Last = Now;
    return Dwell.Seconds;
}

double UDestructFire::AddHeat(int32 Member, double Joules, double MassKg) {
    Make();
    if (!Fire || Member < 0 || Member >= static_cast<int32>(Fire->memberCount())) return 20.0;
    bQuiet = false;
    return C(Fire->addHeat(static_cast<uint32>(Member), Joules, MassKg));
}

FString UDestructFireWorld::ToolFlame(bool bLance, const FVector& Eye, const FVector& Tip, ADestructBuilding* OnBuilding,
                                      int32 OnMember, int32 OnSlab, float Dt) {
    UWorld* World = GetWorld();
    const TCHAR* ToolName = bLance ? TEXT("thermal lance") : TEXT("torch");
    // A spill under the flame.
    if (ADestructFuel* Fuel = ADestructFuel::Get(World)) {
        Fuel->Ignite(Tip, bLance ? 0.3 : 0.15, Dt);
        for (const ADestructFuel::FPoolFireView& P : Fuel->PoolFires())
            if (FVector2D::Distance(FVector2D(P.Base), FVector2D(Tip)) < 50.0 * P.DiameterM + 50.0 && FMath::Abs(P.Base.Z - Tip.Z) < 200.0)
                return TEXT("the spill is alight");
    }
    // The flame reaches a little past the nozzle.
    const FVector Far = Tip + (Tip - Eye).GetSafeNormal() * 10.0;
    for (TActorIterator<ADestructBuilding> It(World); It; ++It) {
        ADestructBuilding* B = *It;
        if (!B->FireFrame() || !Bounds(B).ExpandBy(100.0).IsInside(Tip)) continue;
        UDestructFire* F = UDestructFire::For(B);
        if (!F) continue;
        F->Make();
        BuildingFire* BF = F->Fire.Get();
        if (!BF) continue;
        const ZoneFire& Z = BF->zones();
        auto Core = [B](const FVector& W) {
            const FVector M = B->WorldToModel(W);
            return Eigen::Vector3d(M.X, M.Y, M.Z);
        };
        const Eigen::Vector3d P = Core(Tip);
        // A window's glass it is on: heated until it cracks and falls out.
        if (const int32 W = BF->windowOn(Core(Eye), Core(Far)); W >= 0 && !Z.ventOpen(W)) {
            const double Need = bLance ? kGlassLanceS : kGlassTorchS, S = HeldOn(B, W, Dt);
            if (S < Need) return FString::Printf(TEXT("heating the window's glass: %.1f s until it cracks out"), Need - S);
            BF->breakWindow(W);
            F->bQuiet = false;
            const int32 R = Z.ventSpec(W).a;
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the %s's flame broke a window of room %d (storey %d)"), *B->GetName(),
                   ToolName, R, BF->storeyOf(R));
            return TEXT("the glass cracked and fell out: reach in to light what is inside");
        }
        // Timber it is held on (a joist, a stud, floorboards): the room the flame is in catches, or the one beside it.
        const bool bTimberMember = OnBuilding == B && OnMember != INDEX_NONE && OnMember < static_cast<int32>(BF->memberCount()) &&
                                   BF->isTimber(static_cast<uint32>(OnMember));
        const bool bTimberSlab = OnBuilding == B && OnSlab != INDEX_NONE && B->SlabMaterial() == EDestructMaterial::Timber;
        if (bTimberMember || bTimberSlab) {
            int32 R = BF->compartmentAt(Core(Tip - (Tip - Eye).GetSafeNormal() * 10.0));
            if (R < 0 && bTimberMember) R = BF->roomNear(static_cast<uint32>(OnMember), P);
            if (R < 0 && bTimberSlab) R = BF->panelBelow(static_cast<std::size_t>(OnSlab));
            if (R < 0) return TEXT("the timber chars, but there is nothing round it to burn");
            if (Z.alight(R)) return TEXT("the room is alight");
            const double Need = bLance ? kTimberLanceS : kTimberTorchS,
                         S = HeldOn(B, bTimberMember ? 200000 + OnMember : 300000 + OnSlab, Dt);
            if (S < Need) return FString::Printf(TEXT("charring the timber: %.1f s until it catches"), Need - S);
            const CompartmentSpec& Cs = Z.spec(R);
            BF->zones().ignite(R, FMath::Clamp(P.x(), Cs.x0, Cs.x1), FMath::Clamp(P.y(), Cs.y0, Cs.y1));
            F->bQuiet = false;
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the %s lit timber (%s %d); room %d (storey %d) alight"), *B->GetName(),
                   ToolName, bTimberMember ? TEXT("member") : TEXT("floor panel"), bTimberMember ? OnMember : OnSlab, R,
                   BF->storeyOf(R));
            return TEXT("the timber has caught: the room is alight");
        }
        if (OnBuilding == B && OnMember != INDEX_NONE) return FString();  // on steel, concrete or brick: it only cuts
        // A room's contents within reach of the flame.
        const int32 C = BF->compartmentAt(P);
        if (C < 0) continue;
        if (Z.alight(C)) return TEXT("this room is alight");
        const CompartmentSpec& Cs = Z.spec(C);
        bool bContents = P.z() - Cs.z0 <= kContentsHigh;
        for (int32 V = 0; V < Z.ventCount() && !bContents; ++V) {
            const VentSpec& S = Z.ventSpec(V);
            if (Z.isLeak(V) || S.a != C || S.b != kOutside || S.kind != VentKind::Window || !Z.ventOpen(V)) continue;
            const double In = -((P.x() - S.x) * S.nx + (P.y() - S.y) * S.ny), Across = -(P.x() - S.x) * S.ny + (P.y() - S.y) * S.nx;
            bContents = In >= -0.1 && In <= kByWindow && FMath::Abs(Across) <= 0.5 * S.width;
        }
        if (!bContents) return TEXT("nothing to burn up here: hold it on the room's contents, lower down");
        if (HeldOn(B, 100000 + C, Dt) < kContentsS) return TEXT("lighting the room's contents");
        BF->ignite(P);
        F->bQuiet = false;
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the %s lit room %d (storey %d)"), *B->GetName(), ToolName, C, BF->storeyOf(C));
        return TEXT("the room's contents have caught");
    }
    return FString();
}

bool UDestructFireWorld::AimAtWindow(ADestructBuilding* Building, int32 Storey, int32 K, double Dist, double PitchDeg) {
    UDestructFire* F = Building ? UDestructFire::For(Building) : nullptr;
    if (!F) return false;
    F->Make();
    if (!F->Fire) return false;
    const BuildingFire& BF = *F->Fire;
    const ZoneFire& Z = BF.zones();
    int32 Seen = 0;
    for (int32 V = 0; V < Z.ventCount(); ++V) {
        const VentSpec& S = Z.ventSpec(V);
        if (Z.isLeak(V) || S.kind != VentKind::Window || S.b != kOutside || BF.storeyOf(S.a) != Storey || Seen++ != K) continue;
        const double Mz = 0.5 * (S.sill + S.soffit);
        const FVector C = Building->ModelToWorld(FVector(S.x, S.y, Mz));
        const FVector N = (Building->ModelToWorld(FVector(S.x + S.nx, S.y + S.ny, Mz)) - C).GetSafeNormal();
        const FVector Eye = C + N * Dist * 100.0;
        APlayerController* PC = Building->GetWorld()->GetFirstPlayerController();
        ADestructCharacter* P = PC ? Cast<ADestructCharacter>(PC->GetPawn()) : nullptr;
        if (!P) return false;
        P->SetFlying(true);
        P->SetActorLocation(Eye - FVector(0, 0, 70.0));  // (the camera rides 70 cm over the actor)
        if (UCharacterMovementComponent* Move = P->GetCharacterMovement()) Move->StopMovementImmediately();
        PC->SetControlRotation(FRotator(PitchDeg, (Dist >= 0 ? -N : N).Rotation().Yaw, 0));
        UE_LOG(LogDestructFire, Log,
               TEXT("DcFire: %s: window %d of room %d (storey %d), %.1f m wide, sill %.1f m, head %.1f m; the player %.1f m %s it"),
               *Building->GetName(), V, S.a, Storey, S.width, S.sill, S.soffit, FMath::Abs(Dist), Dist >= 0 ? TEXT("out from") : TEXT("in from"));
        return true;
    }
    return false;
}

bool UDestructFireWorld::ThroughWindow(const FVector& From, const FVector& To, FVector& Broke) {
    ADestructBuilding* Best = nullptr;
    int32 BestW = -1;
    double BestT = 2.0;
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) {
        ADestructBuilding* B = *It;
        if (!B->FireFrame()) continue;
        const FBox Box = Bounds(B).ExpandBy(50.0);
        if (!Box.IsInside(From) && !Box.IsInside(To) && !FMath::LineBoxIntersection(Box, From, To, To - From)) continue;
        UDestructFire* F = UDestructFire::For(B);
        if (!F) continue;
        F->Make();
        if (!F->Fire) continue;
        const FVector A = B->WorldToModel(From), C = B->WorldToModel(To);
        double T = 0;
        const int32 W = F->Fire->windowOn(Eigen::Vector3d(A.X, A.Y, A.Z), Eigen::Vector3d(C.X, C.Y, C.Z), &T);
        if (W >= 0 && T < BestT) Best = B, BestW = W, BestT = T;
    }
    if (!Best) return false;
    Broke = From + (To - From) * BestT;
    UDestructFire* F = UDestructFire::Find(Best);
    if (F->Fire->breakWindow(BestW)) {
        F->bQuiet = false;
        const int32 R = F->Fire->zones().ventSpec(BestW).a;
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: a thrown bottle broke a window of room %d (storey %d)"), *Best->GetName(), R,
               F->Fire->storeyOf(R));
    }
    return true;
}

FString UDestructFireWorld::Burst(const FVector& At, const FVector& Normal, double VolumeM3) {
    UWorld* World = GetWorld();
    const FVector Off = At + Normal * 5.0;  // just off what it hit
    for (TActorIterator<ADestructBuilding> It(World); It; ++It) {
        ADestructBuilding* B = *It;
        if (!B->FireFrame() || !Bounds(B).IsInside(Off)) continue;
        UDestructFire* F = UDestructFire::For(B);
        if (!F) continue;
        F->Make();
        if (!F->Fire) continue;
        const FVector M = B->WorldToModel(Off);
        const Eigen::Vector3d P(M.X, M.Y, M.Z);
        const int32 C = F->Fire->compartmentAt(P);
        if (C < 0) continue;
        if (F->Fire->zones().alight(C)) return FString::Printf(TEXT("burst in room %d of storey %d, already alight"), C, F->Fire->storeyOf(C));
        // Its burning gasoline spreads over the floor and lights what is on it (the room's fire grows from there).
        F->Fire->ignite(P);
        F->bQuiet = false;
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: a Molotov burst in room %d (storey %d): %.2f L of burning gasoline on its floor"),
               *B->GetName(), C, F->Fire->storeyOf(C), VolumeM3 * 1e3);
        return FString::Printf(TEXT("burst in room %d of storey %d: the room is alight"), C, F->Fire->storeyOf(C));
    }
    // Outside: the gasoline runs down to the ground (off a wall, to its foot) and burns there as a pool.
    if (!BurnOnGround(Off, VolumeM3)) return TEXT("burst");
    UE_LOG(LogDestructFire, Log, TEXT("DcFire: a Molotov burst at (%.1f, %.1f, %.1f) m: %.2f L of gasoline alight on the ground"), At.X / 100,
           At.Y / 100, At.Z / 100, VolumeM3 * 1e3);
    return TEXT("burst: burning gasoline on the ground");
}

bool UDestructFireWorld::BurnOnGround(const FVector& Over, double VolumeM3) {
    UWorld* World = GetWorld();
    FHitResult Hit;
    FCollisionQueryParams Params(SCENE_QUERY_STAT(DestructBurst), false);
    const FVector G = World->LineTraceSingleByChannel(Hit, Over + FVector(0, 0, 20), Over - FVector(0, 0, 1e5), ECC_Visibility, Params)
                          ? FVector(Hit.ImpactPoint)
                          : Over;
    dc::fuel::ProductId Gasoline;
    ADestructFuel* Fuel = ADestructFuel::Get(World, true);
    if (!Fuel || !ADestructFuel::ParseProduct(TEXT("gasoline"), Gasoline)) return false;
    Fuel->Pour(Gasoline, G, VolumeM3);
    Fuel->Ignite(G, 0.5);
    return true;
}

// ---- The flamethrower

FString UDestructFireWorld::Stream(const FVector& From, const FVector& Velocity, double FlowLs, double Dt, FTrace Trace) {
    const double Now = GetWorld()->GetTimeSeconds();
    if (Jet.Last < 0 || Now - Jet.Last > 0.5) EndStream();
    Jet.Last = Now;
    Jet.Age += Dt;
    Jet.PourIn -= Dt;
    TArray<FVector> Path;
    const FString What = Fly(From, Velocity, FlowLs, Dt, Trace, Path);
    if (Jet.PourIn <= 0 && Jet.LandedM3 > 0) {
        PourLanded();
        Jet.PourIn = 1.0;
    }
    // Its burning drops light spills and gas clouds under it on the way.
    if (ADestructFuel* Fuel = ADestructFuel::Get(GetWorld()))
        for (int32 I = 8; I < Path.Num(); I += 8) Fuel->Ignite(Path[I], 0.3, Dt);
    DrawStream(Path, FlowLs, Dt);
    return What;
}

void UDestructFireWorld::EndStream() {
    PourLanded();
    Jet = {};
}

void UDestructFireWorld::PourLanded() {
    if (Jet.LandedM3 <= 0) return;
    BurnOnGround(Jet.LandedAt / Jet.LandedM3, Jet.LandedM3);
    Jet.LandedM3 = 0;
    Jet.LandedAt = FVector::ZeroVector;
}

FString UDestructFireWorld::Fly(const FVector& From, const FVector& Velocity, double FlowLs, double Dt, FTrace Trace,
                                TArray<FVector>& Path) {
    using dc::ue::ToCore;
    using dc::ue::ToUE;
    // How far its front has got since it was fired: the arc of the fuel leaving now stands for all of it, so the whole
    // stream turns with the nozzle.
    const double Flight = FMath::Min(kJetFlight, Jet.Age);
    const Eigen::Vector3d V0 = dc::ue::DirToCore(Velocity) / 100.0;  // m/s
    Eigen::Vector3d P = ToCore(From), V = V0;
    FBox Arc(From, From);
    for (double T = 0; T < Flight; T += kStreamStep) {
        stepJet(P, V, FMath::Min(kStreamStep, Flight - T));
        Arc += ToUE(P);
    }
    // The buildings it could reach.
    struct FNear {
        ADestructBuilding* B;
        UDestructFire* F;
    };
    TArray<FNear> Near;
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) {
        if (!It->FireFrame() || !Bounds(*It).ExpandBy(50.0).Intersect(Arc)) continue;
        UDestructFire* F = UDestructFire::For(*It);
        if (!F) continue;
        F->Make();
        if (F->Fire) Near.Add({*It, F});
    }
    auto Core = [](const ADestructBuilding* B, const FVector& W) {
        const FVector M = B->WorldToModel(W);
        return Eigen::Vector3d(M.X, M.Y, M.Z);
    };
    // What gets to the ground under a point still burns there.
    auto Lands = [&](const FVector& At) {
        const double M3 = kJetLands * FlowLs * 1e-3 * Dt;
        Jet.LandedM3 += M3;
        Jet.LandedAt += At * M3;
    };
    P = ToCore(From), V = V0;
    FVector At = From;
    Path = {At};
    FHitResult Hit;
    bool bHit = false;
    for (double T = 0; T < Flight && !bHit; T += kStreamStep) {
        stepJet(P, V, FMath::Min(kStreamStep, Flight - T));
        const FVector To = ToUE(P), Dir = (To - At).GetSafeNormal();
        FHitResult H;
        const bool bMet = Trace(H, At, To);
        const FNear* On = nullptr;
        int32 W = INDEX_NONE;
        double Wt = 2.0;
        for (const FNear& N : Near) {
            double U = 0;
            if (const int32 K = N.F->Fire->windowOn(Core(N.B, At), Core(N.B, To), &U); K >= 0 && U < Wt) On = &N, W = K, Wt = U;
        }
        // A window comes first, or the wall it is in, met there.
        if (On && (!bMet || FVector::Dist(At, H.ImpactPoint) >= Wt * FVector::Dist(At, To) - 30.0)) {
            const FVector Glass = FMath::Lerp(At, To, Wt);
            Path.Add(Glass);
            BuildingFire& BF = *On->F->Fire;
            const ZoneFire& Z = BF.zones();
            if (Z.ventOpen(W)) {  // on through it
                At = Glass + Dir * 50.0;
                P = ToCore(At);
                Path.Add(At);
                continue;
            }
            Lands(Glass - Dir * 30.0);
            const double S = HeldOn(On->B, W, Dt);
            if (S < kGlassStreamS) return FString::Printf(TEXT("burning on the window: %.1f s until its glass breaks"), kGlassStreamS - S);
            BF.breakWindow(W);
            On->F->bQuiet = false;
            const int32 R = Z.ventSpec(W).a;
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the flamethrower broke a window of room %d (storey %d)"), *On->B->GetName(), R,
                   BF.storeyOf(R));
            return TEXT("the glass is out: the fire goes in");
        }
        if (bMet) {
            Hit = H;
            bHit = true;
            At = H.ImpactPoint;
        } else {
            At = To;
        }
        Path.Add(At);
    }
    if (!bHit) return Jet.Age < kJetFlight ? FString() : FString(TEXT("out of reach: it burns up on its way"));

    const FVector Off = At + FVector(Hit.ImpactNormal) * 10.0;  // just off what it hit
    ADestructBuilding* B = Cast<ADestructBuilding>(Hit.GetActor());
    UDestructFire* F = B ? UDestructFire::For(B) : nullptr;
    if (F) F->Make();
    if (F && !F->Fire) F = nullptr;
    int32 M = F ? B->MemberFromHit(Hit) : INDEX_NONE;
    if (M != INDEX_NONE && B->IsMemberGone(M)) M = INDEX_NONE;
    const int32 Slab = F && M == INDEX_NONE ? B->SlabFromHit(Hit) : INDEX_NONE;
    // The member it runs over, engulfed in its flames.
    FString Heats;
    if (M != INDEX_NONE) {
        const Exposure E = jetExposure();
        F->AddExposure(M, E.qInc, E.gasT, E.hc);
        if (B->MemberMaterial(M) == EDestructMaterial::Steel)
            Heats = FString::Printf(TEXT("burning on steel, now %.0f C"), F->MemberTemperatureC(M));
    }
    const bool bTimber = F && ((M != INDEX_NONE && F->Fire->isTimber(static_cast<uint32>(M))) ||
                               (Slab != INDEX_NONE && B->SlabMaterial() == EDestructMaterial::Timber));
    // In a room: litres of it alight on the floor and what stands there.
    for (const FNear& N : Near) {
        BuildingFire& BF = *N.F->Fire;
        const Eigen::Vector3d In = Core(N.B, Off);
        const int32 R = BF.compartmentAt(In);
        if (R < 0) continue;
        if (BF.zones().alight(R)) return Heats.IsEmpty() ? FString(TEXT("the room is alight")) : TEXT("the room is alight; ") + Heats;
        if (HeldOn(N.B, 100000 + R, Dt) < (bTimber ? kTimberStreamS : kRoomStreamS)) return TEXT("lighting the room");
        BF.ignite(In);
        N.F->bQuiet = false;
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the flamethrower lit room %d (storey %d)"), *N.B->GetName(), R, BF.storeyOf(R));
        return TEXT("the room has caught");
    }
    // Outside, on timber: the room behind it catches.
    if (bTimber) {
        BuildingFire& BF = *F->Fire;
        const Eigen::Vector3d On = Core(B, At);
        int32 R = M != INDEX_NONE ? BF.roomNear(static_cast<uint32>(M), On) : BF.panelBelow(static_cast<std::size_t>(Slab));
        if (R >= 0 && !BF.zones().alight(R) && HeldOn(B, M != INDEX_NONE ? 200000 + M : 300000 + Slab, Dt) >= kTimberStreamS) {
            const CompartmentSpec& Cs = BF.zones().spec(R);
            BF.zones().ignite(R, FMath::Clamp(On.x(), Cs.x0, Cs.x1), FMath::Clamp(On.y(), Cs.y0, Cs.y1));
            F->bQuiet = false;
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the flamethrower lit timber (%s %d); room %d (storey %d) alight"), *B->GetName(),
                   M != INDEX_NONE ? TEXT("member") : TEXT("floor panel"), M != INDEX_NONE ? M : Slab, R, BF.storeyOf(R));
        }
        Heats = TEXT("burning on timber");
    }
    // On a roof it stays up there; else it runs down to the ground (off a wall, to its foot) and burns in a pool.
    if (B && Hit.ImpactNormal.Z > 0.7) return Heats.IsEmpty() ? FString(TEXT("burning on top of the building")) : Heats;
    Lands(B ? At + FVector(Hit.ImpactNormal) * 30.0 : Off);
    return Heats.IsEmpty() ? FString(B ? TEXT("burning on the wall and at its foot") : TEXT("burning on the ground")) : Heats;
}

void UDestructFireWorld::DrawStream(const TArray<FVector>& Path, double FlowLs, double Dt) {
    ADestructEffects* FX = ADestructEffects::Get(GetWorld());
    if (!FX || Path.Num() < 2) return;
    auto Radius = [](double Out) { return FMath::Min(2.5 + 0.022 * Out, 45.0); };
    // The effects' flames stand on it; the burning fuel itself is glows, and all there is where they draw no fires.
    const bool bFlames = FX->DrawsFires();
    if (!bFlames && CVarStandInFlames.GetValueOnGameThread() == 0) return;
    FX->StreamFlames(Path, Radius, (1.0 - kJetLands) * FlowLs * 1e-3 * dc::fuel::product(dc::fuel::ProductId::Gasoline).density * 44e6);
    double Length = 0;
    for (int32 I = 1; I < Path.Num(); ++I) Length += FVector::Dist(Path[I - 1], Path[I]);
    // A glow every 30 cm of it, each lasting a tenth of a second: thin at the nozzle, billowing further out.
    constexpr double kEvery = 30.0, kLasts = 0.1;
    Jet.GlowsOwed = FMath::Min(Jet.GlowsOwed + Length / kEvery * Dt / kLasts, 200.0);
    for (; Jet.GlowsOwed >= 1.0; Jet.GlowsOwed -= 1.0) {
        double Along = FMath::FRand() * Length;
        const double Out = Along;
        FVector P = Path.Last();
        for (int32 I = 1; I < Path.Num(); ++I) {
            const double Step = FVector::Dist(Path[I - 1], Path[I]);
            if (Along <= Step) {
                P = FMath::Lerp(Path[I - 1], Path[I], Along / FMath::Max(Step, 1e-3));
                break;
            }
            Along -= Step;
        }
        const double R = Radius(Out) * (bFlames ? 0.6 : 1.0);
        const float Hot = static_cast<float>(FMath::Clamp(1.0 - Out / 1500.0, 0.0, 1.0));
        FX->Glow(P + FMath::VRand() * R * 0.5 + FVector(0, 0, 0.3 * R), static_cast<float>(R * FMath::FRandRange(0.6, 1.1)),
                 FLinearColor(1.0f, 0.42f + 0.2f * Hot, 0.08f + 0.17f * Hot), 6e3f + 6e3f * Hot, static_cast<float>(kLasts * FMath::FRandRange(0.7, 1.6)));
    }
    if (FMath::FRand() < 8.0 * Dt)  // soot off its far half
        FX->Dust(Path[FMath::RandRange(Path.Num() / 2, Path.Num() - 1)] + FVector(0, 0, 40), FVector::UpVector, 1, FLinearColor(0.03f, 0.03f, 0.03f), 45.f);
}

// ---- Thermite

void UDestructFireWorld::PlaceThermite(ADestructBuilding* Building, int32 Member, int32 Slab, const FVector& At, const FVector& Normal,
                                       double Kg) {
    if (!Building || !Building->FireFrame() || (Member == INDEX_NONE && Slab == INDEX_NONE) || Kg <= 0) return;
    FThermite C;
    C.Building = Building;
    C.Member = Member;
    C.Slab = Member == INDEX_NONE ? Slab : INDEX_NONE;
    C.At = At;
    C.Normal = Normal.GetSafeNormal(1e-6, FVector::UpVector);
    C.Kg = Kg;
    C.BurnS = thermiteBurnTime(Kg);
    FVector A, E, Y;
    if (Member != INDEX_NONE && Building->MemberEnds(Member, A, E, Y)) {
        const FVector X = (E - A).GetSafeNormal(), Z = FVector::CrossProduct(X, Y);
        C.Along = FVector::DotProduct(At - A, X) / FMath::Max(FVector::Dist(A, E), 1.0);
        const FVector D = At - FMath::Lerp(A, E, C.Along);
        C.Off = FVector(0, FVector::DotProduct(D, Y), FVector::DotProduct(D, Z));
        C.Out = FVector(FVector::DotProduct(C.Normal, X), FVector::DotProduct(C.Normal, Y), FVector::DotProduct(C.Normal, Z));
        C.bFlange = FMath::Abs(C.Out.Y) >= FMath::Abs(C.Out.Z);  // (its depth is along its local y)
        C.bSteel = Building->MemberMaterial(Member) == EDestructMaterial::Steel;
    }
    // Its canister, standing on the face: 0.75 kg in one 6.3 cm across and 14.5 cm tall (an AN-M14's).
    const double K = FMath::Pow(Kg / 0.75, 1.0 / 3.0);
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    if (AStaticMeshActor* Mesh = GetWorld()->SpawnActor<AStaticMeshActor>(AStaticMeshActor::StaticClass(), FTransform(At), Params)) {
        Mesh->SetMobility(EComponentMobility::Movable);
        UStaticMeshComponent* S = Mesh->GetStaticMeshComponent();
        S->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder")));
        S->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Mesh->SetActorScale3D(FVector(0.063, 0.063, 0.145) * K);
        if (UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Destruct/M_Structure.M_Structure")))
            if (UMaterialInstanceDynamic* Mat = UMaterialInstanceDynamic::Create(Base, Mesh)) {
                Mat->SetVectorParameterValue(TEXT("BaseColor"), FLinearColor(0.32f, 0.10f, 0.08f));
                Mat->SetScalarParameterValue(TEXT("Metallic"), 0.f);
                Mat->SetScalarParameterValue(TEXT("Roughness"), 0.5f);
                S->SetMaterial(0, Mat);
            }
        C.Mesh = Mesh;
    }
    UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: %.2f kg of thermite lit on %s %d%s, to burn %.0f s"), *Building->GetName(), Kg,
           Member != INDEX_NONE ? TEXT("member") : TEXT("floor panel"), Member != INDEX_NONE ? Member : Slab,
           !C.bSteel ? TEXT("") : C.bFlange ? TEXT(" (steel, its flange)") : TEXT(" (steel, its web)"), C.BurnS);
    Ride(C);
    Charges.Add(MoveTemp(C));
}

bool UDestructFireWorld::Ride(FThermite& C) {
    ADestructBuilding* B = C.Building.Get();
    if (!B || !B->FireFrame()) return false;
    if (C.Member != INDEX_NONE) {
        FVector A, E, Y;
        if (B->IsMemberGone(C.Member) || !B->MemberEnds(C.Member, A, E, Y)) return false;
        const FVector X = (E - A).GetSafeNormal(), Z = FVector::CrossProduct(X, Y);
        C.At = FMath::Lerp(A, E, C.Along) + Y * C.Off.Y + Z * C.Off.Z;
        C.Normal = X * C.Out.X + Y * C.Out.Y + Z * C.Out.Z;
    } else if (!B->FireFrame()->panelActive(static_cast<std::size_t>(C.Slab))) {
        return false;
    }
    if (AActor* Mesh = C.Mesh.Get())
        Mesh->SetActorLocationAndRotation(C.At + C.Normal * 50.0 * Mesh->GetActorScale3D().Z, FRotationMatrix::MakeFromZ(C.Normal).Rotator());
    return true;
}

void UDestructFireWorld::LightFrom(FThermite& C) {
    C.bLit = true;
    ADestructBuilding* B = C.Building.Get();
    UDestructFire* F = UDestructFire::For(B);
    if (!F) return;
    F->Make();
    if (!F->Fire) return;
    BuildingFire& BF = *F->Fire;
    const FVector Mo = B->WorldToModel(C.At + C.Normal * 10.0);
    const Eigen::Vector3d P(Mo.X, Mo.Y, Mo.Z);
    int32 R = BF.compartmentAt(P);
    const bool bTimber = C.Member != INDEX_NONE ? BF.isTimber(static_cast<uint32>(C.Member)) : B->SlabMaterial() == EDestructMaterial::Timber;
    if (bTimber && R < 0)
        R = C.Member != INDEX_NONE ? BF.roomNear(static_cast<uint32>(C.Member), P) : BF.panelBelow(static_cast<std::size_t>(C.Slab));
    if (R < 0 || BF.zones().alight(R)) return;
    const CompartmentSpec& Cs = BF.zones().spec(R);
    if (!bTimber && P.z() - Cs.z0 > kContentsHigh) return;  // over the desks and shelves: nothing there to light
    BF.zones().ignite(R, FMath::Clamp(P.x(), Cs.x0, Cs.x1), FMath::Clamp(P.y(), Cs.y0, Cs.y1));
    F->bQuiet = false;
    UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the thermite lit %s; room %d (storey %d) alight"), *B->GetName(),
           bTimber ? TEXT("timber") : TEXT("the room's contents"), R, BF.storeyOf(R));
}

void UDestructFireWorld::StepThermite(double Dt) {
    if (!Charges.Num() || Dt <= 0) return;
    ADestructEffects* FX = ADestructEffects::Get(GetWorld());
    ADestructFuel* Fuel = ADestructFuel::Get(GetWorld());
    for (int32 I = Charges.Num() - 1; I >= 0; --I) {
        FThermite& C = Charges[I];
        auto Done = [&](const FString& How) {
            FString What;
            if (C.bSteel) {
                ADestructBuilding* B = C.Building.Get();
                const double Left = B && B->FireFrame() ? B->MemberRemaining(C.Member) : 0.0;
                What = FString::Printf(TEXT(": %.1f cm2 of its section melted, %.1f %% of it left, %.0f C there"), C.AreaM2 * 1e4, 100.0 * Left, C.TempC);
            }
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: %.2f kg of thermite on %s %d %s%s"),
                   C.Building.IsValid() ? *C.Building->GetName() : TEXT("(gone)"), C.Kg, C.Member != INDEX_NONE ? TEXT("member") : TEXT("floor panel"),
                   C.Member != INDEX_NONE ? C.Member : C.Slab, *How, *What);
            LastBurnt = TEXT("the charge ") + How + What;
            if (AActor* Mesh = C.Mesh.Get()) Mesh->Destroy();
            Charges.RemoveAt(I);
        };
        if (!Ride(C)) {
            Done(TEXT("went with it as it gave way"));
            continue;
        }
        auto Burnt = [&C] { return FMath::Clamp((C.Age - kFuseS) / C.BurnS, 0.0, 1.0); };
        const double Was = Burnt();
        C.Age += Dt;
        const double Is = Burnt();
        const FVector Top = C.At + C.Normal * 14.5 * FMath::Pow(C.Kg / 0.75, 1.0 / 3.0);
        if (Is <= 0) {  // its fuse fizzing
            if (FX) {
                FX->Glow(Top, 1.5f, FLinearColor(1.0f, 0.7f, 0.35f), 3e4f, 0.05f);
                if (FMath::FRand() < 60.0 * Dt) FX->Sparks(Top, C.Normal, 1, 200.0, 60.f);
            }
            continue;
        }
        ADestructBuilding* B = C.Building.Get();
        if (C.bSteel) {
            const dc::structure::Model& Mo = B->FireFrame()->model();
            const dc::structure::Section& Sec = Mo.sections[Mo.members[C.Member].section];
            const ThermiteCut Cut = thermiteCut(Sec, C.bFlange, C.Kg * Is);
            const double Melted = Cut.area - thermiteCut(Sec, C.bFlange, C.Kg * Was).area;
            C.AreaM2 += Melted;
            if (UDestructFire* F = UDestructFire::For(B))
                C.TempC = F->AddHeat(C.Member, kThermiteWarms * kThermiteHeat * C.Kg * (Is - Was), kSteelDensity * Sec.A * kThermiteLength);
            B->SetMemberRemaining(C.Member, B->MemberRemaining(C.Member) - Melted / Sec.A);
            if (B->IsMemberGone(C.Member)) {
                Done(TEXT("has cut it through"));
                continue;
            }
            if (100.0 * Cut.hole >= C.MarkedCm + 1.0) {  // drawn a centimetre at a time
                C.MarkedCm = 100.0 * Cut.hole;
                B->MarkDamage(C.Member, C.At, C.Normal, static_cast<float>(C.MarkedCm));
            }
        }
        if (!C.bLit && C.Age >= kFuseS + kThermiteLightsS) LightFrom(C);
        if (Fuel) Fuel->Ignite(C.At, 0.3, Dt);
        if (FX) {
            // Molten iron at 2,200 C and more: a white spot too bright to look at, its sparks, and white smoke (alumina).
            const float Big = static_cast<float>(FMath::Pow(C.Kg / 0.75, 1.0 / 3.0)), Frame = FMath::Max(1.5f * static_cast<float>(Dt), 0.01f);
            // Its light: a ball at 2,200 C as big as radiates a quarter of its heat (an estimate: half of what neither
            // melts nor warms the steel).
            constexpr double kMolten = 2470.0;
            FX->MoltenSpot(C.At + C.Normal * 4.0,
                           static_cast<float>(100.0 * FMath::Sqrt(0.25 * kThermiteHeat * C.Kg / C.BurnS / (4 * PI * 5.67e-8 * FMath::Pow(kMolten, 4.0)))), kMolten);
            FX->Glow(C.At + C.Normal * 3.0, 7.f * Big, FLinearColor(1.0f, 0.93f, 0.80f), 2e5f, Frame);
            FX->Glow(C.At + C.Normal * 6.0, 16.f * Big * static_cast<float>(FMath::FRandRange(0.8, 1.2)), FLinearColor(1.0f, 0.70f, 0.40f), 2e4f, Frame);
            C.SparksOwed += 220.0 * Big * Dt;
            const int32 N = FMath::FloorToInt32(C.SparksOwed);
            C.SparksOwed -= N;
            FX->Sparks(C.At + C.Normal * 4.0, (C.Normal - FVector::UpVector * 0.3).GetSafeNormal(1e-4, C.Normal), N, 450.0, 65.f);
            if (FMath::FRand() < 12.0 * Dt) FX->Dust(Top, FVector::UpVector, 1, FLinearColor(0.85f, 0.85f, 0.85f), 30.f * Big);
        }
        if (Is >= 1.0) Done(TEXT("burnt out"));
    }
}

FString UDestructFireWorld::ThermiteStatus() const {
    if (!Charges.Num()) return LastBurnt;
    const FThermite& C = Charges.Last();
    if (C.Age < kFuseS) return TEXT("the fuse is burning");
    const double Left = kFuseS + C.BurnS - C.Age;
    const ADestructBuilding* B = C.Building.Get();
    if (!B || !B->FireFrame()) return FString();
    if (!C.bSteel) {
        const bool bTimber = (C.Member != INDEX_NONE ? B->MemberMaterial(C.Member) : B->SlabMaterial()) == EDestructMaterial::Timber;
        return FString::Printf(TEXT("burning, %.0f s to go: %s"), Left, bTimber ? TEXT("it lights the timber") : TEXT("it does nothing to brick or concrete"));
    }
    return FString::Printf(TEXT("burning, %.0f s to go: %.1f %% of the section gone, the steel at %.0f C"), Left,
                           100.0 * (1.0 - B->MemberRemaining(C.Member)), C.TempC);
}

void UDestructFireWorld::Tick(float DeltaTime) {
    StepThermite(DeltaTime);
    Timer += DeltaTime;
    if (Timer < kOutsideStep) return;
    Timer = 0;
    UWorld* World = GetWorld();
    ADestructFuel* Fuel = World ? ADestructFuel::Get(World) : nullptr;
    using dc::ue::DirToCore;
    using dc::ue::ToCore;
    // Fuel's pool fires, rebuilt in the core frame from its views, each with how far it reaches.
    TArray<dc::fuel::PoolFire> Pools;
    TArray<TPair<FVector, double>> Reach;  // world cm, cm
    if (Fuel) {
        for (const ADestructFuel::FPoolFireView& V : Fuel->PoolFires()) {
            dc::fuel::PoolFire F;
            F.base = ToCore(V.Base);
            F.diameter = V.DiameterM;
            F.hrr = V.HrrW;
            F.flameLength = V.FlameLengthM;
            F.tilt = V.TiltRad;
            F.tiltDir = DirToCore(V.TiltDir);
            F.emissivePower = V.EmissivePowerWm2;
            Pools.Add(F);
            // A point source radiating 30 % of its heat (fuel's pool fires: 25-35 %): as far as that gives kReachFlux.
            const double R = FMath::Max(3.0 * V.DiameterM + V.FlameLengthM + 5.0, FMath::Sqrt(0.3 * V.HrrW / (4.0 * PI * kReachFlux)));
            Reach.Add({V.Base, 100.0 * R});
        }
        for (const ADestructFuel::FFireballView& F : Fuel->Fireballs()) Reach.Add({F.Centre(), 150.0 * F.DiameterM});
        for (const ADestructFuel::FFlashFireView& F : Fuel->FlashFires())
            if (F.AgeS <= F.DurationS + kFlashLocal)
                for (const FVector& Cell : F.Cells) Reach.Add({Cell, 100.0 * F.CellM});
    }
    TSet<TWeakObjectPtr<ADestructBuilding>> Now;
    if (Reach.Num()) {
        for (TActorIterator<ADestructBuilding> It(World); It; ++It) {
            ADestructBuilding* B = *It;
            if (!B->FireFrame()) continue;
            const FBox Box = Bounds(B);
            bool bNear = false;
            for (const auto& [At, R] : Reach)
                if (Box.ComputeSquaredDistanceToPoint(At) < R * R) {
                    bNear = true;
                    break;
                }
            if (!bNear) continue;
            if (UDestructFire* F = UDestructFire::For(B); F && F->HeatFromOutside(Pools, *Fuel)) Now.Add(B);
        }
    }
    // Let go of the buildings the fires outside have left.
    for (const TWeakObjectPtr<ADestructBuilding>& W : Heated)
        if (!Now.Contains(W))
            if (ADestructBuilding* B = W.Get())
                if (UDestructFire* F = UDestructFire::Find(B); F && Fuel) F->HeatFromOutside({}, *Fuel);
    Heated = MoveTemp(Now);
}

void UDestructFire::StepWith(double Seconds) {
    Make();
    if (!Fire || Seconds <= 0) return;
    for (auto It = Held.CreateIterator(); It; ++It) {
        if (GameTime - It.Value().At > kHold) {
            It.RemoveCurrent();
            continue;
        }
        Fire->addExposure(static_cast<uint32>(It.Key()), It.Value().E, Seconds);
    }
    bQuiet = false;
    Advance(Seconds, 1e9);
    // The jump is time passing: the next exposures replace these rather than add to them, and ones not renewed
    // run out.
    GameTime += Seconds;
    ++TickCount;
}

double UDestructFire::MemberTemperatureC(int32 Member) const {
    if (!Fire || Member < 0 || Member >= static_cast<int32>(Fire->memberCount())) return 20.0;
    return C(Fire->memberTemperature(static_cast<uint32>(Member)));
}

void UDestructFire::Advance(double FireSeconds, double Budget) {
    ADestructBuilding* B = Building();
    dc::structure::DynamicFrame* Frame = B ? B->FireFrame() : nullptr;
    if (!Fire || !Frame) return;
    Owed += FireSeconds;
    const double T0 = FPlatformTime::Seconds();
    bool bStepped = false;
    while (Owed >= kStep && FPlatformTime::Seconds() - T0 < Budget) {
        Fire->step(kStep);
        Time += kStep;
        Owed -= kStep;
        LogTimer += kStep;
        QuietCheck += kStep;
        bStepped = true;
        if (Budget > 1e3 && FMath::Fmod(Time, 30.0) < kStep) Fire->apply(*Frame);  // firestep: the frame as it goes
    }
    if (Owed > kMaxOwed) {
        if (!bBehindLogged) {
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the fire can't keep up with dc.Fire.Speed %.0f; running slower"),
                   *B->GetName(), Speed());
        }
        bBehindLogged = true;
        Owed = kMaxOwed;
    }
    if (!bStepped) return;
    Fire->apply(*Frame);
    Report();
    if (QuietCheck >= kLogEvery) {
        // Nothing burning, nothing hot left and no heat from outside: stop stepping until something lights.
        QuietCheck = 0;
        const ZoneFire& Z = Fire->zones();
        bool bWarm = IsBurning() || Held.Num() > 0;
        for (int32 R = 0; R < Z.compartmentCount() && !bWarm; ++R) bWarm = Z.state(R).upperT > kAmbient + 2;
        for (uint32 I = 0; I < Fire->memberCount() && !bWarm; ++I) bWarm = Fire->memberTemperature(I) > kAmbient + 5;
        bQuiet = !bWarm;
        if (bQuiet) {
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the fire is out and cold at %.1f min"), *B->GetName(), Time / 60);
        }
    }
}

void UDestructFire::Report() {
    ADestructBuilding* B = Building();
    const dc::structure::DynamicFrame* Frame = B ? B->FireFrame() : nullptr;
    if (!Fire || !Frame) return;
    const ZoneFire& Z = Fire->zones();
    const dc::structure::Model& M = Frame->model();
    const FString Name = B->GetName();
    const double Min = Time / 60.0;
    for (int32 R = 0; R < Z.compartmentCount(); ++R) {
        const CompartmentState& S = Z.state(R);
        if (static_cast<uint8>(S.phase) == RoomPhase[R]) continue;
        RoomPhase[R] = static_cast<uint8>(S.phase);
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s room %d (storey %d) %s at %.1f min: %.1f MW, smoke %.0f C"), *Name, R,
               Fire->storeyOf(R), PhaseName(S.phase), Min, S.hrr / 1e6, C(S.upperT));
    }
    while (VentOpen.Num() < Z.ventCount()) VentOpen.Add(Z.vent(VentOpen.Num()).open);  // (leaks, added at the first step)
    for (int32 V = 0; V < Z.ventCount(); ++V) {
        const bool bOpen = Z.vent(V).open;
        if (bOpen == (VentOpen[V] != 0)) continue;
        VentOpen[V] = bOpen;
        const VentSpec& S = Z.ventSpec(V);
        if (!bOpen) continue;
        if (S.kind == VentKind::Window && Z.vent(V).paneT < kAmbient + 50) {
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: window of room %d (storey %d) broken in at %.1f min"), *Name, S.a,
                   Fire->storeyOf(S.a), Min);
        } else if (S.kind == VentKind::Window) {
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: window of room %d (storey %d) broke at %.1f min, its glass at %.0f C, the smoke at %.0f C"),
                   *Name, S.a, Fire->storeyOf(S.a), Min, C(Z.vent(V).paneT), C(Z.state(S.a).upperT));
        } else if (S.kind == VentKind::Door) {
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: door of room %d burnt through at %.1f min"), *Name, S.a, Min);
        }
    }
    for (int32 I = 0; I < MemberGone.Num(); ++I) {
        const auto& D = Frame->member(I);
        if (!Fire->memberHeated(I)) continue;
        const int32 Room = Fire->memberCompartment(I);
        const int32 Storey = Room >= 0 ? Fire->storeyOf(Room) : -1;
        double Rot = 0;
        for (const auto& H : D.hinge) Rot = FMath::Max3(Rot, FMath::Abs(H.y), FMath::Abs(H.z));
        if (!MemberYield[I] && !D.failed && (D.hinge[0].yielding || D.hinge[1].yielding || D.folded)) {
            MemberYield[I] = 1;
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: %s %d (storey %d) yielding at %.0f C, %.1f min: %.0f %% of its strength left"),
                   *Name, RoleName(M.members[I].role), I, Storey, C(Fire->memberTemperature(I)), Min, 100 * D.fireStrength);
        }
        if (!MemberGone[I] && D.failed) {
            MemberGone[I] = 1;
            UE_LOG(LogDestructFire, Log,
                   TEXT("DcFire: %s: %s %d (storey %d) gave way at %.0f C after %.1f min (%s): strength %.0f %%, stiffness %.0f %%, hinges %.0f mrad"),
                   *Name, RoleName(M.members[I].role), I, Storey, C(Fire->memberTemperature(I)), Min,
                   UTF8_TO_TCHAR(dc::structure::toString(D.failure)), 100 * D.fireStrength, 100 * D.fireStiffness, 1e3 * Rot);
        }
    }
    for (int32 P = 0; P < PanelGone.Num(); ++P) {
        if (PanelGone[P] || Frame->panelActive(P)) continue;
        PanelGone[P] = 1;
        const int32 Below = Fire->panelBelow(P);
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s: the floor over room %d (storey %d) fell at %.1f min, the smoke under it at %.0f C"),
               *Name, Below, Below >= 0 ? Fire->storeyOf(Below) : -1, Min, Below >= 0 ? C(Z.state(Below).upperT) : 20.0);
    }
    if (LogTimer >= kLogEvery) {
        LogTimer = 0;
        UE_LOG(LogDestructFire, Log, TEXT("DcFire: %s"), *Describe());
    }
}

FString UDestructFire::Describe() const {
    const ADestructBuilding* B = Building();
    if (!Fire || !B) return TEXT("no fire");
    const ZoneFire& Z = Fire->zones();
    int32 Burning = 0, HotRoom = -1, Windows = 0, Broken = 0, Gone = 0, HotSteel = -1, HotOther = -1;
    double Q = 0, Hottest = kAmbient, Steel = kAmbient, Other = kAmbient;
    for (int32 R = 0; R < Z.compartmentCount(); ++R) {
        const CompartmentState& S = Z.state(R);
        const bool bOn = S.phase == FirePhase::Growing || S.phase == FirePhase::Developed || S.phase == FirePhase::Decay;
        Burning += bOn;
        Q += S.hrr;
        if (S.upperT > Hottest) Hottest = S.upperT, HotRoom = R;
    }
    for (int32 V = 0; V < Z.ventCount(); ++V)
        if (Z.ventSpec(V).kind == VentKind::Window) ++Windows, Broken += Z.vent(V).open;
    const dc::structure::DynamicFrame* Frame = B->FireFrame();
    for (uint32 I = 0; I < Fire->memberCount(); ++I) {
        const double T = Fire->memberTemperature(I);
        const bool bSteel = Frame && Frame->model().materials[Frame->model().members[I].material].kind == dc::structure::MaterialKind::Steel;
        if (bSteel && T > Steel) Steel = T, HotSteel = I;
        if (!bSteel && T > Other) Other = T, HotOther = I;
        Gone += MemberGone.IsValidIndex(I) && MemberGone[I];
    }
    int32 Fallen = 0;
    for (uint8 P : PanelGone) Fallen += P;
    return FString::Printf(
        TEXT("%s at %.1f min: %d rooms burning (%.1f MW), hottest smoke %.0f C (room %d, storey %d); %d of %d windows broken; ")
            TEXT("hottest steel %.0f C (member %d), other %.0f C (member %d); %d members and %d floors given way to fire; %s fuel, protection %s"),
        *B->GetName(), Time / 60, Burning, Q / 1e6, C(Hottest), HotRoom, HotRoom >= 0 ? Fire->storeyOf(HotRoom) : -1, Broken, Windows,
        C(Steel), HotSteel, C(Other), HotOther, Gone, Fallen, OccupancyName(Use), Fire->protection() ? TEXT("on") : TEXT("off"));
}

void UDestructFire::Rooms(TArray<FFireRoomView>& Out) const {
    Out.Reset();
    const ADestructBuilding* B = Building();
    if (!Fire || !B) return;
    const ZoneFire& Z = Fire->zones();
    for (int32 R = 0; R < Z.compartmentCount(); ++R) {
        const CompartmentSpec& S = Z.spec(R);
        const CompartmentState& St = Z.state(R);
        FFireRoomView V;
        for (int32 K = 0; K < 8; ++K)
            V.Box += B->ModelToWorld(FVector(K & 1 ? S.x1 : S.x0, K & 2 ? S.y1 : S.y0, K & 4 ? S.z1 : S.z0));
        V.Storey = Fire->storeyOf(R);
        V.Phase = St.phase;
        V.HrrW = St.hrr;
        V.UpperK = St.upperT;
        V.LowerK = St.lowerT;
        V.LayerZ = B->ModelToWorld(FVector(S.x0, S.y0, S.z0 + St.layerHeight)).Z;
        V.Extinction = St.extinction;
        V.Emissivity = St.emissivity;
        V.FireAt = B->ModelToWorld(FVector(St.fireX, St.fireY, S.z0));
        Out.Add(V);
    }
}

void UDestructFire::Openings(TArray<FFireOpeningView>& Out) const {
    Out.Reset();
    const ADestructBuilding* B = Building();
    if (!Fire || !B) return;
    const ZoneFire& Z = Fire->zones();
    for (int32 V = 0; V < Z.ventCount(); ++V) {
        if (Z.isLeak(V)) continue;
        const VentSpec& S = Z.ventSpec(V);
        const VentState& St = Z.vent(V);
        FFireOpeningView O;
        const FVector Mid(S.x, S.y, 0.5 * (S.sill + S.soffit));
        O.Centre = B->ModelToWorld(Mid);
        O.Normal = (B->ModelToWorld(Mid + FVector(S.nx, S.ny, 0)) - O.Centre).GetSafeNormal();
        O.WidthCm = 100.0 * S.width;
        O.SillZ = B->ModelToWorld(FVector(S.x, S.y, S.sill)).Z;
        O.SoffitZ = B->ModelToWorld(FVector(S.x, S.y, S.soffit)).Z;
        O.bWindow = S.kind == VentKind::Window;
        O.bOutside = S.b == kOutside;
        O.bOpen = St.open;
        O.OutflowKgS = St.outflow;
        O.InflowKgS = St.inflow;
        O.NeutralZ = B->ModelToWorld(FVector(S.x, S.y, St.neutralPlane)).Z;
        O.FlameW = St.flameHrr;
        O.FlameLengthCm = 100.0 * St.flameLength;
        O.FlameOutCm = 100.0 * St.flameOut;
        O.FlameDepthCm = 100.0 * St.flameDepth;
        O.FlameK = St.flameT;
        Out.Add(O);
    }
}

void UDestructFire::DrawDebug() const {
    UWorld* W = GetWorld();
    const ADestructBuilding* B = Building();
    if (!W || !B || !Fire) return;
    TArray<FFireRoomView> Rs;
    Rooms(Rs);
    for (const FFireRoomView& R : Rs) {
        if (R.UpperK < kAmbient + 20 && R.Phase == FirePhase::None) continue;
        const bool bOn = R.Phase == FirePhase::Growing || R.Phase == FirePhase::Developed || R.Phase == FirePhase::Decay;
        DrawDebugBox(W, R.Box.GetCenter(), R.Box.GetExtent(), bOn ? FColor::Red : FColor(120, 120, 120), false, -1, 0, bOn ? 6 : 2);
        const FBox Smoke(FVector(R.Box.Min.X, R.Box.Min.Y, FMath::Max(R.LayerZ, R.Box.Min.Z)), R.Box.Max);
        FColor Col = HeatColour(R.UpperK);
        Col.A = 60;
        DrawDebugSolidBox(W, Smoke.GetCenter(), Smoke.GetExtent(), Col, false, -1, 0);
        DrawDebugString(W, R.Box.GetCenter(), FString::Printf(TEXT("%s %.1f MW %.0f C"), PhaseName(R.Phase), R.HrrW / 1e6, C(R.UpperK)),
                        nullptr, FColor::White, 0, false, 1.2f);
        if (bOn) DrawDebugSphere(W, R.FireAt + FVector(0, 0, 30), 40, 8, FColor::Orange, false, -1, 0, 3);
    }
    TArray<FFireOpeningView> Os;
    Openings(Os);
    for (const FFireOpeningView& O : Os) {
        if (!O.bOpen || !O.bWindow) continue;
        const FVector Side = FVector::CrossProduct(O.Normal, FVector::UpVector) * 0.5 * O.WidthCm;
        const FVector Lo(O.Centre.X, O.Centre.Y, O.SillZ), Hi(O.Centre.X, O.Centre.Y, O.SoffitZ);
        DrawDebugLine(W, Lo - Side, Hi + Side, FColor::Cyan, false, -1, 0, 3);
        DrawDebugLine(W, Lo + Side, Hi - Side, FColor::Cyan, false, -1, 0, 3);
        if (O.FlameLengthCm > 0)
            DrawDebugLine(W, Hi + O.Normal * 60, Hi + O.Normal * 60 + FVector(0, 0, O.FlameLengthCm), HeatColour(O.FlameK), false, -1, 0, 12);
    }
    for (uint32 I = 0; I < Fire->memberCount(); ++I) {
        if (Fire->memberTemperature(I) < fromC(100) || B->IsMemberGone(I)) continue;
        FVector A, E, Y;
        if (B->MemberEnds(I, A, E, Y)) DrawDebugLine(W, A, E, HeatColour(Fire->memberTemperature(I)), false, -1, 0, 10);
    }
}

bool UDestructFire::ParseOccupancy(const FString& Name, Occupancy& Out) {
    for (int32 U = 0; U <= static_cast<int32>(Occupancy::Transport); ++U)
        if (Name.Equals(OccupancyName(static_cast<Occupancy>(U)), ESearchCase::IgnoreCase)) {
            Out = static_cast<Occupancy>(U);
            return true;
        }
    return false;
}

bool UDestructFire::RunCommand(UWorld* World, const TArray<FString>& A, const TArray<ADestructBuilding*>& Buildings) {
    if (A.Num() == 0) return false;
    const FString& Cmd = A[0];
    auto F = [&A](int32 I) { return A.IsValidIndex(I) ? FCString::Atod(*A[I]) : 0.0; };
    auto Fire = [&](int32 I) -> UDestructFire* {
        const int32 B = A.IsValidIndex(I) ? FCString::Atoi(*A[I]) : -1;
        return Buildings.IsValidIndex(B) ? For(Buildings[B]) : nullptr;
    };
    if (Cmd == TEXT("fire") && (A.Num() == 5 || A.Num() == 6)) {
        // fire B STOREY FX FY [window]: a fire in storey STOREY (0 the ground storey) at FX, FY across the footprint
        // (the model's axes, 0 to 1); window: thrown in through the room's nearest window, which breaks.
        UDestructFire* Fi = Fire(1);
        return Fi && Fi->IgniteStorey(FCString::Atoi(*A[2]), F(3), F(4), A.Num() == 6 && A[5] == TEXT("window"));
    }
    if (Cmd == TEXT("firespeed") && A.Num() == 2) {
        CVarFireSpeed->Set(static_cast<float>(F(1)));  // firespeed X: fire seconds per game second
        return true;
    }
    if (Cmd == TEXT("firestep") && A.Num() == 3) {
        // firestep B SECONDS: the fire that much further at once (the frame weakened as it goes, but not moved)
        UDestructFire* Fi = Fire(1);
        if (!Fi) return false;
        Fi->StepWith(F(2));
        return true;
    }
    if (Cmd == TEXT("fireuse") && A.Num() == 3) {
        Occupancy U;  // fireuse B OCCUPANCY: what the rooms hold (before any fire there)
        UDestructFire* Fi = Fire(1);
        return Fi && ParseOccupancy(A[2], U) && Fi->SetOccupancy(U);
    }
    if (Cmd == TEXT("fireprotect") && A.Num() == 3) {
        UDestructFire* Fi = Fire(1);  // fireprotect B 0|1: the steel's sprayed fire protection
        if (!Fi) return false;
        Fi->SetProtection(FCString::Atoi(*A[2]) != 0);
        return true;
    }
    if (Cmd == TEXT("fireinfo")) {
        for (int32 B = 0; B < Buildings.Num(); ++B) {
            if (A.Num() == 2 && FCString::Atoi(*A[1]) != B) continue;
            const UDestructFire* Fi = Find(Buildings[B]);
            UE_LOG(LogDestructFire, Log, TEXT("DcFire: building %d: %s"), B, Fi ? *Fi->Describe() : TEXT("no fire"));
        }
        return true;
    }
    if (Cmd == TEXT("firewindow") && (A.Num() == 5 || A.Num() == 6)) {
        // firewindow B STOREY K DIST [PITCH]: the player DIST m out from window K of the storey's outside windows
        // (in from it, facing out, if negative), looking at its middle
        const int32 B = FCString::Atoi(*A[1]);
        return Buildings.IsValidIndex(B) &&
               UDestructFireWorld::AimAtWindow(Buildings[B], FCString::Atoi(*A[2]), FCString::Atoi(*A[3]), F(4), A.Num() == 6 ? F(5) : 0.0);
    }
    if (Cmd == TEXT("firedebug") && A.Num() == 2) {
        CVarFireDebug->Set(FCString::Atoi(*A[1]));
        return true;
    }
    return false;
}
