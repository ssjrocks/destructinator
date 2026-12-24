// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A building on fire in the game (docs/fire.md): DestructCore's Fire/BuildingFire (a zone fire per bay and storey,
// spread through openings, failed floors and up the facade, and every member heated by EN 1993/1992/1995-1-2) held
// on the building as a component, stepped in fire time and handed to its frame (DynamicFrame::setMemberFire), so the
// floors sag and fail. Script commands fire*, a debug view (dc.Fire.Debug), and views for the effects stream.
#pragma once

#include "Components/ActorComponent.h"
#include "CoreMinimal.h"
#include "Fire/BuildingFire.h"
#include "Fuel/PoolFire.h"
#include "Subsystems/WorldSubsystem.h"
#include "Templates/UniquePtr.h"

#include "DestructFire.generated.h"

class ADestructBuilding;
class ADestructFuel;

// One compartment for the effects stream: world box (cm), its fire and its smoke.
struct FFireRoomView {
    FBox Box = FBox(ForceInit);
    int32 Storey = 0;
    dc::fire::FirePhase Phase = dc::fire::FirePhase::None;
    double HrrW = 0;            // burning inside the room, W (not the flames out of its windows)
    double UpperK = 293.15;     // the smoke layer's temperature, K
    double LowerK = 293.15;     // the air under it, K
    double LayerZ = 0;          // the smoke layer's underside, world cm (at the floor once the room is one zone)
    double Extinction = 0;      // the smoke's light extinction, 1/m (visibility about 3/K m)
    double Emissivity = 0;      // of the smoke layer
    FVector FireAt = FVector::ZeroVector;  // where the fire is (or started), world cm
};
// One opening: a window, door, open bay line or hole between storeys.
struct FFireOpeningView {
    FVector Centre = FVector::ZeroVector;  // world cm
    FVector Normal = FVector::ZeroVector;  // in plan, out of the room (world)
    double WidthCm = 0, SillZ = 0, SoffitZ = 0;  // world cm
    bool bWindow = false, bOutside = false, bOpen = false;
    double OutflowKgS = 0, InflowKgS = 0;  // smoke out of the room, air into it
    double NeutralZ = 0;                   // world cm: smoke goes out above, air comes in below
    double FlameW = 0, FlameLengthCm = 0, FlameK = 293.15;  // flames out of it (EN 1991-1-2 Annex B), W, cm, K
    // Their axis stands this far out from the facade, and they are this deep, half either side of it, and as wide as the
    // opening. Never the forced-draught case (windows on opposite walls), which the fire model doesn't have.
    double FlameOutCm = 0, FlameDepthCm = 0;
};

UCLASS()
class DESTRUCTGAME_API UDestructFire : public UActorComponent {
    GENERATED_BODY()
    friend class UDestructFireWorld;  // the fire tools break its windows and light its rooms

public:
    UDestructFire();
    ~UDestructFire();

    // The building's fire, made on first use; nullptr if the building has no frame yet.
    static UDestructFire* For(ADestructBuilding* Building);
    // Already made (or nullptr).
    static UDestructFire* Find(const ADestructBuilding* Building);

    // Heat from a fire outside the building's rooms (fuel's pool fires and fireballs) on one member: incident
    // radiation (W/m^2, including sigma T_amb^4 for the view the flames leave), the gas round it (K) and its h_c
    // (W/m^2 K). It holds until the next call for that member, for at most 2 s: call it each tick or each second.
    // Several fires: combine them first (dc::fire::combine), or call more than once in the same tick. It counts in
    // game time (the fuel world's), not in the building fire's dc.Fire.Speed.
    void AddExposure(int32 Member, double QInc, double GasT, double Hc);
    // The building's fire Seconds further now, the exposures held all that time: for a world jumped ahead at once
    // (fuelstep, firestep).
    void StepWith(double Seconds);
    double MemberTemperatureC(int32 Member) const;  // as heated here (20 C before any fire)
    // Heat put straight into a steel member by a charge burning on it: Joules into MassKg of its steel, the length round
    // the charge (BuildingFire::addHeat). That steel's temperature after, C.
    double AddHeat(int32 Member, double Joules, double MassKg);

    // A fire starting at a world point (cm), false outside the rooms; bThroughWindow: it came in through the room's
    // nearest window, which breaks (an incendiary thrown in).
    bool Ignite(const FVector& WorldCm, bool bThroughWindow);
    // At a point of storey S's plan: FX, FY from 0 to 1 across the building's footprint.
    bool IgniteStorey(int32 Storey, double FX, double FY, bool bThroughWindow);
    void SetProtection(bool bOn);
    // What the rooms are (fuel load and growth, EN 1991-1-2 Annex E); false once a fire has started.
    bool SetOccupancy(dc::fire::Occupancy Use);
    bool IsBurning() const;
    double FireTime() const { return Time; }  // s since the first fire
    FString Describe() const;

    void Rooms(TArray<FFireRoomView>& Out) const;
    void Openings(TArray<FFireOpeningView>& Out) const;
    const dc::fire::BuildingFire* Core() const { return Fire.Get(); }

    // Fire seconds per game second for every building (dc.Fire.Speed).
    static double Speed();
    // fire, firespeed, firestep, fireuse, fireprotect, fireinfo, firedebug (docs/fire.md); false: not one of them.
    static bool RunCommand(UWorld* World, const TArray<FString>& Args, const TArray<ADestructBuilding*>& Buildings);

    // Fires outside the building on its windows and doors (UDestructFireWorld, once a second): fuel's pool fires and
    // fireballs, and flash fires through its openings. The glass heats and falls out, and the rooms behind take the
    // flames' heat and catch. Returns whether any of it reached the building.
    bool HeatFromOutside(const TArray<dc::fuel::PoolFire>& Pools, const ADestructFuel& Fuel);
    // A blast of KgTnt of TNT at At (cm) on the building (ADestructBuilding::ApplyBlast): the windows it breaks.
    static void OnBlast(ADestructBuilding* Building, const FVector& At, double KgTnt);
    // Inspect mode: the member's temperature and what is left of its strength and stiffness ("" while it is cold).
    FString InspectLine(int32 Member) const;
    // Buildings with a room alight, for the HUD.
    static int32 BurningCount(UWorld* World);
    static bool ParseOccupancy(const FString& Name, dc::fire::Occupancy& Out);

    virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
    ADestructBuilding* Building() const;
    void Make();
    void Advance(double FireSeconds, double Budget);  // fire time on, at most Budget s of wall clock
    void Report();                                    // what changed since the last call, to the log
    void DrawDebug() const;
    void DrawFlames(float Dt);  // the simplest flames that show where the fire is, until the effects stream's
    TArray<int32> OutsideSet;   // vents given a fire outside at the last HeatFromOutside
    float FlameTimer = 0;

    struct FHeld {
        dc::fire::Exposure E;
        double At = 0;    // game time it was given
        uint64 Tick = 0;  // and the tick
    };
    TUniquePtr<dc::fire::BuildingFire> Fire;
    const dc::structure::DynamicFrame* MadeFor = nullptr;  // the frame it was laid out from
    dc::fire::Occupancy Use = dc::fire::Occupancy::Office;
    bool bUseSet = false, bProtect = true, bProtectSet = false;
    TMap<int32, FHeld> Held;
    double Time = 0, Owed = 0, LogTimer = 0, GameTime = 0, QuietCheck = 0;
    uint64 TickCount = 0;
    bool bQuiet = true, bBehindLogged = false;
    FVector2D PlanMin = FVector2D::ZeroVector, PlanMax = FVector2D::ZeroVector;  // the model's footprint, m
    // Last logged: each room's phase, each window's state, members given way, floors gone.
    TArray<uint8> RoomPhase, VentOpen, MemberGone, MemberYield, PanelGone;
};

// Hands fires outside buildings (fuel's pool fires, fireballs and flash fires) to the buildings near them, once a
// second, so that a burning spill or a car against a wall spreads into the building. And the player's fire tools:
// what a torch's flame or a thrown bottle lights.
UCLASS()
class DESTRUCTGAME_API UDestructFireWorld : public UTickableWorldSubsystem {
    GENERATED_BODY()

public:
    virtual void Tick(float DeltaTime) override;
    virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(UDestructFireWorld, STATGROUP_Tickables); }
    virtual bool DoesSupportWorldType(const EWorldType::Type Type) const override {
        return Type == EWorldType::Game || Type == EWorldType::PIE;
    }
    static UDestructFireWorld* Get(const UWorld* World);

    // The oxy-fuel torch's or thermal lance's flame held from Eye to its Tip (world cm) for Dt s, on OnMember or
    // OnSlab of OnBuilding if it is on one (docs/fire.md): a window's glass it is on cracks and falls out, then the
    // room's contents it reaches catch; so do timber it is held on (a joist, floorboards) and a spill under it. Its
    // status line, or empty.
    FString ToolFlame(bool bLance, const FVector& Eye, const FVector& Tip, ADestructBuilding* OnBuilding, int32 OnMember,
                      int32 OnSlab, float Dt);
    // Puts the player Dist m out from the middle of window K of a storey's outside windows (inside, facing out, for
    // a negative Dist), looking at it, the view pitched PitchDeg up: for scripts. False if there is no such window.
    static bool AimAtWindow(ADestructBuilding* Building, int32 Storey, int32 K, double Dist, double PitchDeg);
    // A thrown bottle going From To (world cm): the first window it meets on the way breaks, and it flies on into
    // the room (true, with where it went through).
    bool ThroughWindow(const FVector& From, const FVector& To, FVector& Broke);
    // A Molotov bursting at At (world cm, Normal out of what it hit): in a room, the burning gasoline lights its
    // contents; outside, it runs out into a burning pool on the ground. What it did, for the log and the HUD.
    FString Burst(const FVector& At, const FVector& Normal, double VolumeM3);

    // The flamethrower held on for Dt s more: FlowLs litres a second of burning gasoline leaving From (world cm) at
    // Velocity (cm/s), along its arc to the first thing Trace meets (docs/fire.md). A window's glass it is on breaks, a
    // room it lands in and timber catch, a member it covers is heated, and on the ground it runs out into a burning
    // pool. Its status line, or empty while it is still on its way.
    using FTrace = TFunctionRef<bool(FHitResult&, const FVector&, const FVector&)>;
    FString Stream(const FVector& From, const FVector& Velocity, double FlowLs, double Dt, FTrace Trace);
    void EndStream();  // let go: what is still to be poured is, and the next stream starts at the nozzle again

    // A thermite charge of Kg put on a building's member or slab (the other INDEX_NONE) at At, Normal out of it (world
    // cm), and lit: its fuse, then its burn (dc::fire::thermiteBurnTime). It melts through the steel under it and heats
    // the length round it, and lights timber and a room's contents; brick and concrete only spall under it.
    void PlaceThermite(ADestructBuilding* Building, int32 Member, int32 Slab, const FVector& At, const FVector& Normal, double Kg);
    FString ThermiteStatus() const;  // of the charge placed last that still burns, else what the last one did
    int32 NumThermite() const { return Charges.Num(); }

private:
    // The stream being fired: how long it has been, and the fuel landed and not poured on the ground yet.
    struct FStream {
        double Age = 0, Last = -1, PourIn = 0, LandedM3 = 0;
        FVector LandedAt = FVector::ZeroVector;  // where, world cm (the sum weighted by volume)
        double GlowsOwed = 0;                    // for drawing it, a fraction a frame
    } Jet;
    // The arc flown so far, to what it met or as far as it has got (Path ends there); returns the status line.
    FString Fly(const FVector& From, const FVector& Velocity, double FlowLs, double Dt, FTrace Trace, TArray<FVector>& Path);
    void DrawStream(const TArray<FVector>& Path, double FlowLs, double Dt);  // its glowing fuel, and the effects' flames on it
    void PourLanded();
    bool BurnOnGround(const FVector& Over, double VolumeM3);  // burning gasoline onto the ground under a point
    struct FThermite {
        TWeakObjectPtr<ADestructBuilding> Building;
        int32 Member = INDEX_NONE, Slab = INDEX_NONE;
        // On a member: how far along it (0-1), and the spot and its normal in its axes (across it: local y, z), so it
        // rides on it; else in the world.
        double Along = 0;
        FVector Off = FVector::ZeroVector, Out = FVector::UpVector;
        FVector At = FVector::ZeroVector, Normal = FVector::UpVector;  // now, world cm
        bool bFlange = false, bSteel = false, bLit = false;
        double Kg = 0, BurnS = 0, Age = 0, AreaM2 = 0, TempC = 20.0, SparksOwed = 0, MarkedCm = 0;
        TWeakObjectPtr<AActor> Mesh;
    };
    TArray<FThermite> Charges;
    FString LastBurnt;
    void StepThermite(double Dt);
    static bool Ride(FThermite& C);        // to where the member it is on has gone; false once that has given way
    static void LightFrom(FThermite& C);   // the timber it is on or the room it is in catches
    // How long the tool's flame has stayed on one thing (a window, a room's contents, a timber member).
    struct FDwell {
        TWeakObjectPtr<ADestructBuilding> Building;
        int32 What = INDEX_NONE;
        double Seconds = 0, Last = -1;
    } Dwell;
    double HeldOn(ADestructBuilding* B, int32 What, double Dt);
    double Timer = 0;
    TSet<TWeakObjectPtr<ADestructBuilding>> Heated;  // buildings given fires outside last time
};
