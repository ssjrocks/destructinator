// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Fuel in the game (docs/fuel.md): storage tanks the player can hole, the spills they make on the ground, the pool
// fires those spills burn as, the heat the fires send to steel members, pressurised liquefied-gas tanks that vent and
// BLEVE in a fire, and the vapour clouds that drift off spills and relief valves and burn as flash fires or explode
// where they fill congested space. The physics is DestructCore's Fuel/ (FuelProducts, Tank, Spill, PoolFire, Bleve,
// VapourCloud); this actor holds it, steps it, draws stand-ins and passes blasts on to the buildings.
#pragma once

#include "CoreMinimal.h"
#include "DestructTools.h"
#include "Fuel/Bleve.h"
#include "Fuel/PoolFire.h"
#include "Fuel/Spill.h"
#include "Fuel/Tank.h"
#include "Fuel/VapourCloud.h"
#include "GameFramework/Actor.h"
#include "Templates/UniquePtr.h"

#include "DestructFuel.generated.h"

class ADestructBuilding;
class ADestructVehicle;
class UInstancedStaticMeshComponent;

UCLASS()
class DESTRUCTGAME_API ADestructFuel : public AActor {
    GENERATED_BODY()

public:
    ADestructFuel();
    static ADestructFuel* Get(UWorld* World, bool bSpawn = false);
    static bool ParseProduct(const FString& Name, dc::fuel::ProductId& Out);

    // An atmospheric storage tank, a vertical cylinder standing on the ground at Base (world, cm), its fill a share of
    // its height. Returns its index.
    int32 AddStorageTank(dc::fuel::ProductId Product, const FVector& Base, double DiameterM, double HeightM, double Fill);
    // A pressurised liquefied-gas tank (an LPG bullet) lying on saddles, its axis along YawDeg, centre at Centre (cm).
    int32 AddPressureTank(dc::fuel::ProductId Product, const FVector& Centre, double LengthM, double DiameterM, double Fill,
                          double YawDeg);
    // A road tanker's tank (docs/fuel.md): with a liquid fuel, its compartments (the vehicle's payload groups) as
    // tanks; with a liquefied gas, one pressure tank across them (an LPG truck); Fill of their capacity. They move
    // with it, drain through holes that tools cut and crashes tear (beams broken round a compartment), and give it
    // their fuel's mass as its payload. The first tank's index, or INDEX_NONE.
    int32 AddVehicleTank(ADestructVehicle* Vehicle, dc::fuel::ProductId Product, double Fill);
    int32 NumTanks() const { return Tanks.Num(); }
    // Takes a tank away, as if it had never been there (what it spilt and what burns stay). False if it's gone.
    bool RemoveTank(int32 Tank);
    bool TankGone(int32 Tank) const { return !Tanks.IsValidIndex(Tank) || Tanks[Tank].bGone; }
    int32 TankFromHit(const FHitResult& Hit) const;  // the tank a trace hit, or INDEX_NONE
    // The point on a tank's shell HeightM above its bottom on the side facing From (world, cm).
    FVector TankShellPoint(int32 Tank, double HeightM, const FVector& From) const;
    double ShellThickness(int32 Tank) const { return Tanks.IsValidIndex(Tank) ? Tanks[Tank].ShellM : 0.0; }  // m
    // A tool used on a tank for Dt s at a world point: the grinder, the oxy-fuel torch and the thermal lance cut a hole
    // through the shell, which grows as they work; the torch's and lance's flames light what comes out. Returns the
    // tool's status line.
    FString WorkTank(int32 Tank, EDestructTool Tool, float Dt, const FVector& At, const FVector& Normal);
    // A flame or something hot enough (a charge's fireball, a torch, a match) RadiusM across at a world point: it lights
    // a spill it touches and a vapour cloud it meets inside its flammable limits.
    void Ignite(const FVector& At, double RadiusM, double Dt = 0.0);
    // Pours VolumeM3 of liquid onto the ground at a world point (a spill from a crashed tanker, for scripts).
    void Pour(dc::fuel::ProductId Product, const FVector& At, double VolumeM3);
    // Steps the fuel world Seconds at once (scripts): tanks, spills, fires, clouds and the steel they heat.
    void Advance(double Seconds);
    // A steel member whose temperature is logged with Describe (scripts).
    void Watch(ADestructBuilding* Building, int32 Member);
    // The world's wind, which the dust and smoke follow too (dc.Wind.Speed, dc.Wind.Direction): m/s, toward degrees.
    void SetWind(double SpeedMs, double TowardYawDeg);
    static void SetWorldWind(double SpeedMs, double TowardYawDeg);  // the same, without a fuel world (it follows when made)
    double GroundZ(const FVector& At) const;  // the ground's height under a world point (cm), by a trace down
    FString Describe() const;

    // What the effects stream draws (docs/fuel.md, "For the effects stream").
    struct FPoolFireView {
        FVector Base = FVector::ZeroVector;    // centre of the burning area, on the ground (world, cm)
        FVector2D Lo = FVector2D::ZeroVector, Hi = FVector2D::ZeroVector;  // its bounding box (world, cm)
        double AreaM2 = 0, DiameterM = 0, FlameLengthM = 0, TiltRad = 0;
        FVector TiltDir = FVector::ForwardVector;  // downwind, horizontal
        double EmissivePowerWm2 = 0, HrrW = 0, SootYield = 0;
    };
    struct FFireballView {
        FVector Ground = FVector::ZeroVector;  // under its centre (world, cm); it rises to 0.75 D
        double DiameterM = 0, DurationS = 0, AgeS = 0, EmissivePowerWm2 = 0;
        FVector Centre() const;
    };
    struct FFlashFireView {
        TArray<FVector> Cells;   // centres (world, cm) of the cells the flame went through
        TArray<float> Arrival;   // s after ignition the front reached each
        double CellM = 0, AgeS = 0, DurationS = 0;
    };
    TArray<FPoolFireView> PoolFires() const;
    const TArray<FFireballView>& Fireballs() const { return FireballList; }
    const TArray<FFlashFireView>& FlashFires() const { return FlashList; }

    virtual void Tick(float DeltaSeconds) override;

private:
    struct FTank {
        bool bPressure = false;
        dc::fuel::ProductId Product = dc::fuel::ProductId::Gasoline;
        FVector Base = FVector::ZeroVector;  // storage: centre of its floor; pressure: its centre (world, cm)
        double YawDeg = 0, DiameterM = 0, HeightM = 0, LengthM = 0, ShellM = 0.008;
        dc::fuel::Compartment Store;             // storage tanks
        TUniquePtr<dc::fuel::PressureTank> Gas;  // pressure tanks
        // The hole being cut: m of kerf so far and where.
        double KerfM = 0;
        int32 Hole = INDEX_NONE;
        FVector HoleAt = FVector::ZeroVector, HoleNormal = FVector::ForwardVector;
        double FlameAtHole = 0;   // s left of a tool's flame at the hole
        bool bReliefLogged = false, bGone = false;
        double PendingKg = 0, PendingTimer = 0;  // released vapour gathered for the next puff
        FVector PendingAt = FVector::ZeroVector;
        bool bJetLogged = false;
        int32 Instance = INDEX_NONE;
        // On a road tanker: the vehicle, its payload groups (one compartment, or all of them for a pressure tank) and
        // each one's share of the tank's mass; the nodes and the beams between them as built; how many of those
        // beams have broken and the hole their tear made. C, F, Y, U: the tank's centre and the vehicle's axes now
        // (core frame, m); CentreOffset: the centre from its nodes' mean as built, and each hole (where, which way)
        // in the vehicle's axes from the centre.
        bool bVehicle = false;
        TWeakObjectPtr<ADestructVehicle> Vehicle;
        TArray<int32> Groups, Nodes, Beams;
        TArray<double> Shares, Sent;
        int32 BrokenSeen = 0, TearHole = INDEX_NONE;
        double TornM2 = 0;
        FVector TearAt = FVector::ZeroVector;
        Eigen::Vector3d C = Eigen::Vector3d::Zero(), F = Eigen::Vector3d::UnitX(), Y = Eigen::Vector3d::UnitY(),
                        U = Eigen::Vector3d::UnitZ(), CentreOffset = Eigen::Vector3d::Zero();
        TArray<Eigen::Vector3d> HoleLocal, HoleNormalLocal;
    };
    struct FSpill {
        dc::fuel::ProductId Product;
        TUniquePtr<dc::fuel::SpillGrid> Grid;
        TUniquePtr<dc::fuel::VapourCloud> Cloud;
        double PendingKg = 0, PendingTimer = 0;   // vapour gathered for the next puff
        Eigen::Vector2d PendingAt = Eigen::Vector2d::Zero();
        bool bWasBurning = false;
    };
    struct FHeated {
        TWeakObjectPtr<ADestructBuilding> Building;
        int32 Member = INDEX_NONE;
        double TempC = 20.0;
        dc::fuel::HeatExposure Last;
    };

    void StepWorld(double Dt);
    bool bJumping = false;  // in Advance: the buildings' fires are stepped along with the fuel world
    FSpill& SpillFor(dc::fuel::ProductId Product, const FVector& Near);
    void StepTanks(double Dt);
    void StepFires(double Dt);
    void HeatMembers(double Dt);
    void Rupture(FTank& T);
    // Road tankers: moves a tank and its holes with its vehicle and tears it where its beams broke (false once the
    // vehicle is gone); notes a new hole in the vehicle's axes; hands the vehicle the fuel's mass.
    bool FollowVehicle(FTank& T, int32 I);
    void NoteHole(FTank& T, const FVector& At, const FVector& Normal);
    void SendPayload(FTank& T);
    void Explode(const FVector& At, double KgTnt, const TCHAR* What);
    void BurnCloud(FSpill& S, const FVector& At, double RadiusM);
    dc::fuel::HeatExposure SurfaceExposure(const FVector& At, const FVector& Normal) const;
    void DrawTanks();
    void DrawSpills();
    void DrawFlames(float Dt);
    Eigen::Vector3d WindCore() const;
    void FollowWind();  // the world's wind (dc.Wind.Speed, dc.Wind.Direction), to the spills and clouds if it changed

    TArray<FTank> Tanks;
    TArray<FSpill> Spills;
    TArray<dc::fuel::PoolFire> Fires;   // this step's pool fires (core frame)
    TArray<dc::fuel::ProductId> FireProducts;
    TArray<FFireballView> FireballList;
    TArray<FFlashFireView> FlashList;
    TMap<TPair<ADestructBuilding*, int32>, FHeated> Heated;
    TPair<TWeakObjectPtr<ADestructBuilding>, int32> Watched;
    double WindSpeed = -1.0, WindYaw = 0.0;  // the wind the spills and clouds were last given (-1: none yet)
    double Time = 0, HeatTimer = 0, LogTimer = 0, DrawTimer = 0;
    float FlameRand = 0.37f;

    UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> TankMesh;
    UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> SpillMesh;
};
