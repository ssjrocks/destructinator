// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Fuel in the game: tanks, spills, pool fires, BLEVEs and vapour clouds (docs/fuel.md). The models are DestructCore's
// Fuel/; this file places them in the world, steps them, and passes their heat and blasts on.
#include "DestructFuel.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "DcConvert.h"
#include "DestructBuilding.h"
#include "DestructCharacter.h"
#include "DestructDebris.h"
#include "DestructEffects.h"
#include "DestructFire.h"
#include "Engine/CollisionProfile.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Kismet/GameplayStatics.h"
#include "Materials/MaterialInterface.h"
#include "UObject/ConstructorHelpers.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructFuel, Log, All);

using namespace dc::fuel;
using dc::ue::DirToCore;
using dc::ue::ToCore;
using dc::ue::ToUE;

namespace {
constexpr int32 kCustomFloats = 5;         // M_Structure: RGB, metallic, roughness
constexpr double kStep = 0.1;              // s, the fuel world's step
constexpr double kSpillCell = 0.5;         // m
constexpr int32 kSpillCells = 128;         // a grid 64 m across round the first tank of each product
constexpr double kHeatStep = 1.0;          // s between member heat updates (EN 1993-1-2 4.2.5.1 allows up to 5 s)
constexpr double kSteelDensity = 7850.0;   // kg/m^3
constexpr double kSteelEmissivity = 0.7;   // EN 1993-1-2 2.2
// API 650 5.6.1.1: the least shell thickness of a welded storage tank under 15 m across is 5 mm.
constexpr double kStorageShell = 0.005;

Eigen::Vector2d Flat(const Eigen::Vector3d& P) { return Eigen::Vector2d(P.x(), P.y()); }

void SetLook(UInstancedStaticMeshComponent* Mesh, int32 I, const FLinearColor& C, float Metallic, float Roughness,
             bool bDirty) {
    const float Data[kCustomFloats] = {C.R, C.G, C.B, Metallic, Roughness};
    Mesh->SetCustomData(I, MakeArrayView(Data, kCustomFloats), bDirty);
}

// The share of a convex section's perimeter that a distant source in direction S sees, for a member along Axis with
// its depth along LocalY (projected width over perimeter, as PoolFire's sectionExposure takes it).
double SeenShare(const Eigen::Vector3d& S, const Eigen::Vector3d& Axis, const Eigen::Vector3d& LocalY, double Depth,
                 double Width) {
    const Eigen::Vector3d Z = Axis.cross(LocalY).normalized();
    const double P = 2.0 * (Depth + Width);
    return P > 0 ? (Width * std::abs(S.dot(LocalY)) + Depth * std::abs(S.dot(Z))) / P : 0.0;
}
}  // namespace

FVector ADestructFuel::FFireballView::Centre() const {
    // It lifts off as it burns: from half its diameter up to 0.75 D (CCPS), linearly over its life.
    const double Share = DurationS > 0 ? FMath::Clamp(AgeS / DurationS, 0.0, 1.0) : 1.0;
    return Ground + FVector(0, 0, (0.5 + 0.25 * Share) * DiameterM * 100.0);
}

ADestructFuel::ADestructFuel() {
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PostPhysics;
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CylinderFinder(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeFinder(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> MaterialFinder(TEXT("/Game/Destruct/M_Structure.M_Structure"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> FallbackFinder(
        TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    UMaterialInterface* Material = MaterialFinder.Succeeded() ? MaterialFinder.Object : FallbackFinder.Object;
    auto Make = [&](const TCHAR* Name, UStaticMesh* Mesh, bool bCollide) {
        UInstancedStaticMeshComponent* C = CreateDefaultSubobject<UInstancedStaticMeshComponent>(Name);
        C->SetupAttachment(RootComponent);
        C->SetMobility(EComponentMobility::Movable);
        C->SetStaticMesh(Mesh);
        C->SetMaterial(0, Material);
        C->NumCustomDataFloats = kCustomFloats;
        C->SetCollisionProfileName(bCollide ? UCollisionProfile::BlockAll_ProfileName
                                            : UCollisionProfile::NoCollision_ProfileName);
        C->SetCanEverAffectNavigation(false);
        return C;
    };
    TankMesh = Make(TEXT("Tanks"), CylinderFinder.Object, true);
    SpillMesh = Make(TEXT("Spills"), CubeFinder.Object, false);
}

ADestructFuel* ADestructFuel::Get(UWorld* World, bool bSpawn) {
    if (!World || !World->IsGameWorld()) return nullptr;
    if (TActorIterator<ADestructFuel> It(World); It) return *It;
    if (!bSpawn) return nullptr;
    FActorSpawnParameters P;
    P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    return World->SpawnActor<ADestructFuel>(FVector::ZeroVector, FRotator::ZeroRotator, P);
}

bool ADestructFuel::ParseProduct(const FString& Name, ProductId& Out) {
    auto Squash = [](FString S) {
        S = S.ToLower();
        S.ReplaceInline(TEXT(" "), TEXT(""));
        S.ReplaceInline(TEXT("-"), TEXT(""));
        return S;
    };
    const FString N = Squash(Name);
    if (N == TEXT("petrol")) return Out = ProductId::Gasoline, true;
    if (N == TEXT("lpg")) return Out = ProductId::Propane, true;
    for (int32 I = 0; I < static_cast<int32>(ProductId::Count); ++I) {
        const ProductId Id = static_cast<ProductId>(I);
        if (Squash(FString(ANSI_TO_TCHAR(productName(Id)))) == N) return Out = Id, true;
    }
    return false;
}

double ADestructFuel::GroundZ(const FVector& At) const {
    FHitResult Hit;
    FCollisionQueryParams Params(SCENE_QUERY_STAT(DestructFuelGround), false, this);
    const FVector Up(0, 0, 50000.0);
    if (GetWorld()->LineTraceSingleByObjectType(Hit, At + Up, At - Up, FCollisionObjectQueryParams(ECC_WorldStatic), Params))
        return Hit.ImpactPoint.Z;
    return 0.0;
}

Eigen::Vector3d ADestructFuel::WindCore() const {
    return DirToCore(FRotator(0, WindYaw, 0).Vector()) * WindSpeed;
}

void ADestructFuel::SetWind(double SpeedMs, double TowardYawDeg) {
    WindSpeed = FMath::Max(0.0, SpeedMs);
    WindYaw = TowardYawDeg;
    const Eigen::Vector3d W = WindCore();
    for (FSpill& S : Spills) {
        S.Grid->settings().windSpeed = WindSpeed;
        S.Cloud->settings().windSpeed = WindSpeed;
        if (WindSpeed > 0) S.Cloud->settings().windDir = Eigen::Vector2d(W.x(), W.y()).normalized();
    }
}

ADestructFuel::FSpill& ADestructFuel::SpillFor(ProductId Product, const FVector& Near) {
    for (FSpill& S : Spills)
        if (S.Product == Product) return S;
    FSpill& S = Spills.AddDefaulted_GetRef();
    S.Product = Product;
    const Eigen::Vector3d C = ToCore(Near);
    const Eigen::Vector2d Origin(C.x() - 0.5 * kSpillCells * kSpillCell, C.y() - 0.5 * kSpillCells * kSpillCell);
    SpillSettings Set;
    Set.windSpeed = WindSpeed;
    S.Grid = MakeUnique<SpillGrid>(kSpillCells, kSpillCells, kSpillCell, Origin, product(Product), Set);
    // The ground's heights from the world (the test block is flat), and the tanks standing on it as walls.
    for (int32 J = 0; J < kSpillCells; ++J)
        for (int32 I = 0; I < kSpillCells; ++I) {
            const Eigen::Vector2d P = S.Grid->cellCentre(I, J);
            S.Grid->setGround(I, J, GroundZ(ToUE(Eigen::Vector3d(P.x(), P.y(), C.z()))) / 100.0);
        }
    for (const FTank& T : Tanks) {
        if (T.bPressure) continue;
        const Eigen::Vector3d B = ToCore(T.Base);
        const double R = 0.5 * T.DiameterM + 0.1;
        for (int32 J = 0; J < kSpillCells; ++J)
            for (int32 I = 0; I < kSpillCells; ++I)
                if ((S.Grid->cellCentre(I, J) - Flat(B)).norm() <= R) S.Grid->setGround(I, J, B.z() + T.HeightM);
    }
    CloudSettings CS;
    CS.windSpeed = WindSpeed;
    const Eigen::Vector3d W = WindCore();
    if (WindSpeed > 0) CS.windDir = Eigen::Vector2d(W.x(), W.y()).normalized();
    CS.groundZ = GroundZ(Near) / 100.0;
    CS.terrain = Terrain::Urban;
    S.Cloud = MakeUnique<VapourCloud>(Product, CS);
    return S;
}

int32 ADestructFuel::AddStorageTank(ProductId Product, const FVector& Base, double DiameterM, double HeightM, double Fill) {
    FTank T;
    T.Product = Product;
    T.Base = Base;
    T.DiameterM = DiameterM;
    T.HeightM = HeightM;
    T.ShellM = kStorageShell;
    T.Store.shape = TankShape::VerticalCylinder;
    T.Store.diameter = DiameterM;
    T.Store.height = HeightM;
    T.Store.liquid = compartmentCapacity(T.Store) * FMath::Clamp(Fill, 0.0, 1.0);
    T.Instance = TankMesh->AddInstance(
        FTransform(FRotator::ZeroRotator, Base + FVector(0, 0, 50.0 * HeightM), FVector(DiameterM, DiameterM, HeightM)), true);
    SetLook(TankMesh, T.Instance, FLinearColor(0.78f, 0.78f, 0.75f), 0.3f, 0.5f, true);
    const int32 I = Tanks.Add(MoveTemp(T));
    // Spill grids that already exist see it as a wall.
    const Eigen::Vector3d B = ToCore(Base);
    for (FSpill& S : Spills)
        for (int32 J = 0; J < S.Grid->ny(); ++J)
            for (int32 K = 0; K < S.Grid->nx(); ++K)
                if ((S.Grid->cellCentre(K, J) - Flat(B)).norm() <= 0.5 * DiameterM + 0.1)
                    S.Grid->setGround(K, J, B.z() + HeightM);
    UE_LOG(LogDestructFuel, Log, TEXT("DcFuel: tank %d: %s storage tank %.1f m across, %.1f m high, %.0f m3 in it"), I,
           ANSI_TO_TCHAR(productName(Product)), DiameterM, HeightM, Tanks[I].Store.liquid);
    return I;
}

int32 ADestructFuel::AddPressureTank(ProductId Product, const FVector& Centre, double LengthM, double DiameterM, double Fill,
                                     double YawDeg) {
    FTank T;
    T.bPressure = true;
    T.Product = Product;
    T.Base = Centre;
    T.YawDeg = YawDeg;
    T.DiameterM = DiameterM;
    T.LengthM = LengthM;
    PressureTankSpec Spec;
    Spec.product = Product;
    Spec.radius = 0.5 * DiameterM;
    Spec.length = LengthM;
    Spec.fill = Fill;
    T.Gas = MakeUnique<PressureTank>(Spec);
    T.ShellM = T.Gas->wall();
    // The engine's cylinder stands along z: lay it along the tank's axis.
    T.Instance = TankMesh->AddInstance(
        FTransform(FRotator(90.0, YawDeg, 0.0), Centre, FVector(DiameterM, DiameterM, LengthM + DiameterM / 3.0)), true);
    SetLook(TankMesh, T.Instance, FLinearColor(0.85f, 0.85f, 0.83f), 0.3f, 0.45f, true);
    const int32 I = Tanks.Add(MoveTemp(T));
    const PressureTank& G = *Tanks[I].Gas;
    UE_LOG(LogDestructFuel, Log,
           TEXT("DcFuel: tank %d: %s pressure tank %.1f m long, %.2f m across, %.0f kg at %.1f bar g; wall %.1f mm, relief "
                "%.1f bar g, %.0f cm2"),
           I, ANSI_TO_TCHAR(productName(Product)), LengthM, DiameterM, G.mass(), G.gaugePressure() / 1e5, G.wall() * 1e3,
           G.reliefSet() / 1e5, G.reliefArea() * 1e4);
    return I;
}

int32 ADestructFuel::TankFromHit(const FHitResult& Hit) const {
    if (Hit.GetComponent() != TankMesh) return INDEX_NONE;
    for (int32 I = 0; I < Tanks.Num(); ++I)
        if (Tanks[I].Instance == Hit.Item && !Tanks[I].bGone) return I;
    return INDEX_NONE;
}

FVector ADestructFuel::TankShellPoint(int32 I, double HeightM, const FVector& From) const {
    if (!Tanks.IsValidIndex(I)) return FVector::ZeroVector;
    const FTank& T = Tanks[I];
    const double R = 0.5 * T.DiameterM;
    if (!T.bPressure) {
        FVector D = From - T.Base;
        D.Z = 0;
        D = D.GetSafeNormal(1e-6, FVector::ForwardVector);
        return T.Base + D * R * 100.0 + FVector(0, 0, HeightM * 100.0);
    }
    const FVector Axis = FRotator(0, T.YawDeg, 0).Vector();
    FVector Off = From - T.Base;
    const double Along = FMath::Clamp(FVector::DotProduct(Off, Axis), -50.0 * T.LengthM, 50.0 * T.LengthM);
    Off -= Axis * FVector::DotProduct(Off, Axis);
    Off.Z = 0;
    const FVector Side = Off.GetSafeNormal(1e-6, FVector::CrossProduct(FVector::UpVector, Axis));
    const double Z = FMath::Clamp(HeightM, 0.0, 2.0 * R) - R;
    return T.Base + Axis * Along + Side * FMath::Sqrt(FMath::Max(0.0, R * R - Z * Z)) * 100.0 + FVector(0, 0, Z * 100.0);
}

FString ADestructFuel::WorkTank(int32 I, EDestructTool Tool, float Dt, const FVector& At, const FVector& Normal) {
    if (!Tanks.IsValidIndex(I) || Tanks[I].bGone) return TEXT("nothing in reach");
    FTank& T = Tanks[I];
    // The width of what each tool takes out of a plate: a 125 mm disc's 3 mm kerf, the torch's 4 mm, and the hole a
    // burning lance melts, about 4 cm.
    double Kerf = 0;
    switch (Tool) {
        case EDestructTool::AngleGrinder: Kerf = 0.003; break;
        case EDestructTool::OxyTorch: Kerf = 0.004; break;
        case EDestructTool::ThermalLance: Kerf = 0.04; break;
        default: return TEXT("makes no impression on the tank's steel");
    }
    const double Rate = DestructToolSpec(Tool).CutRate[static_cast<int>(EDestructMaterial::Steel)];  // m^2/s of section
    T.KerfM += Rate * Dt / T.ShellM;
    if (Tool != EDestructTool::AngleGrinder) T.FlameAtHole = 0.25;  // the flame plays on the hole
    if (T.KerfM < Kerf) return FString::Printf(TEXT("cutting into the tank's %.0f mm shell"), T.ShellM * 1e3);
    const double Area = FMath::Max(Kerf * T.KerfM, 0.25 * PI * Kerf * Kerf);
    if (T.Hole == INDEX_NONE) {
        T.HoleAt = At;
        T.HoleNormal = Normal;
        if (T.bPressure) {
            const double Bottom = T.Base.Z - 50.0 * T.DiameterM;
            T.Hole = T.Gas->addHole(Area, (At.Z - Bottom) / (100.0 * T.DiameterM));
        } else {
            TankHole H;
            H.height = FMath::Max(0.0, (At.Z - T.Base.Z) / 100.0);
            H.area = Area;
            H.cd = kSharpOrifice;
            H.px = At.X, H.py = At.Y, H.pz = At.Z;
            H.nx = Normal.X, H.ny = Normal.Y, H.nz = Normal.Z;
            T.Store.holes.push_back(H);
            T.Hole = static_cast<int32>(T.Store.holes.size()) - 1;
        }
        UE_LOG(LogDestructFuel, Log, TEXT("DcFuel: tank %d holed by the %s, %.2f m up its side"), I,
               DestructToolSpec(Tool).Name, T.bPressure ? (At.Z - T.Base.Z) / 100.0 + 0.5 * T.DiameterM
                                                         : (At.Z - T.Base.Z) / 100.0);
    } else if (T.bPressure) {
        T.Gas->setHoleArea(T.Hole, Area);
    } else {
        T.Store.holes[T.Hole].area = Area;
    }
    if (T.bPressure)
        return FString::Printf(TEXT("holed the tank: %.0f cm2, %.1f bar g inside"), Area * 1e4, T.Gas->gaugePressure() / 1e5);
    const Product& P = product(T.Product);
    const double Flow = holeFlow(T.Store, T.Store.holes[T.Hole], liquidLevel(T.Store, T.Store.liquid), P.density);
    return FString::Printf(TEXT("holed the tank: %.0f cm2, %.1f L/s pouring out"), Area * 1e4, Flow * 1e3);
}

void ADestructFuel::Ignite(const FVector& At, double RadiusM, double Dt) {
    const Eigen::Vector3d P = ToCore(At);
    for (int32 K = 0; K < Spills.Num(); ++K) {
        Spills[K].Grid->ignite(Flat(P), RadiusM, true, Dt);
        if (Spills[K].Cloud->mass() > 0 && Spills[K].Cloud->flammableAt(P)) BurnCloud(Spills[K], At, RadiusM);
    }
}

void ADestructFuel::Pour(ProductId Product, const FVector& At, double VolumeM3) {
    FSpill& S = SpillFor(Product, At);
    S.Grid->addVolume(Flat(ToCore(At)), VolumeM3);
    UE_LOG(LogDestructFuel, Log, TEXT("DcFuel: %.2f m3 of %s poured at (%.0f %.0f)"), VolumeM3,
           ANSI_TO_TCHAR(productName(Product)), At.X / 100.0, At.Y / 100.0);
}

void ADestructFuel::Watch(ADestructBuilding* Building, int32 Member) {
    Watched = TPair<TWeakObjectPtr<ADestructBuilding>, int32>(Building, Member);
    FHeated& H = Heated.FindOrAdd(TPair<ADestructBuilding*, int32>(Building, Member));
    H.Building = Building;
    H.Member = Member;
}

HeatExposure ADestructFuel::SurfaceExposure(const FVector& At, const FVector& Normal) const {
    HeatExposure E = Fires.Num() ? surfaceExposure(Fires.GetData(), Fires.Num(), ToCore(At), DirToCore(Normal))
                                 : HeatExposure();
    for (const FFireballView& F : FireballList)
        E.irradiance += fireballIrradiance(F.DiameterM, F.EmissivePowerWm2, ToCore(F.Centre()), ToCore(At),
                                           DirToCore(Normal));
    return E;
}

void ADestructFuel::StepTanks(double Dt) {
    for (int32 I = 0; I < Tanks.Num(); ++I) {
        FTank& T = Tanks[I];
        if (T.bGone) continue;
        const Product& P = product(T.Product);
        if (!T.bPressure) {
            if (T.Store.holes.empty() || T.Store.liquid <= 0) {
                T.FlameAtHole = 0;
                continue;
            }
            const double Level = liquidLevel(T.Store, T.Store.liquid);
            std::vector<double> Out;
            drainCompartment(T.Store, P.density, Dt, &Out);
            FVector Land = T.HoleAt;
            for (std::size_t K = 0; K < Out.size(); ++K) {
                if (Out[K] <= 0) continue;
                const TankHole& H = T.Store.holes[K];
                const double V = jetSpeed(FMath::Max(Level - H.height, 0.0), T.Store.gaugePressure, P.density);
                const FVector Dir = FVector(H.nx, H.ny, 0.0).GetSafeNormal(1e-6, FVector::ForwardVector);
                Land = FVector(H.px, H.py, T.Base.Z) + Dir * (jetReach(V, H.height) * 100.0 + 25.0);
                SpillFor(T.Product, T.Base).Grid->addVolume(Flat(ToCore(Land)), Out[K]);
            }
            if (T.FlameAtHole > 0) {
                // A torch's or lance's flame at the hole lights what pours out of it, where it lands.
                Ignite(T.HoleAt, 0.3, Dt);
                Ignite(Land, 0.5, Dt);
                T.FlameAtHole -= Dt;
            }
            continue;
        }
        // A pressurised tank: the fires' heat on its wetted wall (bottom and sides) and the wall over the liquid (top).
        const double R = 0.5 * T.DiameterM;
        const FVector Up = FVector::UpVector, Axis = FRotator(0, T.YawDeg, 0).Vector();
        const FVector Side = FVector::CrossProduct(Up, Axis);
        auto At = [&](const FVector& N) { return T.Base + N * (R * 100.0 + 5.0); };
        const HeatExposure Bottom = SurfaceExposure(At(-Up), -Up), Top = SurfaceExposure(At(Up), Up);
        const HeatExposure S1 = SurfaceExposure(At(Side), Side), S2 = SurfaceExposure(At(-Side), -Side);
        auto Mean = [](const HeatExposure& A, const HeatExposure& B, const HeatExposure& C) {
            HeatExposure E;
            E.irradiance = (A.irradiance + B.irradiance + C.irradiance) / 3.0;
            E.gasTempC = (A.gasTempC + B.gasTempC + C.gasTempC) / 3.0;
            E.hc = (A.hc + B.hc + C.hc) / 3.0;
            return E;
        };
        PressureTank& G = *T.Gas;
        G.step(Dt, Mean(Bottom, S1, S2), Mean(Top, S1, S2));
        if (!T.bReliefLogged && G.reliefOpen()) {
            T.bReliefLogged = true;
            UE_LOG(LogDestructFuel, Log, TEXT("DcFuel: tank %d: relief valve open at %.1f bar g, %.0f C, after %.0f s"), I,
                   G.gaugePressure() / 1e5, G.temperature() - kT0, G.time());
        }
        double LiquidKg = 0, VapourKg = 0;
        G.takeReleased(LiquidKg, VapourKg);
        if (LiquidKg + VapourKg > 0) {
            // Liquid flashes as it leaves and about as much again goes up as spray: twice the flash fraction airborne
            // (the CCPS rule of thumb for rain-out); the rest falls and boils on the ground.
            const double Airborne = FMath::Min(1.0, 2.0 * flashFraction(P, G.temperature()));
            const double Up2 = VapourKg + LiquidKg * Airborne, Rain = LiquidKg * (1.0 - Airborne);
            const FVector From = T.Hole != INDEX_NONE && !G.reliefOpen() ? T.HoleAt : At(Up);
            bool bLit = T.FlameAtHole > 0;
            for (const PoolFire& F : Fires) bLit |= insideFlame(F, ToCore(From)) || insideFlame(F, ToCore(T.Base));
            if (bLit) {
                // It burns as it leaves: a jet fire at the valve or the hole (its radiation isn't modelled yet).
                if (!T.bJetLogged)
                    UE_LOG(LogDestructFuel, Log, TEXT("DcFuel: tank %d: what it vents burns as a jet fire (%.1f kg/s)"), I,
                           (LiquidKg + VapourKg) / Dt);
                T.bJetLogged = true;
            } else {
                T.PendingKg += Up2;
                T.PendingAt = From;
            }
            if (Rain > 0) SpillFor(T.Product, T.Base).Grid->addVolume(Flat(ToCore(From)), Rain / P.density);
        }
        T.PendingTimer += Dt;
        if (T.PendingTimer >= 1.0) {
            if (T.PendingKg > 0) {
                // A jet dilutes fast: the puff starts at the upper flammable limit.
                FSpill& S = SpillFor(T.Product, T.Base);
                const double Ufl = massConcentration(P, P.ufl);
                S.Cloud->release(ToCore(T.PendingAt), T.PendingKg, FMath::Pow(3.0 * T.PendingKg / (4.0 * PI * Ufl), 1.0 / 3.0));
            }
            T.PendingKg = T.PendingTimer = 0;
        }
        if (T.FlameAtHole > 0) T.FlameAtHole -= Dt;
        if (G.ruptured()) Rupture(T);
    }
}

void ADestructFuel::Rupture(FTank& T) {
    const PressureTank& G = *T.Gas;
    const BleveOutcome O = G.outcome();
    T.bGone = true;
    TankMesh->UpdateInstanceTransform(T.Instance, FTransform(FRotator::ZeroRotator, T.Base, FVector(1e-3)), true, true);
    const int32 I = static_cast<int32>(&T - Tanks.GetData());
    UE_LOG(LogDestructFuel, Log,
           TEXT("DcFuel: BLEVE of tank %d after %.0f s: %.0f kg of %s at %.1f bar g and %.0f C (crown %.0f C, %.0f %% "
                "flashes): fireball %.0f m across for %.1f s at %.0f kW/m2, blast %.0f kg TNT, %d fragments of %.0f kg at up "
                "to %.0f m/s"),
           I, G.time(), O.mass, ANSI_TO_TCHAR(productName(T.Product)), G.gaugePressure() / 1e5, G.temperature() - kT0,
           G.crownC(), 100.0 * O.flashFraction, O.fireballDiameter, O.fireballDuration, O.fireballEmissivePower / 1e3,
           O.tntEquivalent, O.fragments, O.fragmentMass, O.fragmentSpeed);
    FFireballView F;
    F.Ground = FVector(T.Base.X, T.Base.Y, GroundZ(T.Base));
    F.DiameterM = O.fireballDiameter;
    F.DurationS = O.fireballDuration;
    F.EmissivePowerWm2 = O.fireballEmissivePower;
    FireballList.Add(F);
    if (ADestructEffects* FX = ADestructEffects::Get(GetWorld()))
        FX->Glow(F.Centre(), float(50.0 * F.DiameterM), FLinearColor(1.0f, 0.5f, 0.12f), 2e4f, float(F.DurationS));
    Explode(T.Base, O.tntEquivalent, TEXT("BLEVE"));
    // The fireball lights every spill and cloud it reaches.
    Ignite(F.Ground + FVector(0, 0, 50.0), 0.5 * O.fireballDiameter);
}

void ADestructFuel::Explode(const FVector& At, double KgTnt, const TCHAR* What) {
    if (KgTnt <= 0) return;
    UWorld* W = GetWorld();
    int32 Pushed = 0;
    if (ADestructDebris* D = ADestructDebris::Get(W)) Pushed = D->ApplyBlast(At, KgTnt);
    double Given = 0;
    for (TActorIterator<ADestructBuilding> It(W); It; ++It) Given += It->ApplyBlast(At, KgTnt);
    if (ADestructCharacter* P = Cast<ADestructCharacter>(UGameplayStatics::GetPlayerPawn(W, 0))) P->TakeBlast(At, KgTnt);
    if (ADestructEffects* FX = ADestructEffects::Get(W)) FX->Explosion(At, FVector::UpVector, KgTnt, FLinearColor(0.3f, 0.28f, 0.25f));
    UE_LOG(LogDestructFuel, Log,
           TEXT("DcFuel: %s blast of %.1f kg TNT at (%.0f %.0f %.0f): %d debris pieces pushed, %.0f N s on the buildings"),
           What, KgTnt, At.X, At.Y, At.Z, Pushed, Given);
}

void ADestructFuel::BurnCloud(FSpill& S, const FVector& At, double RadiusM) {
    // The buildings' frames are congested space: medium congestion (an estimate; docs/fuel.md).
    TArray<CongestedVolume> Vols;
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) {
        FVector O, E;
        It->GetActorBounds(false, O, E);
        CongestedVolume V;
        const Eigen::Vector3d A = ToCore(O - E), B = ToCore(O + E);
        V.lo = A.cwiseMin(B);
        V.hi = A.cwiseMax(B);
        V.level = Congestion::Medium;
        Vols.Add(V);
    }
    const VapourCloud::FlashFire F = S.Cloud->ignite(ToCore(At), RadiusM, Vols.GetData(), Vols.Num());
    if (!F.ignited || F.burntMass < 0.05) return;  // a whiff, gone in the flame that lit it
    UE_LOG(LogDestructFuel, Log, TEXT("DcFuel: flash fire through the %s cloud: %.1f kg burnt in %.1f s across %d cells"),
           ANSI_TO_TCHAR(productName(S.Product)), F.burntMass, F.duration, int32(F.cells.size()));
    FFlashFireView V;
    V.CellM = F.cell;
    V.DurationS = F.duration;
    for (std::size_t K = 0; K < F.cells.size(); ++K) {
        V.Cells.Add(ToUE(F.cells[K]));
        V.Arrival.Add(F.arrival[K]);
    }
    FlashList.Add(MoveTemp(V));
    // The flash lights the pools it passes over.
    const FFlashFireView& Last = FlashList.Last();
    for (int32 K = 0; K < Last.Cells.Num(); K += 7)
        for (FSpill& Other : Spills) Other.Grid->ignite(Flat(ToCore(Last.Cells[K])), F.cell, true);
    for (const VapourCloud::Explosion& E : F.explosions) {
        UE_LOG(LogDestructFuel, Log, TEXT("DcFuel: vapour-cloud explosion: %.1f kg of fuel in congested space, %.1f kg TNT"),
               E.fuelMass, E.tntEquivalent);
        Explode(ToUE(E.centre), E.tntEquivalent, TEXT("vapour-cloud explosion"));
    }
}

void ADestructFuel::StepFires(double Dt) {
    Fires.Reset();
    FireProducts.Reset();
    for (FSpill& S : Spills) {
        const Product& P = product(S.Product);
        for (const SpillGrid::Fire& F : S.Grid->fires()) {
            Fires.Add(makePoolFire(P, Eigen::Vector3d(F.centre.x(), F.centre.y(), F.groundZ), F.diameter, WindCore()));
            FireProducts.Add(S.Product);
        }
        const bool bBurning = S.Grid->burningArea() > 0;
        if (bBurning && !S.bWasBurning)
            UE_LOG(LogDestructFuel, Log, TEXT("DcFuel: the %s spill is alight: %.1f m2 burning of %.1f m2 wet"),
                   ANSI_TO_TCHAR(productName(S.Product)), S.Grid->burningArea(), S.Grid->wetArea());
        S.bWasBurning = bBurning;
    }
    // Pool fires light vapour clouds that reach them.
    for (int32 K = 0; K < Spills.Num(); ++K) {
        if (Spills[K].Cloud->mass() <= 0) continue;
        bool bLit = false;
        for (int32 F = 0; F < Fires.Num() && !bLit; ++F) {
            const PoolFire& Fi = Fires[F];
            for (int32 A = 0; A < 8 && !bLit; ++A) {
                const double Ang = A * PI / 4.0, R = 0.5 * Fi.diameter + 0.3;
                const Eigen::Vector3d P = Fi.base + Eigen::Vector3d(R * std::cos(Ang), R * std::sin(Ang), 0.3);
                if (Spills[K].Cloud->flammableAt(P)) {
                    BurnCloud(Spills[K], ToUE(P), 0.5);
                    bLit = true;
                }
            }
        }
    }
    for (int32 K = FireballList.Num() - 1; K >= 0; --K) {
        FireballList[K].AgeS += Dt;
        if (FireballList[K].AgeS > FireballList[K].DurationS) FireballList.RemoveAt(K);
    }
    for (int32 K = FlashList.Num() - 1; K >= 0; --K) {
        FlashList[K].AgeS += Dt;
        if (FlashList[K].AgeS > FlashList[K].DurationS + 2.0) FlashList.RemoveAt(K);
    }
}

void ADestructFuel::HeatMembers(double Dt) {
    const bool bHot = Fires.Num() > 0 || FireballList.Num() > 0;
    if (bHot) {
        TArray<TPair<int32, double>> Near;
        for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) {
            ADestructBuilding* B = *It;
            auto Gather = [&](const FVector& At, double Reach) {
                Near.Reset();
                B->MembersNear(At, Reach, Near);
                for (const TPair<int32, double>& N : Near) {
                    if (B->IsMemberGone(N.Key) || B->MemberMaterial(N.Key) != EDestructMaterial::Steel) continue;
                    FHeated& H = Heated.FindOrAdd(TPair<ADestructBuilding*, int32>(B, N.Key));
                    H.Building = B;
                    H.Member = N.Key;
                }
            };
            for (const PoolFire& F : Fires) Gather(ToUE(F.base), 2.0 * FMath::Max(F.diameter, F.flameLength) + 5.0);
            for (const FFireballView& F : FireballList) Gather(F.Centre(), 1.5 * F.DiameterM);
        }
    }
    TSet<UDestructFire*> Stepped;
    for (auto It = Heated.CreateIterator(); It; ++It) {
        FHeated& H = It.Value();
        ADestructBuilding* B = H.Building.Get();
        if (!B || B->IsMemberGone(H.Member)) {
            It.RemoveCurrent();
            continue;
        }
        FVector A, C, Y;
        if (!B->MemberEnds(H.Member, A, C, Y)) continue;
        const double Depth = B->MemberDepth(H.Member), Width = B->MemberWidth(H.Member);
        const Eigen::Vector3d EA = ToCore(A), EC = ToCore(C), EY = DirToCore(Y);
        HeatExposure E =
            Fires.Num() ? memberExposure(Fires.GetData(), Fires.Num(), EA, EC, EY, Depth, Width) : HeatExposure();
        const Eigen::Vector3d Mid = 0.5 * (EA + EC), Axis = (EC - EA).normalized();
        for (const FFireballView& F : FireballList) {
            const Eigen::Vector3d S = (ToCore(F.Centre()) - Mid).normalized();
            E.irradiance += SeenShare(S, Axis, EY, Depth, Width) *
                            fireballIrradiance(F.DiameterM, F.EmissivePowerWm2, ToCore(F.Centre()), Mid, S);
        }
        H.Last = E;
        // The fire stream's member heating takes the exposure (DestructFire.h, docs/fire.md): steel by EN 1993-1-2
        // (its fire protection too), concrete, brick and timber through their faces, and the member weakens in the frame.
        if (UDestructFire* Fi = UDestructFire::For(B)) {
            Fi->AddExposure(H.Member, E.irradiance, E.gasTempC + 273.15, E.hc);
            Stepped.Add(Fi);
        }
    }
    if (bJumping)
        for (UDestructFire* Fi : Stepped) Fi->StepWith(Dt);  // fuelstep: the buildings' fires keep up
    for (auto It = Heated.CreateIterator(); It; ++It) {
        FHeated& H = It.Value();
        ADestructBuilding* B = H.Building.Get();
        const UDestructFire* Fi = UDestructFire::Find(B);
        H.TempC = Fi ? Fi->MemberTemperatureC(H.Member) : 20.0;
        if (!bHot && H.TempC < 25.0 && !(Watched.Key.Get() == B && Watched.Value == H.Member)) It.RemoveCurrent();
    }
}

void ADestructFuel::StepWorld(double Dt) {
    Time += Dt;
    StepTanks(Dt);
    for (FSpill& S : Spills) {
        S.Grid->step(Dt);
        Eigen::Vector2d C;
        const double Kg = S.Grid->takeVapour(C);
        // While a spill burns, what evaporates from its wet edge burns at the flame that spreads over it (above their
        // flash points flames cross pools at metres a second); only unlit spills feed a cloud.
        if (Kg > 0 && S.Grid->burningArea() <= 0) {
            S.PendingAt = (S.PendingAt * S.PendingKg + C * Kg) / (S.PendingKg + Kg);
            S.PendingKg += Kg;
        }
        S.PendingTimer += Dt;
        if (S.PendingTimer >= 1.0) {
            if (S.PendingKg > 0) {
                const Product& P = S.Grid->product();
                const double Ufl = massConcentration(P, P.ufl);
                S.Cloud->release(Eigen::Vector3d(S.PendingAt.x(), S.PendingAt.y(), S.Cloud->settings().groundZ),
                                 S.PendingKg, FMath::Pow(3.0 * S.PendingKg / (4.0 * PI * Ufl), 1.0 / 3.0));
            }
            S.PendingKg = S.PendingTimer = 0;
        }
        S.Cloud->step(Dt);
    }
    StepFires(Dt);
    HeatTimer += Dt;
    if (HeatTimer >= kHeatStep) {
        HeatMembers(HeatTimer);
        HeatTimer = 0;
    }
    LogTimer += Dt;
    if (LogTimer >= 5.0) {
        LogTimer = 0;
        int32 Big = INDEX_NONE;
        for (int32 K = 0; K < Fires.Num(); ++K)
            if (Big == INDEX_NONE || Fires[K].hrr > Fires[Big].hrr) Big = K;
        if (Big != INDEX_NONE) {
            const PoolFire& F = Fires[Big];
            UE_LOG(LogDestructFuel, Log,
                   TEXT("DcFuel: pool fire of %s, %.1f m across: %.3f kg/m2s, %.1f MW, flame %.1f m tilted %.0f deg, %.0f kW/m2"),
                   ANSI_TO_TCHAR(productName(FireProducts[Big])), F.diameter, F.burnRate, F.hrr / 1e6, F.flameLength,
                   FMath::RadiansToDegrees(F.tilt), F.emissivePower / 1e3);
        }
        const FHeated* Hot = nullptr;
        for (const auto& [K, H] : Heated)
            if (!Hot || H.TempC > Hot->TempC) Hot = &H;
        if (Hot && Hot->TempC > 25.0 && Hot->Building.IsValid())
            UE_LOG(LogDestructFuel, Log,
                   TEXT("DcFuel: hottest steel member: %s member %d at %.0f C (gas %.0f C, %.1f kW/m2 incident, hc %.0f)"),
                   *Hot->Building->GetName(), Hot->Member, Hot->TempC, Hot->Last.gasTempC, Hot->Last.irradiance / 1e3,
                   Hot->Last.hc);
    }
}

void ADestructFuel::Advance(double Seconds) {
    const int32 N = FMath::Max(1, FMath::CeilToInt(Seconds / kStep));
    bJumping = true;
    for (int32 K = 0; K < N; ++K) StepWorld(Seconds / N);
    bJumping = false;
    DrawSpills();
}

void ADestructFuel::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    const int32 N = FMath::Max(1, FMath::CeilToInt(DeltaSeconds / kStep));
    for (int32 K = 0; K < N; ++K) StepWorld(DeltaSeconds / N);
    DrawFlames(DeltaSeconds);
    DrawTimer += DeltaSeconds;
    if (DrawTimer >= 0.2f) {
        DrawTimer = 0;
        DrawSpills();
    }
}

void ADestructFuel::DrawSpills() {
    TArray<FTransform> Xf;
    TArray<bool> Lit;
    for (const FSpill& S : Spills) {
        const SpillGrid& G = *S.Grid;
        const double Cell = G.cell();
        for (int32 J = 0; J < G.ny(); ++J)
            for (int32 I = 0; I < G.nx(); ++I) {
                const double D = G.depth(I, J);
                if (D < 5e-4) continue;
                const Eigen::Vector2d C = G.cellCentre(I, J);
                const double Z = G.ground(I, J) + 0.5 * FMath::Max(D, 0.002);
                Xf.Add(FTransform(FQuat::Identity, ToUE(Eigen::Vector3d(C.x(), C.y(), Z)), FVector(Cell, Cell, FMath::Max(D, 0.002))));
                Lit.Add(G.burning(I, J));
            }
    }
    const int32 N = Xf.Num(), Have = SpillMesh->GetInstanceCount();
    if (N == 0) {
        if (Have > 0) SpillMesh->ClearInstances();
        return;
    }
    if (Have < N) {
        TArray<FTransform> More;
        More.Init(FTransform::Identity, N - Have);
        SpillMesh->AddInstances(More, false, true, false);
    } else if (Have > N) {
        TArray<int32> Gone;
        for (int32 I = N; I < Have; ++I) Gone.Add(I);
        SpillMesh->RemoveInstances(Gone);
    }
    for (int32 I = 0; I < N; ++I)
        SetLook(SpillMesh, I, Lit[I] ? FLinearColor(0.06f, 0.04f, 0.03f) : FLinearColor(0.16f, 0.13f, 0.07f), 0.0f, 0.05f,
                false);
    SpillMesh->BatchUpdateInstancesTransforms(0, Xf, true, true, true);
}

void ADestructFuel::DrawFlames(float Dt) {
    // Stand-in flames until the effects stream draws them (docs/fuel.md): glows through each pool fire's tilted cylinder.
    ADestructEffects* FX = Fires.Num() ? ADestructEffects::Get(GetWorld()) : nullptr;
    if (!FX) return;
    auto Rand = [this]() {
        FlameRand = FMath::Frac(FlameRand * 997.0f + 0.1234f);
        return FlameRand;
    };
    for (const PoolFire& F : Fires) {
        const int32 Count = FMath::Clamp(FMath::CeilToInt(40.0f * Dt * float(F.diameter)), 1, 40);
        const Eigen::Vector3d Lean = Eigen::Vector3d(F.tiltDir.x() * std::sin(F.tilt), F.tiltDir.y() * std::sin(F.tilt),
                                                     std::cos(F.tilt));
        for (int32 K = 0; K < Count; ++K) {
            const double Along = Rand() * F.flameLength, Ang = 2.0 * PI * Rand(), R = 0.5 * F.diameter * FMath::Sqrt(Rand());
            const double Shrink = 1.0 - 0.8 * Along / FMath::Max(F.flameLength, 1e-3);
            const Eigen::Vector3d P =
                F.base + Lean * Along + Eigen::Vector3d(std::cos(Ang), std::sin(Ang), 0.0) * R * Shrink;
            FX->Glow(ToUE(P), float(25.0 * F.diameter * Shrink + 30.0), FLinearColor(1.0f, 0.42f, 0.08f), 6e3f, 0.5f);
        }
    }
}

FString ADestructFuel::Describe() const {
    FString Out = FString::Printf(TEXT("fuel at %.0f s:"), Time);
    for (int32 I = 0; I < Tanks.Num(); ++I) {
        const FTank& T = Tanks[I];
        if (T.bGone) {
            Out += FString::Printf(TEXT(" tank %d gone;"), I);
        } else if (T.bPressure) {
            const PressureTank& G = *T.Gas;
            Out += FString::Printf(TEXT(" tank %d %.0f kg at %.1f bar g, %.0f C, crown %.0f C, relief %s (%.0f kg vented);"), I,
                                   G.mass(), G.gaugePressure() / 1e5, G.temperature() - kT0, G.crownC(),
                                   G.reliefOpen() ? TEXT("open") : TEXT("shut"), G.relievedMass());
        } else {
            Out += FString::Printf(TEXT(" tank %d %.1f m3 left, %d holes;"), I, T.Store.liquid, int32(T.Store.holes.size()));
        }
    }
    for (const FSpill& S : Spills) {
        const SpillGrid& G = *S.Grid;
        Out += FString::Printf(TEXT(" %s spill %.2f m3 on %.0f m2, %.0f m2 burning, %.0f kg burnt, %.1f kg evaporated, cloud "
                                    "%.1f kg (%.1f kg flammable);"),
                               ANSI_TO_TCHAR(productName(S.Product)), G.volume(), G.wetArea(), G.burningArea(), G.burntMass(),
                               G.evaporatedMass(), S.Cloud->mass(), S.Cloud->flammableMass());
    }
    Out += FString::Printf(TEXT(" %d pool fires"), Fires.Num());
    if (ADestructBuilding* B = Watched.Key.Get()) {
        const FHeated* H = Heated.Find(TPair<ADestructBuilding*, int32>(B, Watched.Value));
        Out += FString::Printf(TEXT("; watched steel member %d at %.0f C"), Watched.Value, H ? H->TempC : 20.0);
        if (H)
            Out += FString::Printf(TEXT(" (gas %.0f C, %.1f kW/m2 incident, hc %.0f)"), H->Last.gasTempC,
                                   H->Last.irradiance / 1e3, H->Last.hc);
    }
    return Out;
}

TArray<ADestructFuel::FPoolFireView> ADestructFuel::PoolFires() const {
    TArray<FPoolFireView> Out;
    for (const FSpill& S : Spills) {
        const Product& P = product(S.Product);
        for (const SpillGrid::Fire& F : S.Grid->fires()) {
            const PoolFire Pf = makePoolFire(P, Eigen::Vector3d(F.centre.x(), F.centre.y(), F.groundZ), F.diameter, WindCore());
            FPoolFireView V;
            V.Base = ToUE(Pf.base);
            const FVector A = ToUE(Eigen::Vector3d(F.lo.x(), F.lo.y(), F.groundZ)), B = ToUE(Eigen::Vector3d(F.hi.x(), F.hi.y(), F.groundZ));
            V.Lo = FVector2D(FMath::Min(A.X, B.X), FMath::Min(A.Y, B.Y));
            V.Hi = FVector2D(FMath::Max(A.X, B.X), FMath::Max(A.Y, B.Y));
            V.AreaM2 = F.area;
            V.DiameterM = Pf.diameter;
            V.FlameLengthM = Pf.flameLength;
            V.TiltRad = Pf.tilt;
            V.TiltDir = dc::ue::DirToUE(Pf.tiltDir);
            V.EmissivePowerWm2 = Pf.emissivePower;
            V.HrrW = Pf.hrr;
            V.SootYield = P.sootYield;
            Out.Add(V);
        }
    }
    return Out;
}
