// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructCity.h"
#include "DestructCityMesh.h"
#include "DestructBuilding.h"
#include "DestructCharacter.h"
#include "DestructDebris.h"
#include "DestructFacade.h"
#include "DestructFront.h"

#include "Map/MapFile.h"
#include "Structure/ArchetypeDesigner.h"

#include "Async/Async.h"
#include "Async/ParallelFor.h"
#include "Components/CapsuleComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "ConstrainedDelaunay2.h"
#include "Dom/JsonObject.h"
#include "Engine/CollisionProfile.h"
#include "Engine/DirectionalLight.h"
#include "Engine/ExponentialHeightFog.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/SkyLight.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Character.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerStart.h"
#include "HAL/FileManager.h"
#include "Hash/CityHash.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Kismet/GameplayStatics.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "PhysicsEngine/BodySetup.h"
#include "Misc/CommandLine.h"
#include "Misc/Paths.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/ConstructorHelpers.h"

#include <cmath>

DEFINE_LOG_CATEGORY_STATIC(LogDestructCity, Log, All);

using namespace dc::map;

namespace {

TAutoConsoleVariable<int32> CVarFlipWinding(
    TEXT("dc.City.FlipWinding"), 0,
    TEXT("Reverse the city meshes' triangle winding when they are built (0 or 1; for checking which side faces out)."));

constexpr double kTile = 250.0;  // m: one mesh component a tile, for culling and, later, streaming

// Breakable buildings (docs/maps.md).
TAutoConsoleVariable<int32> CVarBreakable(
    TEXT("dc.City.Breakable"), 1,
    TEXT("Swap breakable buildings (archetype structures) in for the city's massing near the player (0 off)."));
TAutoConsoleVariable<float> CVarLiveRadius(
    TEXT("dc.City.LiveRadius"), 60.f, TEXT("m from the player (to a footprint's bounds) within which buildings are made breakable."));
TAutoConsoleVariable<int32> CVarMaxLive(
    TEXT("dc.City.MaxLive"), 8,
    TEXT("Breakable buildings live at once; one a collapse may reach goes live past it, up to twice as many."));
TAutoConsoleVariable<int32> CVarDesignThreads(
    TEXT("dc.City.DesignThreads"), 2, TEXT("Buildings designed at once, each on its own thread."));
TAutoConsoleVariable<int32> CVarFacades(
    TEXT("dc.City.Facades"), 1, TEXT("Facades on the breakable buildings designed from now on (0: bare frames)."));
TAutoConsoleVariable<int32> CVarPatterns(
    TEXT("dc.City.Windows"), 1, TEXT("Windows drawn on the massing's walls (M_CityFront), as the map is built (0: plain walls)."));
constexpr double kAimRange = 400.0;  // m: a building the player aims at within this goes live (tools reach that far)
constexpr double kForget = 5.0;      // s: an untouched building no longer wanted for this long goes back to massing
constexpr double kCell = 25.0;       // m: cells of the building lookup

FVector2D MapOf(const FVector& World) { return FVector2D(World.X / 100.0, -World.Y / 100.0); }
// Triangles (world positions with a normal each, three a triangle) as the debris world's mesh solids want them: each
// facing (b - a) x (c - a) the way its normals do, and vertices within 1 mm made one, so neighbours share edges.
void DebrisMesh(const TArray<FVector>& V, const TArray<FVector>& N, const TArray<int32>& T, TArray<FVector>& OutV,
                TArray<int32>& OutT) {
    TMap<FIntVector, int32> Welded;
    auto Index = [&](int32 K) {
        const FVector& P = V[K];
        const FIntVector Q(FMath::RoundToInt(P.X * 10.0), FMath::RoundToInt(P.Y * 10.0), FMath::RoundToInt(P.Z * 10.0));
        if (const int32* Found = Welded.Find(Q)) return *Found;
        return Welded.Add(Q, OutV.Add(P));
    };
    for (int32 K = 0; K + 2 < T.Num(); K += 3) {
        int32 A = T[K], B = T[K + 1], C = T[K + 2];
        const FVector Cross = FVector::CrossProduct(V[B] - V[A], V[C] - V[A]);
        if (N.IsValidIndex(A) && N.IsValidIndex(B) && N.IsValidIndex(C) && FVector::DotProduct(Cross, N[A] + N[B] + N[C]) < 0)
            Swap(B, C);
        const int32 IA = Index(A), IB = Index(B), IC = Index(C);
        if (IA == IB || IB == IC || IA == IC) continue;  // under a millimetre across
        OutT.Append({IA, IB, IC});
    }
}

// Whether segment AB crosses or lies in triangle PQR (2D).
bool SegmentCrossesTriangle(const FVector2D& A, const FVector2D& B, const FVector2D& P, const FVector2D& Q, const FVector2D& R) {
    auto Side = [](const FVector2D& O, const FVector2D& U, const FVector2D& V) { return FVector2D::CrossProduct(U - O, V - O); };
    auto In = [&](const FVector2D& X) {
        const double S0 = Side(P, Q, X), S1 = Side(Q, R, X), S2 = Side(R, P, X);
        return (S0 >= 0 && S1 >= 0 && S2 >= 0) || (S0 <= 0 && S1 <= 0 && S2 <= 0);
    };
    if (In(A) || In(B)) return true;
    auto Cross = [&](const FVector2D& C, const FVector2D& D) {
        const double D1 = Side(A, B, C), D2 = Side(A, B, D), D3 = Side(C, D, A), D4 = Side(C, D, B);
        return ((D1 > 0) != (D2 > 0)) && ((D3 > 0) != (D4 > 0));
    };
    return Cross(P, Q) || Cross(Q, R) || Cross(R, P);
}

double SegmentDistance(const FVector2D& P, const FVector2D& A, const FVector2D& B) {
    const FVector2D AB = B - A;
    const double L2 = AB.SizeSquared();
    const double T = L2 > 0 ? FMath::Clamp(FVector2D::DotProduct(P - A, AB) / L2, 0.0, 1.0) : 0.0;
    return FVector2D::Distance(P, A + AB * T);
}

// How far triangle PQR comes to segment AB (0 where they touch).
double SegmentTriangleDistance(const FVector2D& A, const FVector2D& B, const FVector2D& P, const FVector2D& Q, const FVector2D& R) {
    if (SegmentCrossesTriangle(A, B, P, Q, R)) return 0.0;
    return FMath::Min(FMath::Min3(SegmentDistance(P, A, B), SegmentDistance(Q, A, B), SegmentDistance(R, A, B)),
                      FMath::Min3(FMath::Min(SegmentDistance(A, P, Q), SegmentDistance(B, P, Q)),
                                  FMath::Min(SegmentDistance(A, Q, R), SegmentDistance(B, Q, R)),
                                  FMath::Min(SegmentDistance(A, R, P), SegmentDistance(B, R, P))));
}

double BoxDistance(const FBox2D& B, const FVector2D& P) {
    const double DX = FMath::Max3(B.Min.X - P.X, 0.0, P.X - B.Max.X), DY = FMath::Max3(B.Min.Y - P.Y, 0.0, P.Y - B.Max.Y);
    return FMath::Sqrt(DX * DX + DY * DY);
}

// Looks: colour (linear), metallic, roughness for M_Structure's parameters. Ground and street first, then roofs and
// the facade looks, then the markings.
struct FCityLook {
    float R, G, B, Metallic, Roughness;
};
enum ELook : int32 {
    LGround, LRoadbed, LSidewalk, LKerb, LPlaza, LGrass, LWater, LRail, LParking, LRoof,
    LGlassBlue, LGlassGreen, LConcrete, LWhiteBrick, LLimestone, LBuffBrick, LRedBrick, LBrownstone,
    LMarkWhite, LMarkYellow, LNumLooks
};
const TCHAR* const kLookNames[LNumLooks] = {
    TEXT("Ground"), TEXT("Roadbed"), TEXT("Sidewalk"), TEXT("Kerb"), TEXT("Plaza"), TEXT("Grass"), TEXT("Water"),
    TEXT("Rail"), TEXT("Parking"), TEXT("Roof"), TEXT("GlassBlue"), TEXT("GlassGreen"), TEXT("Concrete"),
    TEXT("WhiteBrick"), TEXT("Limestone"), TEXT("BuffBrick"), TEXT("RedBrick"), TEXT("Brownstone"), TEXT("MarkWhite"),
    TEXT("MarkYellow")};
// Aged asphalt reflects about 8 % of daylight, concrete paving 35-40 %, grass 10 %.
const FCityLook kLooks[LNumLooks] = {
    {0.12f, 0.11f, 0.09f, 0.f, 0.95f},    // ground (soil, unpaved)
    {0.085f, 0.085f, 0.085f, 0.f, 0.9f},  // roadbed: asphalt
    {0.38f, 0.37f, 0.35f, 0.f, 0.85f},    // sidewalk: concrete flags
    {0.30f, 0.30f, 0.29f, 0.f, 0.8f},     // kerb faces: granite and concrete
    {0.34f, 0.31f, 0.27f, 0.f, 0.85f},    // plaza paving
    {0.06f, 0.11f, 0.035f, 0.f, 0.95f},   // grass
    {0.02f, 0.03f, 0.035f, 0.f, 0.05f},   // water
    {0.12f, 0.10f, 0.08f, 0.f, 0.9f},     // rail bed
    {0.10f, 0.10f, 0.10f, 0.f, 0.9f},     // parking
    {0.09f, 0.09f, 0.09f, 0.f, 0.9f},     // roof: tar and gravel
    {}, {}, {}, {}, {}, {}, {}, {},       // the walls' (DestructFront::WallLook)
    {0.65f, 0.65f, 0.62f, 0.f, 0.6f},       // white road paint
    {0.62f, 0.42f, 0.04f, 0.f, 0.6f},       // yellow road paint
};

// How high each kind of ground surface is drawn over the terrain (m). The terrain itself goes 5 cm under the
// roadbed; a sidewalk stands a kerb's height (15 cm, NYC standard 6-7 inches) above it.
double SurfaceOffset(uint8_t Kind) {
    switch (Kind) {
        case Sidewalk: return 0.15;
        case Plaza: return 0.03;
        case Grass: return 0.02;
        default: return 0.0;
    }
}
int32 SurfaceLook(uint8_t Kind) {
    switch (Kind) {
        case Roadbed: return LRoadbed;
        case Sidewalk: return LSidewalk;
        case Kerb: return LKerb;
        case Plaza: return LPlaza;
        case Grass: return LGrass;
        case Water: return LWater;
        case RailBed: return LRail;
        case Parking: return LParking;
        default: return LGround;
    }
}

// A building's wall look, by its era, height and use (DestructFront.h): the same as its facade gets when it goes live.
int32 FacadeLook(const FBuildingFront& Front) { return LGlassBlue + int32(Front.Wall); }
static_assert(LBrownstone - LGlassBlue + 1 == int32(EFrontWall::Count));

// Height to draw when no source had one: from the floors (3.5 m a storey, offices' 4 m), else three storeys.
double DrawHeight(const BuildingRecord& B) {
    if (B.height > 0) return B.height;
    if (B.floors > 0) return B.floors * (B.bldgClass.rfind("O", 0) == 0 ? 4.0 : 3.5);
    return 10.0;
}

double SignedArea(const std::vector<Eigen::Vector2d>& R) {
    double A = 0;
    for (size_t I = 0; I < R.size(); ++I) {
        const Eigen::Vector2d& P = R[I];
        const Eigen::Vector2d& Q = R[(I + 1) % R.size()];
        A += P.x() * Q.y() - Q.x() * P.y();
    }
    return 0.5 * A;
}

// Point in polygon (ray casting), holes included.
bool InRing(const std::vector<Eigen::Vector2d>& R, double X, double Y) {
    bool In = false;
    for (size_t I = 0, J = R.size() - 1; I < R.size(); J = I++) {
        const Eigen::Vector2d &A = R[I], &B = R[J];
        if ((A.y() > Y) != (B.y() > Y) && X < A.x() + (Y - A.y()) * (B.x() - A.x()) / (B.y() - A.y())) In = !In;
    }
    return In;
}
bool InPolygon(const Polygon& P, double X, double Y) {
    if (!InRing(P.outer, X, Y)) return false;
    for (const auto& H : P.holes)
        if (InRing(H, X, Y)) return false;
    return true;
}

// Polygons on a coarse grid of cells, for point-in-polygon tests of many points.
struct FPolygonGrid {
    static constexpr double Cell = 25.0;
    TArray<const Polygon*> Polys;
    TMap<FIntPoint, TArray<int32>> Cells;
    void Add(const Polygon& P) {
        const int32 I = Polys.Add(&P);
        double X0 = 1e30, Y0 = 1e30, X1 = -1e30, Y1 = -1e30;
        for (const auto& V : P.outer) {
            X0 = FMath::Min(X0, V.x());
            Y0 = FMath::Min(Y0, V.y());
            X1 = FMath::Max(X1, V.x());
            Y1 = FMath::Max(Y1, V.y());
        }
        for (int32 GX = FMath::FloorToInt(X0 / Cell); GX <= FMath::FloorToInt(X1 / Cell); ++GX)
            for (int32 GY = FMath::FloorToInt(Y0 / Cell); GY <= FMath::FloorToInt(Y1 / Cell); ++GY)
                Cells.FindOrAdd(FIntPoint(GX, GY)).Add(I);
    }
    bool Contains(double X, double Y) const {
        if (const TArray<int32>* C = Cells.Find(FIntPoint(FMath::FloorToInt(X / Cell), FMath::FloorToInt(Y / Cell))))
            for (int32 I : *C)
                if (InPolygon(*Polys[I], X, Y)) return true;
        return false;
    }
};

}  // namespace

// One look's geometry: triangles of world positions, normals and texture coordinates.
struct FCityBuf {
    TArray<FVector> V;
    TArray<int32> T;
    TArray<FVector> N;
    TArray<FVector2D> UV;
    // A building's walls: M_CityFront's windows instead of UV (city_front_material.hlsl says what each holds). As long as
    // V, or shorter: the rest is plain.
    TArray<FVector2D> Front[4];
};

// Geometry gathered per tile and look, then made into mesh sections in one go.
struct FCityMeshes {
    using FBuf = FCityBuf;
    int32 TilesX = 1, TilesY = 1;
    TArray<TMap<int32, FBuf>> Solid;    // per tile: look -> geometry (with collision)
    TArray<TMap<int32, FBuf>> Massing;  // per tile: the buildings (with collision), rebuilt as they go live and back
    TArray<TMap<int32, FBuf>> Markings; // per tile: paint (no collision, no shadows)
    bool bFlip = false;
    int32 Triangles = 0;

    int32 TileOf(const FBox2D& Rect, double X, double Y) const {
        const int32 TX = FMath::Clamp(FMath::FloorToInt((X - Rect.Min.X) / kTile), 0, TilesX - 1);
        const int32 TY = FMath::Clamp(FMath::FloorToInt((Y - Rect.Min.Y) / kTile), 0, TilesY - 1);
        return TY * TilesX + TX;
    }
    // A triangle counter-clockwise seen from its front (as in a right-handed frame), world positions.
    static void Tri(FBuf& B, bool bFlip, const FVector& A, const FVector& Bv, const FVector& C, const FVector& NA,
                    const FVector& NB, const FVector& NC) {
        const int32 I = B.V.Num();
        B.V.Append({A, Bv, C});
        B.N.Append({NA, NB, NC});
        B.UV.Append({FVector2D(A.X, A.Y) / 100.0, FVector2D(Bv.X, Bv.Y) / 100.0, FVector2D(C.X, C.Y) / 100.0});
        // Kept as given: ToWorld's y flip and Unreal's left-handed view cancel, so a triangle counter-clockwise from
        // its front in the map is counter-clockwise on screen from its front in Unreal, which is the side Unreal draws
        // and the side the procedural mesh's collision faces (checked 2026-12-23: reversed, the player could not walk
        // on the ground; it fell into Falling at 0 m above it and slid). dc.City.FlipWinding reverses them.
        if (bFlip)
            B.T.Append({I, I + 2, I + 1});
        else
            B.T.Append({I, I + 1, I + 2});
    }
};

// Each building's look and windows (DestructFront.h), worked out as the map loads.
struct FCityPatterns {
    TArray<DestructFront::FPattern> Of;
};

// Each building's state as a breakable one (docs/maps.md, "Breakable buildings"). Buildings in plain massing have no
// entry, or one with State Massing that keeps a design made earlier and the debris solid of their massing.
struct FCityLive {
    enum class EState : uint8 { Massing, Queued, Designing, Ready, Live };
    // What a design thread makes: the structure, its frame set up as BeginPlay would and its facade (both used once).
    struct FMade {
        TSharedPtr<dc::structure::ArchetypeBuilding> Design;
        TSharedPtr<dc::structure::DynamicFrame> Frame;
        TSharedPtr<FDestructFacadeLayout> Facade;  // laid out on that frame
    };
    struct FEntry {
        EState State = EState::Massing;
        TFuture<FMade> Future;
        TSharedPtr<dc::structure::ArchetypeBuilding> Design;  // kept once made, for the next time it goes live
        TSharedPtr<dc::structure::DynamicFrame> Frame;        // ready for the next time it goes live
        TSharedPtr<FDestructFacadeLayout> Facade;             // the same
        bool bFailed = false;   // the designer made nothing of it: it stays massing
        bool bHeld = false;     // a script asked for it: it stays live
        bool bUrgent = false;   // a collapsing building's debris may reach it: past the live limit
        double Want = 1e30;     // this scan's priority, m from what wants it (lowest first); 1e30 not wanted
        double LastWanted = -1e30;  // world seconds
        double QueuedAt = 0, DesignSeconds = 0;  // platform seconds
        double StartZ = 0;      // its frame's mass centre when it went live, m
        double StartKg = 0;     // and the frame's mass then
        TWeakObjectPtr<ADestructBuilding> Actor;
        int32 DebrisSolid = INDEX_NONE;  // its massing in the debris world
    };
    TMap<int32, FEntry> Entries;
    TMap<FIntPoint, TArray<int32>> Cells;  // kCell cells -> buildings whose bounds reach into them
    TSet<int32> GroundInDebris;            // tiles (the last: the ground beyond the map) the debris world has
    TSet<int32> Dug;                       // buildings whose footprint is levelled in the terrain (all that went live)
    // A ground tile's terrain and debris solid are made again on a worker when a footprint in it is levelled or the
    // debris world first wants it (each tile 5-15 ms); the old ones stay until the new are put in.
    struct FGroundMade {
        FCityBuf Terrain;     // the terrain section with the footprints levelled, when it has any
        TArray<FVector> V;    // the tile's whole ground welded for the debris world (world cm), when it is wanted
        TArray<int32> T;
        double Ms = 0;        // on the worker
    };
    struct FGroundStatic {    // the tile's other sections (streets, sidewalks, kerbs), world cm
        TArray<FVector> V, N;
        TArray<int32> T;
    };
    struct FGround {
        int32 Want = 0, Done = 0, Running = 0;  // generations asked for, put in, and in the job (0 none)
        TFuture<FGroundMade> Future;
        TSharedPtr<const FGroundStatic> Static;
        int32 Solid = INDEX_NONE;               // its mesh solid in the debris world
        bool bTerrainIn = false;                // the job's terrain section is in (its solid follows next frame)
        double PutMs = 0, SolidMs = 0;          // game-thread time putting them in
    };
    TMap<int32, FGround> Ground;
    double GroundMsMax = 0, GroundPutMsMax = 0;  // worker; game thread, the most in a frame
    int32 InFlight = 0;
    double NextScan = 0;
    int32 Designs = 0, Swaps = 0, Reverts = 0, Failures = 0;
    double DesignSecondsMax = 0, SpawnMsMax = 0, SwapMsMax = 0;

    int32 Count(EState S) const {
        int32 N = 0;
        for (const auto& KV : Entries) N += KV.Value.State == S;
        return N;
    }
};

ADestructCity::ADestructCity() {
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.bStartWithTickEnabled = true;
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> Mat(TEXT("/Game/Destruct/M_Structure.M_Structure"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeF(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CylF(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> SphF(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
    BaseMaterial = Mat.Object;
    Cube = CubeF.Object;
    Cylinder = CylF.Object;
    Sphere = SphF.Object;
}

FString ADestructCity::MapsDir() { return FPaths::ConvertRelativePathToFull(FPaths::ProjectDir() / TEXT("maps")); }

namespace {

bool ReadInfo(const FString& Path, const FString& HeaderJson, FDestructMapInfo& Out) {
    TSharedPtr<FJsonObject> J;
    if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(HeaderJson), J) || !J) return false;
    Out.Path = Path;
    Out.Id = J->GetStringField(TEXT("id"));
    Out.Name = J->GetStringField(TEXT("name"));
    Out.Area = J->GetStringField(TEXT("area"));
    Out.AreaKm2 = J->GetNumberField(TEXT("area_km2"));
    const TSharedPtr<FJsonObject>* Counts = nullptr;
    Out.Buildings = J->TryGetObjectField(TEXT("counts"), Counts) ? int32((*Counts)->GetNumberField(TEXT("buildings"))) : 0;
    Out.Credits.Reset();
    const TArray<TSharedPtr<FJsonValue>>* C = nullptr;
    if (J->TryGetArrayField(TEXT("credits"), C))
        for (const TSharedPtr<FJsonValue>& V : *C) Out.Credits.Add(V->AsString());
    return !Out.Id.IsEmpty();
}

}  // namespace

TArray<FDestructMapInfo> ADestructCity::ListMaps() {
    TArray<FDestructMapInfo> Out;
    TArray<FString> Files;
    IFileManager::Get().FindFiles(Files, *(MapsDir() / TEXT("*.dcmap")), true, false);
    for (const FString& F : Files) {
        const FString Path = MapsDir() / F;
        MapFile M;
        std::string Err;
        FDestructMapInfo I;
        if (readMapFile(TCHAR_TO_UTF8(*Path), M, &Err, true) && ReadInfo(Path, UTF8_TO_TCHAR(M.header.c_str()), I))
            Out.Add(I);
        else
            UE_LOG(LogDestructCity, Warning, TEXT("map %s: %s"), *Path, UTF8_TO_TCHAR(Err.c_str()));
    }
    Out.Sort([](const FDestructMapInfo& A, const FDestructMapInfo& B) { return A.Name < B.Name; });
    return Out;
}

void ADestructCity::OpenMap(const UObject* WorldContext, const FString& Id) {
    // An empty engine level: the city brings its own ground, light and sky.
    UGameplayStatics::OpenLevel(WorldContext, FName(TEXT("/Engine/Maps/Entry")), true, TEXT("DcMap=") + Id);
}

const ADestructCity* ADestructCity::Get(const UWorld* World) {
    if (!World) return nullptr;
    TActorIterator<ADestructCity> It(const_cast<UWorld*>(World));
    return It ? *It : nullptr;
}

ADestructCity* ADestructCity::SpawnFromOptions(UWorld* World, const FString& Options) {
    FString Id = UGameplayStatics::ParseOption(Options, TEXT("DcMap"));
    if (Id.IsEmpty()) FParse::Value(FCommandLine::Get(), TEXT("DcMap="), Id);
    if (Id.IsEmpty() || !World) return nullptr;
    FActorSpawnParameters P;
    P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    ADestructCity* City = World->SpawnActor<ADestructCity>(FVector::ZeroVector, FRotator::ZeroRotator, P);
    if (City && !City->Load(Id)) {
        City->Destroy();
        return nullptr;
    }
    return City;
}

FVector ADestructCity::ToWorld(double X, double Y, double Z) const { return FVector(X * 100.0, -Y * 100.0, (Z - OriginZ) * 100.0); }

double ADestructCity::GroundZ(double X, double Y) const { return Map ? Map->terrain.height(X, Y) : OriginZ; }

UMaterialInstanceDynamic* ADestructCity::Look(int32 Index) {
    if (Looks.Num() == 0) {
        for (int32 I = 0; I < LNumLooks; ++I) {
            const bool bWall = I >= LGlassBlue && I <= LBrownstone;
            UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(bWall && FrontMaterial ? FrontMaterial : BaseMaterial, this,
                                                                           FName(FString(TEXT("Look")) + kLookNames[I]));
            FCityLook L = kLooks[I];
            if (bWall) {
                const FKitLook& W = DestructFront::WallLook(EFrontWall(I - LGlassBlue));
                L = {W.R, W.G, W.B, W.Metallic, W.Roughness};
            }
            M->SetVectorParameterValue(TEXT("BaseColor"), FLinearColor(L.R, L.G, L.B));
            M->SetScalarParameterValue(TEXT("Metallic"), L.Metallic);
            M->SetScalarParameterValue(TEXT("Roughness"), L.Roughness);
            Looks.Add(M);
        }
    }
    return Looks[Index];
}

bool ADestructCity::Load(const FString& Id) {
    FrontMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Destruct/Kit/M_CityFront.M_CityFront"), nullptr, LOAD_NoWarn | LOAD_Quiet);
    const double T0 = FPlatformTime::Seconds();
    const FString Path = MapsDir() / (Id + TEXT(".dcmap"));
    Map = MakeShared<MapFile>();
    std::string Err;
    if (!readMapFile(TCHAR_TO_UTF8(*Path), *Map, &Err)) {
        UE_LOG(LogDestructCity, Error, TEXT("can't load map %s: %s"), *Id, UTF8_TO_TCHAR(Err.c_str()));
        Map.Reset();
        return false;
    }
    const FString Header = UTF8_TO_TCHAR(Map->header.c_str());
    TSharedPtr<FJsonObject> J;
    if (!ReadInfo(Path, Header, Info) || !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Header), J) || !J) {
        UE_LOG(LogDestructCity, Error, TEXT("map %s: bad header"), *Id);
        return false;
    }
    const TSharedPtr<FJsonObject>* Origin = nullptr;
    OriginZ = J->TryGetObjectField(TEXT("origin"), Origin) ? (*Origin)->GetNumberField(TEXT("z")) : 0.0;
    const TArray<TSharedPtr<FJsonValue>>* R = nullptr;
    if (J->TryGetArrayField(TEXT("rect"), R) && R->Num() == 4)
        Rect = FBox2D(FVector2D((*R)[0]->AsNumber(), (*R)[1]->AsNumber()), FVector2D((*R)[2]->AsNumber(), (*R)[3]->AsNumber()));
    else
        Rect = FBox2D(FVector2D(-500, -500), FVector2D(500, 500));
    const TSharedPtr<FJsonObject>* S = nullptr;
    if (J->TryGetObjectField(TEXT("spawn"), S)) {
        Spawn = FVector2D((*S)->GetNumberField(TEXT("x")), (*S)->GetNumberField(TEXT("y")));
        SpawnYaw = (*S)->GetNumberField(TEXT("yaw"));
    }
    const double TRead = FPlatformTime::Seconds();

    Meshes = MakeShared<FCityMeshes>();
    Meshes->bFlip = CVarFlipWinding.GetValueOnGameThread() != 0;
    Meshes->TilesX = FMath::Max(1, FMath::CeilToInt(Rect.GetSize().X / kTile));
    Meshes->TilesY = FMath::Max(1, FMath::CeilToInt(Rect.GetSize().Y / kTile));
    Meshes->Solid.SetNum(Meshes->TilesX * Meshes->TilesY + 1);  // the last: the ground beyond the map
    Meshes->Massing.SetNum(Meshes->TilesX * Meshes->TilesY + 1);
    Meshes->Markings.SetNum(Meshes->TilesX * Meshes->TilesY + 1);
    TilesX = Meshes->TilesX;
    TilesY = Meshes->TilesY;
    bFlipWinding = Meshes->bFlip;
    Live = MakeShared<FCityLive>();
    BuildGround();
    BuildBuildings();
    BuildMarkings();
    const double TGeom = FPlatformTime::Seconds();

    // Mesh sections: per tile one component for the ground surfaces and one for the buildings' massing (both with
    // collision; the massing is rebuilt as buildings go live and back), one for the paint.
    int32 Sections = 0;
    GroundTiles.Init(nullptr, Meshes->Solid.Num());
    GroundTerrainSection.Init(INDEX_NONE, Meshes->Solid.Num());
    MassingTiles.Init(nullptr, Meshes->Solid.Num());
    for (int32 T = 0; T < Meshes->Solid.Num(); ++T) {
        if (Meshes->Solid[T].Num()) {
            TArray<int32> SectionLooks;
            GroundTiles[T] = MakeTileMesh(Meshes->Solid[T], true, Sections, Meshes->Triangles, &SectionLooks);
            GroundTerrainSection[T] = SectionLooks.Find(LGround);
        }
        if (Meshes->Massing[T].Num()) MassingTiles[T] = MakeTileMesh(Meshes->Massing[T], true, Sections, Meshes->Triangles);
        if (Meshes->Markings[T].Num()) MakeTileMesh(Meshes->Markings[T], false, Sections, Meshes->Triangles);
    }
    const double TSections = FPlatformTime::Seconds();
    // What the cook made: the solid tiles' physics bodies and their triangle meshes.
    int32 Bodies = 0, TriMeshes = 0, Solid = 0;
    for (UProceduralMeshComponent* C : Tiles) {
        if (C->GetCollisionEnabled() == ECollisionEnabled::NoCollision) continue;
        ++Solid;
        Bodies += C->BodyInstance.IsValidBodyInstance() ? 1 : 0;
        if (const UBodySetup* B = C->GetBodySetup()) TriMeshes += B->TriMeshGeometries.Num();
    }
    BuildProps();
    SpawnSky();
    SpawnPlayerStart();
    const double T1 = FPlatformTime::Seconds();
    LoadSeconds = T1 - T0;
    Stats = FString::Printf(
        TEXT("%d buildings, %d parts, %d areas, %d lines, %d props; %d tiles, %d sections, %d triangles; load %.2f s (read "
             "%.2f, geometry %.2f, sections and collision %.2f, props and sky %.2f); collision: %d of %d solid tiles have a body, %d triangle meshes"),
        int32(Map->buildings.size()), int32(Map->parts.size()), int32(Map->areas.size()), int32(Map->lines.size()),
        int32(Map->props.size()), Meshes->TilesX * Meshes->TilesY, Sections, Meshes->Triangles, LoadSeconds, TRead - T0,
        TGeom - TRead, TSections - TGeom, T1 - TSections, Bodies, Solid, TriMeshes);
    UE_LOG(LogDestructCity, Log, TEXT("city %s (%s): %s"), *Info.Id, *Info.Name, *Stats);
    Meshes.Reset();
    return true;
}

FString ADestructCity::Describe(const ACharacter* Player) const {
    FString S = FString::Printf(TEXT("city %s: %s"), *Info.Id, *Stats);
    if (!Player) return S;
    const FVector P = Player->GetActorLocation();
    const double Feet = P.Z - Player->GetCapsuleComponent()->GetScaledCapsuleHalfHeight();
    const double X = P.X / 100.0, Y = -P.Y / 100.0;
    // The floor there: the first thing a trace from high above hits (sidewalk, roadbed, a roof), whether or not the
    // player is still above it.
    const double Terrain = GroundZ(X, Y);
    FHitResult Hit;
    const FCollisionQueryParams Q(SCENE_QUERY_STAT(DcCityFloor), false, Player);
    const bool bHit = GetWorld()->LineTraceSingleByChannel(
        Hit, ToWorld(X, Y, Terrain + 500), ToWorld(X, Y, Terrain - 100), ECC_Visibility, Q);
    const UCharacterMovementComponent* Move = Player->GetCharacterMovement();
    S += FString::Printf(TEXT("; player at x %.1f y %.1f, feet %.2f m above the terrain, %s, %s"), X, Y,
        Feet / 100.0 + OriginZ - Terrain,
        bHit ? *FString::Printf(TEXT("%.2f m above the floor (%s, %.2f m above the terrain, normal z %.2f)"),
                   (Feet - Hit.ImpactPoint.Z) / 100.0, Hit.GetComponent() ? *Hit.GetComponent()->GetName() : TEXT("?"),
                   Hit.ImpactPoint.Z / 100.0 + OriginZ - Terrain, Hit.ImpactNormal.Z)
             : TEXT("no floor there"),
        Move ? *Move->GetMovementName() : TEXT("no movement"));
    return S;
}

FString ADestructCity::FloorAt(double X, double Y) const {
    const double Terrain = GroundZ(X, Y);
    FHitResult Hit;
    FCollisionQueryParams Q(SCENE_QUERY_STAT(DcCityFloor), true);
    Q.bReturnFaceIndex = true;
    if (!GetWorld()->LineTraceSingleByChannel(Hit, ToWorld(X, Y, Terrain + 500), ToWorld(X, Y, Terrain - 100),
                                              ECC_Visibility, Q))
        return FString::Printf(TEXT("floor at %.1f %.1f: none"), X, Y);
    // Which look the hit triangle has: its section's material is the look (ground, sidewalk, roof...).
    FString What = Hit.GetComponent() ? Hit.GetComponent()->GetName() : TEXT("?");
    int32 Section = -1;
    if (UPrimitiveComponent* C = Hit.GetComponent())
        if (const UMaterialInterface* M = C->GetMaterialFromCollisionFaceIndex(Hit.FaceIndex, Section))
            What += TEXT(" ") + M->GetName();
    return FString::Printf(TEXT("floor at %.1f %.1f: %.2f m above the terrain, %s"), X, Y,
                           Hit.ImpactPoint.Z / 100.0 + OriginZ - Terrain, *What);
}

void UDestructCityMesh::GetMeshId(FString& OutMeshId) {
    uint64 H = 0x9e3779b97f4a7c15ull;
    for (int32 S = 0; S < GetNumSections(); ++S) {
        const FProcMeshSection* Sec = GetProcMeshSection(S);
        if (!Sec || !Sec->bEnableCollision) continue;
        H = CityHash64WithSeed(reinterpret_cast<const char*>(&S), sizeof(S), H);
        for (const FProcMeshVertex& V : Sec->ProcVertexBuffer)
            H = CityHash64WithSeed(reinterpret_cast<const char*>(&V.Position), sizeof(V.Position), H);
        H = CityHash64WithSeed(reinterpret_cast<const char*>(Sec->ProcIndexBuffer.GetData()),
            Sec->ProcIndexBuffer.Num() * sizeof(uint32), H);
    }
    OutMeshId = FString::Printf(TEXT("DcCityMesh_%016llx"), H);
}

// --- Ground: terrain, and the street surfaces draped on it -------------------------------------------------------

namespace {

// Clips a convex polygon (world-plane metres) to a rectangle (Sutherland-Hodgman).
void ClipToRect(TArray<FVector2D>& Poly, const FBox2D& R) {
    auto ClipEdge = [&Poly](auto Inside, auto Cut) {
        TArray<FVector2D> Out;
        for (int32 I = 0; I < Poly.Num(); ++I) {
            const FVector2D& A = Poly[I];
            const FVector2D& B = Poly[(I + 1) % Poly.Num()];
            const bool InA = Inside(A), InB = Inside(B);
            if (InA) Out.Add(A);
            if (InA != InB) Out.Add(Cut(A, B));
        }
        Poly = MoveTemp(Out);
    };
    auto Lerp = [](const FVector2D& A, const FVector2D& B, double T) { return A + (B - A) * T; };
    ClipEdge([&](const FVector2D& P) { return P.X >= R.Min.X; }, [&](const FVector2D& A, const FVector2D& B) { return Lerp(A, B, (R.Min.X - A.X) / (B.X - A.X)); });
    if (Poly.Num() < 3) return;
    ClipEdge([&](const FVector2D& P) { return P.X <= R.Max.X; }, [&](const FVector2D& A, const FVector2D& B) { return Lerp(A, B, (R.Max.X - A.X) / (B.X - A.X)); });
    if (Poly.Num() < 3) return;
    ClipEdge([&](const FVector2D& P) { return P.Y >= R.Min.Y; }, [&](const FVector2D& A, const FVector2D& B) { return Lerp(A, B, (R.Min.Y - A.Y) / (B.Y - A.Y)); });
    if (Poly.Num() < 3) return;
    ClipEdge([&](const FVector2D& P) { return P.Y <= R.Max.Y; }, [&](const FVector2D& A, const FVector2D& B) { return Lerp(A, B, (R.Max.Y - A.Y) / (B.Y - A.Y)); });
}

// Triangulates a polygon (holes included) with extra points every Step m inside it, so draped triangles follow the
// terrain. Triangles come out counter-clockwise (map-local); false if the polygon can't be triangulated.
bool Triangulate(const Polygon& P, double Step, TArray<FVector2D>& Verts, TArray<UE::Geometry::FIndex3i>& Tris) {
    using namespace UE::Geometry;
    TConstrainedDelaunay2<double> CDT;
    TPolygon2<double> Outer;
    double X0 = 1e30, Y0 = 1e30, X1 = -1e30, Y1 = -1e30;
    for (const auto& V : P.outer) {
        Outer.AppendVertex(FVector2d(V.x(), V.y()));
        X0 = FMath::Min(X0, V.x());
        Y0 = FMath::Min(Y0, V.y());
        X1 = FMath::Max(X1, V.x());
        Y1 = FMath::Max(Y1, V.y());
    }
    CDT.Add(Outer, false);
    for (const auto& H : P.holes) {
        TPolygon2<double> Hole;
        for (const auto& V : H) Hole.AppendVertex(FVector2d(V.x(), V.y()));
        CDT.Add(Hole, true);
    }
    if (Step > 0) {
        // Grid points well inside the polygon (not within a fifth of a step of an edge, which would make slivers).
        for (double X = FMath::CeilToDouble(X0 / Step) * Step; X < X1; X += Step)
            for (double Y = FMath::CeilToDouble(Y0 / Step) * Step; Y < Y1; Y += Step) {
                if (!InPolygon(P, X, Y)) continue;
                bool bNear = false;
                auto Check = [&](const std::vector<Eigen::Vector2d>& R) {
                    for (size_t I = 0; I < R.size() && !bNear; ++I) {
                        const Eigen::Vector2d A = R[I], B = R[(I + 1) % R.size()];
                        const Eigen::Vector2d D = B - A;
                        const double L2 = D.squaredNorm();
                        const double T = L2 > 0 ? FMath::Clamp(((Eigen::Vector2d(X, Y) - A).dot(D)) / L2, 0.0, 1.0) : 0.0;
                        bNear = (A + D * T - Eigen::Vector2d(X, Y)).norm() < 0.2 * Step;
                    }
                };
                Check(P.outer);
                for (const auto& H : P.holes) Check(H);
                if (!bNear) CDT.Vertices.Add(FVector2d(X, Y));
            }
    }
    if (!CDT.Triangulate() || CDT.Triangles.Num() == 0) return false;
    Verts.Reset(CDT.Vertices.Num());
    for (const FVector2d& V : CDT.Vertices) Verts.Add(FVector2D(V.X, V.Y));
    Tris.Reset(CDT.Triangles.Num());
    for (const FIndex3i& T : CDT.Triangles) {
        const FVector2D &A = Verts[T.A], &B = Verts[T.B], &C = Verts[T.C];
        const double Cross = (B.X - A.X) * (C.Y - A.Y) - (B.Y - A.Y) * (C.X - A.X);
        if (FMath::Abs(Cross) < 1e-9) continue;
        Tris.Add(Cross > 0 ? T : FIndex3i(T.A, T.C, T.B));
    }
    return true;
}

// The polygon with points added along its edges, none longer than MaxEdge, so that a surface draped on the terrain
// follows it along its edges too (a block face is one straight edge, up to 280 m long).
Polygon Densified(const Polygon& P, double MaxEdge) {
    auto Ring = [MaxEdge](const std::vector<Eigen::Vector2d>& R) {
        std::vector<Eigen::Vector2d> Out;
        for (size_t I = 0; I < R.size(); ++I) {
            const Eigen::Vector2d A = R[I], B = R[(I + 1) % R.size()];
            const int N = std::max(1, int(std::ceil((B - A).norm() / MaxEdge)));
            for (int K = 0; K < N; ++K) Out.push_back(A + (B - A) * (double(K) / N));
        }
        return Out;
    };
    Polygon D;
    D.outer = Ring(P.outer);
    for (const auto& H : P.holes) D.holes.push_back(Ring(H));
    return D;
}

}  // namespace

FBox2D ADestructCity::TileRect(int32 Tile) const {
    const int32 TX = Tile % TilesX, TY = Tile / TilesX;
    const double X0 = Rect.Min.X + TX * kTile, Y0 = Rect.Min.Y + TY * kTile;
    return FBox2D(FVector2D(X0, Y0), FVector2D(FMath::Min(X0 + kTile, Rect.Max.X), FMath::Min(Y0 + kTile, Rect.Max.Y)));
}

void ADestructCity::TerrainTile(int32 Tile, const TArray<int32>& Dug, FCityBuf& B) const {
    const Terrain& Ter = Map->terrain;
    auto Normal = [&Ter](double X, double Y) {
        const double DX = Ter.height(X + 2, Y) - Ter.height(X - 2, Y);
        const double DY = Ter.height(X, Y + 2) - Ter.height(X, Y - 2);
        return FVector(-DX / 4.0, DY / 4.0, 1.0).GetSafeNormal();  // world axes: Y is south
    };
    // Terrain, a 4 m grid per tile, 5 cm under the street surfaces.
    const double Step = 4.0;
    const FBox2D Box = TileRect(Tile);
    const double X0 = Box.Min.X, Y0 = Box.Min.Y, X1 = Box.Max.X, Y1 = Box.Max.Y;
    const int32 NX = FMath::Max(1, FMath::CeilToInt((X1 - X0) / Step)), NY = FMath::Max(1, FMath::CeilToInt((Y1 - Y0) / Step));
    auto At = [&](int32 I, int32 J) {
        const double X = FMath::Lerp(X0, X1, double(I) / NX), Y = FMath::Lerp(Y0, Y1, double(J) / NY);
        return FVector(X, Y, Ter.height(X, Y) - 0.05);
    };
    // The footprints of buildings that went live are levelled to their record's groundZ, where their frames stand, and
    // the ground round them out to kDigMargin, as a building's excavation is dug wider than its walls: the slope is
    // cut back round it (or the floor stands proud of a falling street). Without the margin the members on the outline
    // (centred on it) stood half in the hillside: a corner column of Bryant Park's 6-storey building, cut free, lay
    // 1.4 m into the terrain, behind the mesh's one-sided faces, and fell through it. The grid's triangles that the
    // levelled ground's edge crosses are split down to 25 cm, so the cut is a near-vertical band that keeps the mesh
    // closed: every vertex in levelled ground sits at its floor (the lowest, where two overlap), every other on the
    // terrain. (Dug: those buildings whose bounds reach into the tile. Runs on a worker: it reads only what Load made.)
    constexpr double kDigMargin = 1.5;  // m
    const FVector Up(0, 0, 1);
    auto InFootprint = [&](const BuildingRecord& R, double X, double Y) {
        if (!InRing(R.outer, X, Y)) return false;
        for (const auto& H : R.holes)
            if (InRing(H, X, Y)) return false;
        return true;
    };
    auto ForRings = [](const BuildingRecord& R, auto&& Fn) {
        Fn(R.outer);
        for (const auto& H : R.holes) Fn(H);
    };
    // How far (X, Y) is from footprint R's outline (its holes' too), out to Max.
    auto OutlineDistance = [&](const BuildingRecord& R, const FVector2D& P, double Max) {
        double D = Max;
        ForRings(R, [&](const std::vector<Eigen::Vector2d>& Ring) {
            for (size_t K = 0; K < Ring.size(); ++K) {
                const Eigen::Vector2d &A = Ring[K], &Bv = Ring[(K + 1) % Ring.size()];
                D = FMath::Min(D, SegmentDistance(P, FVector2D(A.x(), A.y()), FVector2D(Bv.x(), Bv.y())));
            }
        });
        return D;
    };
    auto Floor = [&](const FVector& P, double& Z) {
        bool bAny = false;
        const FVector2D Q(P.X, P.Y);
        for (const int32 I : Dug) {
            if (BoxDistance(BuildingBox[I], Q) >= kDigMargin) continue;
            const BuildingRecord& R = Map->buildings[I];
            if (!InFootprint(R, P.X, P.Y) && OutlineDistance(R, Q, kDigMargin) >= kDigMargin) continue;
            Z = bAny ? FMath::Min(Z, double(R.groundZ) - 0.05) : double(R.groundZ) - 0.05;
            bAny = true;
        }
        return bAny;
    };
    auto Emit = [&](const FVector* P, const FVector* N) {
        FVector W[3], WN[3];
        for (int32 K = 0; K < 3; ++K) {
            double Z = P[K].Z;
            const bool bIn = Dug.Num() && Floor(P[K], Z);
            W[K] = ToWorld(P[K].X, P[K].Y, Z);
            WN[K] = bIn ? Up : N[K];
        }
        FCityMeshes::Tri(B, bFlipWinding, W[0], W[1], W[2], WN[0], WN[1], WN[2]);
    };
    // Whether the levelled ground's edge may cross the triangle: it comes within kDigMargin of a footprint's outline
    // and isn't wholly levelled (inside the footprint, or every point of it within the margin: its corners within
    // the margin less half its longest side, which bounds how far a point of a right triangle is from its corners).
    auto Crossed = [&](const FVector* P) {
        const FVector2D T[3] = {FVector2D(P[0]), FVector2D(P[1]), FVector2D(P[2])};
        const FBox2D TB(FVector2D(FMath::Min3(T[0].X, T[1].X, T[2].X), FMath::Min3(T[0].Y, T[1].Y, T[2].Y)),
                        FVector2D(FMath::Max3(T[0].X, T[1].X, T[2].X), FMath::Max3(T[0].Y, T[1].Y, T[2].Y)));
        const double Half = 0.5 * FMath::Sqrt(FMath::Max3(FVector2D::DistSquared(T[0], T[1]), FVector2D::DistSquared(T[1], T[2]),
                                                           FVector2D::DistSquared(T[2], T[0])));
        for (const int32 I : Dug) {
            if (!BuildingBox[I].ExpandBy(kDigMargin).Intersect(TB)) continue;
            const BuildingRecord& R = Map->buildings[I];
            double Near = kDigMargin + 1;
            bool bOneSide = false;  // every corner within the margin of one side of the outline: all of it is
            ForRings(R, [&](const std::vector<Eigen::Vector2d>& Ring) {
                for (size_t K = 0; K < Ring.size() && !bOneSide; ++K) {
                    const FVector2D A(Ring[K].x(), Ring[K].y()), Bv(Ring[(K + 1) % Ring.size()].x(), Ring[(K + 1) % Ring.size()].y());
                    if (FMath::Max(A.X, Bv.X) < TB.Min.X - kDigMargin || FMath::Min(A.X, Bv.X) > TB.Max.X + kDigMargin ||
                        FMath::Max(A.Y, Bv.Y) < TB.Min.Y - kDigMargin || FMath::Min(A.Y, Bv.Y) > TB.Max.Y + kDigMargin)
                        continue;
                    Near = FMath::Min(Near, SegmentTriangleDistance(A, Bv, T[0], T[1], T[2]));
                    bOneSide = FMath::Max3(SegmentDistance(T[0], A, Bv), SegmentDistance(T[1], A, Bv), SegmentDistance(T[2], A, Bv)) <=
                               kDigMargin;  // (the distance to a segment is convex)
                }
            });
            if (bOneSide) continue;
            if (Near >= kDigMargin) continue;  // all of it inside the footprint or all outside, beyond the margin
            if (Near > 0 && InFootprint(R, T[0].X, T[0].Y)) continue;  // inside, the outline not crossing it
            // Wholly levelled: a point outside nearest a corner inside is within Half of the outline, and one nearest
            // a corner in the margin within that corner's distance and Half.
            bool bAllNear = Half <= kDigMargin;
            for (int32 K = 0; K < 3 && bAllNear; ++K)
                bAllNear = InFootprint(R, T[K].X, T[K].Y) || OutlineDistance(R, T[K], kDigMargin) <= kDigMargin - Half;
            if (bAllNear) continue;
            return true;
        }
        return false;
    };
    // Midpoints are the corners' averages (not the terrain sampled again), so a split triangle's edge stays on the
    // edge of the neighbour that wasn't split.
    TFunction<void(const FVector*, const FVector*, int32)> Split = [&](const FVector* P, const FVector* N, int32 Depth) {
        if (Depth < 4 && Crossed(P)) {
            const FVector M[3] = {(P[0] + P[1]) * 0.5, (P[1] + P[2]) * 0.5, (P[2] + P[0]) * 0.5};
            const FVector MN[3] = {(N[0] + N[1]).GetSafeNormal(), (N[1] + N[2]).GetSafeNormal(), (N[2] + N[0]).GetSafeNormal()};
            const FVector S[4][3] = {{P[0], M[0], M[2]}, {M[0], P[1], M[1]}, {M[2], M[1], P[2]}, {M[0], M[1], M[2]}};
            const FVector SN[4][3] = {{N[0], MN[0], MN[2]}, {MN[0], N[1], MN[1]}, {MN[2], MN[1], N[2]}, {MN[0], MN[1], MN[2]}};
            for (int32 K = 0; K < 4; ++K) Split(S[K], SN[K], Depth + 1);
            return;
        }
        Emit(P, N);
    };
    for (int32 J = 0; J < NY; ++J)
        for (int32 I = 0; I < NX; ++I) {
            const FVector Q[4] = {At(I, J), At(I + 1, J), At(I + 1, J + 1), At(I, J + 1)};
            FVector N[4];
            for (int32 K = 0; K < 4; ++K) N[K] = Normal(Q[K].X, Q[K].Y);
            const FVector T0[3] = {Q[0], Q[1], Q[2]}, N0[3] = {N[0], N[1], N[2]};
            const FVector T1[3] = {Q[0], Q[2], Q[3]}, N1[3] = {N[0], N[2], N[3]};
            Split(T0, N0, Dug.Num() ? 0 : 4);
            Split(T1, N1, Dug.Num() ? 0 : 4);
        }
}

void ADestructCity::BuildGround() {
    const Terrain& Ter = Map->terrain;
    auto Normal = [&Ter](double X, double Y) {
        const double DX = Ter.height(X + 2, Y) - Ter.height(X - 2, Y);
        const double DY = Ter.height(X, Y + 2) - Ter.height(X, Y - 2);
        return FVector(-DX / 4.0, DY / 4.0, 1.0).GetSafeNormal();  // world axes: Y is south
    };
    const double Step = 4.0;
    for (int32 T = 0; T < Meshes->TilesX * Meshes->TilesY; ++T) TerrainTile(T, {}, Meshes->Solid[T].FindOrAdd(LGround));
    // Beyond the map the ground goes on, easing from the map's edge to one height over the first kilometre, then flat
    // to the horizon, so that streets don't end at a drop into the sky. Rows of points round the rectangle, one every
    // 4 m along it like the terrain's, each moved outward (corners along the diagonal); walkable like the rest.
    {
        FCityMeshes::FBuf& B = Meshes->Solid.Last().FindOrAdd(LGround);
        const double X0 = Rect.Min.X, Y0 = Rect.Min.Y, X1 = Rect.Max.X, Y1 = Rect.Max.Y;
        TArray<FVector2D> Ring, Out;  // counter-clockwise from the south-west corner
        auto Side = [&](FVector2D A, FVector2D Bv, FVector2D O) {
            const int32 N = FMath::Max(1, FMath::CeilToInt((Bv - A).Size() / Step));
            for (int32 K = 0; K < N; ++K) {
                Ring.Add(A + (Bv - A) * (double(K) / N));
                Out.Add(K == 0 ? O + FVector2D(O.Y, -O.X) : O);  // a corner goes out along both sides' normals
            }
        };
        Side({X0, Y0}, {X1, Y0}, {0, -1});
        Side({X1, Y0}, {X1, Y1}, {1, 0});
        Side({X1, Y1}, {X0, Y1}, {0, 1});
        Side({X0, Y1}, {X0, Y0}, {-1, 0});
        double Far = 0;
        for (const FVector2D& P : Ring) Far += Ter.height(P.X, P.Y) - 0.05;
        Far /= Ring.Num();
        const double Rows[] = {0, 10, 25, 50, 100, 200, 350, 550, 800, 1000};
        auto At = [&](int32 I, int32 R) {
            const FVector2D P = Ring[I] + Out[I] * Rows[R];
            const double T = FMath::Clamp(Rows[R] / 1000.0, 0.0, 1.0);
            const double Z = FMath::Lerp(Ter.height(Ring[I].X, Ring[I].Y) - 0.05, Far, T * T * (3 - 2 * T));
            return FVector(P.X, P.Y, Z);
        };
        const FVector Up(0, 0, 1);
        for (int32 I = 0; I < Ring.Num(); ++I)
            for (int32 R = 0; R + 1 < UE_ARRAY_COUNT(Rows); ++R) {
                const int32 J = (I + 1) % Ring.Num();
                const FVector A = At(I, R), Bq = At(J, R), C = At(J, R + 1), D = At(I, R + 1);
                // The ring runs counter-clockwise and the rows go outward, to its right: (A, C, B) is counter-clockwise.
                FCityMeshes::Tri(B, Meshes->bFlip, ToWorld(A.X, A.Y, A.Z), ToWorld(C.X, C.Y, C.Z), ToWorld(Bq.X, Bq.Y, Bq.Z), Up, Up, Up);
                FCityMeshes::Tri(B, Meshes->bFlip, ToWorld(A.X, A.Y, A.Z), ToWorld(D.X, D.Y, D.Z), ToWorld(C.X, C.Y, C.Z), Up, Up, Up);
            }
        // From 1 km out, all at one height: four quads to 20 km.
        const double In = 1000, Fr = 20000;
        const FVector2D Q[2][4] = {{{X0 - In, Y0 - In}, {X1 + In, Y0 - In}, {X1 + In, Y1 + In}, {X0 - In, Y1 + In}},
                                   {{X0 - Fr, Y0 - Fr}, {X1 + Fr, Y0 - Fr}, {X1 + Fr, Y1 + Fr}, {X0 - Fr, Y1 + Fr}}};
        for (int32 K = 0; K < 4; ++K) {
            const FVector A = ToWorld(Q[0][K].X, Q[0][K].Y, Far), Bq = ToWorld(Q[0][(K + 1) % 4].X, Q[0][(K + 1) % 4].Y, Far);
            const FVector C = ToWorld(Q[1][(K + 1) % 4].X, Q[1][(K + 1) % 4].Y, Far), D = ToWorld(Q[1][K].X, Q[1][K].Y, Far);
            FCityMeshes::Tri(B, Meshes->bFlip, A, C, Bq, Up, Up, Up);
            FCityMeshes::Tri(B, Meshes->bFlip, A, D, C, Up, Up, Up);
        }
    }
    // Street surfaces and parks, draped on the terrain; sidewalks stand on kerbs.
    int32 Failed = 0;
    TArray<FVector2D> Verts;
    TArray<UE::Geometry::FIndex3i> Tris;
    for (const Area& A : Map->areas) {
        const Polygon Shape = Densified(A.shape, 4.0);
        if (!Triangulate(Shape, 8.0, Verts, Tris)) {
            ++Failed;
            continue;
        }
        const double Off = SurfaceOffset(A.kind);
        const int32 L = SurfaceLook(A.kind);
        for (const UE::Geometry::FIndex3i& T : Tris) {
            TArray<FVector2D> Poly = {Verts[T.A], Verts[T.B], Verts[T.C]};
            ClipToRect(Poly, Rect);
            if (Poly.Num() < 3) continue;
            FVector2D C(0, 0);
            for (const FVector2D& P : Poly) C += P / Poly.Num();
            FCityMeshes::FBuf& B = Meshes->Solid[Meshes->TileOf(Rect, C.X, C.Y)].FindOrAdd(L);
            auto W = [&](const FVector2D& P) { return ToWorld(P.X, P.Y, Ter.height(P.X, P.Y) + Off); };
            for (int32 K = 1; K + 1 < Poly.Num(); ++K)
                FCityMeshes::Tri(B, Meshes->bFlip, W(Poly[0]), W(Poly[K]), W(Poly[K + 1]), Normal(Poly[0].X, Poly[0].Y),
                                 Normal(Poly[K].X, Poly[K].Y), Normal(Poly[K + 1].X, Poly[K + 1].Y));
        }
        if (A.kind != Sidewalk) continue;
        // The kerb: the sidewalk's edges as faces down to the roadbed (the material is on each ring's left).
        auto Faces = [&](const std::vector<Eigen::Vector2d>& Ring) {
            for (size_t I = 0; I < Ring.size(); ++I) {
                const Eigen::Vector2d P = Ring[I], Q = Ring[(I + 1) % Ring.size()];
                const Eigen::Vector2d M = 0.5 * (P + Q);
                if (!Rect.IsInside(FVector2D(M.x(), M.y()))) continue;
                const Eigen::Vector2d D = (Q - P).normalized();
                const FVector Out = FVector(D.y(), D.x(), 0.0);  // right of the edge, in world axes (Y south)
                const double ZP = Ter.height(P.x(), P.y()), ZQ = Ter.height(Q.x(), Q.y());
                FCityMeshes::FBuf& B = Meshes->Solid[Meshes->TileOf(Rect, M.x(), M.y())].FindOrAdd(LKerb);
                const FVector A0 = ToWorld(P.x(), P.y(), ZP - 0.05), B0 = ToWorld(Q.x(), Q.y(), ZQ - 0.05);
                const FVector B1 = ToWorld(Q.x(), Q.y(), ZQ + Off), A1 = ToWorld(P.x(), P.y(), ZP + Off);
                FCityMeshes::Tri(B, Meshes->bFlip, A0, B0, B1, Out, Out, Out);
                FCityMeshes::Tri(B, Meshes->bFlip, A0, B1, A1, Out, Out, Out);
            }
        };
        Faces(Shape.outer);
        for (const auto& H : Shape.holes) Faces(H);
    }
    if (Failed) UE_LOG(LogDestructCity, Warning, TEXT("%d ground polygons couldn't be triangulated"), Failed);
}

// --- Buildings: massing from footprints ---------------------------------------------------------------------------

// Building parts overlap: a tower's part often runs down through its podium's, the two sharing a wall. Of a part's wall
// from P to Q (map metres, the part on its left) and from Z0 to Z1, calls Piece(S0, S1, Lo, Hi) for what no other part
// covers, S0 to S1 metres along it; where two parts' walls lie in one plane, the higher part's has it (drawn both, their
// windows would show through each other). Of: building B's parts, in Parts; Self: this one.
static void VisiblePieces(const BuildingRecord& B, const std::vector<BuildingPart>& Parts, const TArray<int32>& Of, int32 Self,
                          const Eigen::Vector2d& P, const Eigen::Vector2d& Q, double Z0, double Z1,
                          TFunctionRef<void(double, double, double, double)> Piece) {
    const double L = (Q - P).norm();
    const Eigen::Vector2d D = (Q - P) / L, N(D.y(), -D.x());  // N: out of the part
    constexpr double Near = 0.03;
    struct FOther {
        const Polygon* Shape;
        double Z0, Z1;
        bool bBefore;  // whose wall is drawn where both are
    };
    TArray<FOther, TInlineAllocator<16>> Others;
    TArray<double, TInlineAllocator<32>> Cuts = {0.0, L};
    for (const int32 O : Of) {
        if (O == Self) continue;
        const BuildingPart& Part = Parts[O];
        const double Lo = Part.minHeight > 0.5 ? B.groundZ + Part.minHeight : B.groundZ - 1.0, Hi = B.groundZ + Part.height;
        if (Hi < Z0 + 0.01 || Lo > Z1 - 0.01) continue;
        const int32 Before = Others.Add({&Part.shape, Lo, Hi, Hi > Z1 + 0.01 || (Hi > Z1 - 0.01 && O < Self)});
        // Where its outline meets the wall's line.
        auto Meet = [&](const std::vector<Eigen::Vector2d>& Ring) {
            for (size_t K = 0; K < Ring.size(); ++K) {
                const Eigen::Vector2d A = Ring[K] - P, C = Ring[(K + 1) % Ring.size()] - P;
                const double Da = A.dot(N), Dc = C.dot(N);
                if (FMath::Abs(Da) < Near) Cuts.Add(A.dot(D));
                if ((Da < 0) != (Dc < 0)) Cuts.Add(FMath::Lerp(A.dot(D), C.dot(D), Da / (Da - Dc)));
            }
        };
        Meet(Others[Before].Shape->outer);
        for (const auto& H : Others[Before].Shape->holes) Meet(H);
    }
    if (Others.IsEmpty() || L < 2.0 * Near) {
        Piece(0, L, Z0, Z1);
        return;
    }
    auto Inside = [](const Polygon& Shape, const Eigen::Vector2d& X) {
        bool bIn = false;
        auto Cross = [&](const std::vector<Eigen::Vector2d>& Ring) {
            for (size_t K = 0; K < Ring.size(); ++K) {
                const Eigen::Vector2d &A = Ring[K], &C = Ring[(K + 1) % Ring.size()];
                if ((A.y() > X.y()) != (C.y() > X.y()) && X.x() < A.x() + (C.x() - A.x()) * (X.y() - A.y()) / (C.y() - A.y())) bIn = !bIn;
            }
        };
        Cross(Shape.outer);
        for (const auto& H : Shape.holes) Cross(H);
        return bIn;
    };
    Cuts.Sort();
    double S0 = 0;
    for (const double Cut : Cuts) {
        const double S1 = Cut > L - Near ? L : Cut;
        if (S1 < S0 + Near) continue;
        const Eigen::Vector2d M = P + D * (0.5 * (S0 + S1));
        TArray<FVector2D, TInlineAllocator<8>> Spans = {FVector2D(Z0, Z1)};
        for (const FOther& O : Others) {
            if (!Inside(*O.Shape, M + N * Near) && !(O.bBefore && Inside(*O.Shape, M - N * Near))) continue;
            for (int32 K = Spans.Num() - 1; K >= 0; --K) {
                const FVector2D Sp = Spans[K];
                if (O.Z1 <= Sp.X || O.Z0 >= Sp.Y) continue;
                Spans.RemoveAt(K);
                if (O.Z0 > Sp.X + 0.01) Spans.Add(FVector2D(Sp.X, O.Z0));
                if (O.Z1 < Sp.Y - 0.01) Spans.Add(FVector2D(O.Z1, Sp.Y));
            }
        }
        for (const FVector2D& Sp : Spans) Piece(S0, S1, Sp.X, Sp.Y);
        S0 = S1;
    }
}

bool ADestructCity::AddMassing(int32 I, TMap<int32, FCityBuf>& Out) const {
    const BuildingRecord& B = Map->buildings[I];
    const bool bFlip = bFlipWinding;
    bool bOk = true;
    TArray<FVector2D> Verts;
    TArray<UE::Geometry::FIndex3i> Tris;
    // A prism: walls from Z0 to Z1 round the outer ring and the holes, a roof at Z1 and, raised off the ground, a
    // soffit at Z0.
    const DestructFront::FPattern& Pat = Patterns->Of[I];
    const double Code = CVarPatterns.GetValueOnAnyThread() && Pat.bDrawn ? DestructFront::PatternCode(Pat.Front) : 0;
    auto Prism = [&](const Polygon& Shape, double Z0, double Z1, bool bSoffit, int32 WallLook, int32 Self = INDEX_NONE) {
        const int32 RoofLook = WallLook <= LGlassGreen ? WallLook : LRoof;
        Out.FindOrAdd(WallLook);
        Out.FindOrAdd(RoofLook);  // both first: adding one may move the other
        FCityBuf& W = Out[WallLook];
        FCityBuf& Roof = Out[RoofLook];
        const double Top = Pat.StoreysTo(Z1 - B.groundZ), ZSplit = B.groundZ + Pat.Ground;
        // One piece of wall from P to Q (T0 to T1 metres along its side, which has the windows W) and from Lo to Hi.
        auto Quad = [&](const Eigen::Vector2d& P, const Eigen::Vector2d& Q, double Lo, double Hi, double T0, double T1,
                        const DestructFront::FWallPattern& Win, double Storey) {
            const Eigen::Vector2d D = (Q - P).normalized();
            const FVector N(D.y(), D.x(), 0.0);
            const FVector A0 = ToWorld(P.x(), P.y(), Lo), B0 = ToWorld(Q.x(), Q.y(), Lo);
            const FVector B1 = ToWorld(Q.x(), Q.y(), Hi), A1 = ToWorld(P.x(), P.y(), Hi);
            const int32 At = W.V.Num();
            FCityMeshes::Tri(W, bFlip, A0, B0, B1, N, N, N);
            FCityMeshes::Tri(W, bFlip, A0, B1, A1, N, N, N);
            if (Code == 0 || Win.Bays == 0) return;
            for (TArray<FVector2D>& F : W.Front) F.SetNumZeroed(At);
            const double U0 = (T0 - Win.Start) / Win.Pitch, U1 = (T1 - Win.Start) / Win.Pitch;
            const double V0 = Pat.StoreysTo(Lo - B.groundZ), V1 = Pat.StoreysTo(Hi - B.groundZ);
            W.Front[0].Append({FVector2D(U0, V0), FVector2D(U1, V0), FVector2D(U1, V1), FVector2D(U0, V0), FVector2D(U1, V1), FVector2D(U0, V1)});
            for (int32 K = 0; K < 6; ++K) {
                W.Front[1].Add(FVector2D(Win.Pitch, Storey));
                W.Front[2].Add(FVector2D(Code, Win.Bays));
                W.Front[3].Add(FVector2D(Win.Windows, Top));
            }
        };
        auto Walls = [&](const std::vector<Eigen::Vector2d>& Ring) {
            // Its sides: edges that run on in a line (within 10 degrees) are one, with its windows from corner to corner.
            const int32 NK = int32(Ring.size());
            auto Edge = [&](int32 K) -> Eigen::Vector2d { return Ring[(K + 1) % NK] - Ring[K % NK]; };
            auto Corner = [&](int32 K) {  // at the start of edge K
                const Eigen::Vector2d A = Edge(K + NK - 1), C = Edge(K);
                return A.x() * C.x() + A.y() * C.y() < 0.985 * A.norm() * C.norm();
            };
            int32 First = 0;
            while (First < NK && !Corner(First)) ++First;
            if (First == NK) First = 0;  // (a round one)
            for (int32 K = First; K < First + NK;) {
                int32 End = K + 1;
                double Len = Edge(K).norm();
                while (End < First + NK && !Corner(End)) Len += Edge(End++).norm();
                const DestructFront::FWallPattern Win =
                    Code ? DestructFront::WallOf(Pat, Len, Ring[End % NK] - Ring[K % NK]) : DestructFront::FWallPattern();
                double T = 0;
                for (; K < End; ++K) {
                    const Eigen::Vector2d P = Ring[K % NK], Q = Ring[(K + 1) % NK];
                    const double L = (Q - P).norm();
                    if (L < 1e-3) continue;
                    // Along the edge from S0 to S1 metres, from Lo to Hi. The ground storey is another height: its windows
                    // in a piece of their own (on every side, so that the pieces' corners meet).
                    auto Piece = [&](double S0, double S1, double Lo, double Hi) {
                        const Eigen::Vector2d A = P + (Q - P) * (S0 / L), E = P + (Q - P) * (S1 / L);
                        if (Code != 0 && Lo < ZSplit - 0.01 && Hi > ZSplit + 0.01) {
                            Quad(A, E, Lo, ZSplit, T + S0, T + S1, Win, Pat.Ground);
                            Quad(A, E, ZSplit, Hi, T + S0, T + S1, Win, Pat.Typical);
                        } else {
                            Quad(A, E, Lo, Hi, T + S0, T + S1, Win, Lo < ZSplit - 0.01 ? Pat.Ground : Pat.Typical);
                        }
                    };
                    if (Code == 0 || PartsOf[I].Num() < 2) Piece(0, L, Z0, Z1);
                    else VisiblePieces(B, Map->parts, PartsOf[I], Self, P, Q, Z0, Z1, Piece);
                    T += L;
                }
            }
        };
        Walls(Shape.outer);
        for (const auto& H : Shape.holes) Walls(H);
        if (!Triangulate(Shape, 0.0, Verts, Tris)) {
            bOk = false;
            return;
        }
        const FVector Up(0, 0, 1), Down(0, 0, -1);
        for (const UE::Geometry::FIndex3i& T : Tris) {
            const FVector2D &A = Verts[T.A], &Bv = Verts[T.B], &C = Verts[T.C];
            FCityMeshes::Tri(Roof, bFlip, ToWorld(A.X, A.Y, Z1), ToWorld(Bv.X, Bv.Y, Z1), ToWorld(C.X, C.Y, Z1), Up, Up, Up);
            if (bSoffit)
                FCityMeshes::Tri(W, bFlip, ToWorld(A.X, A.Y, Z0), ToWorld(C.X, C.Y, Z0), ToWorld(Bv.X, Bv.Y, Z0), Down, Down, Down);
        }
    };
    const double H = DrawHeight(B);
    const int32 L = FacadeLook(Pat.Front);
    // Walls go a metre into the ground, so a footprint on a slope has no gap under its high side.
    const double Base = B.groundZ - 1.0;
    if (PartsOf[I].Num() == 0) {
        Polygon Shape;
        Shape.outer = B.outer;
        Shape.holes = B.holes;
        Prism(Shape, Base, B.groundZ + H, false, L);
    } else {
        for (int32 P : PartsOf[I]) {
            const BuildingPart& Part = Map->parts[P];
            const bool bRaised = Part.minHeight > 0.5;
            Prism(Part.shape, bRaised ? B.groundZ + Part.minHeight : Base, B.groundZ + Part.height, bRaised, L, P);
        }
    }
    return bOk;
}

void ADestructCity::BuildBuildings() {
    const int32 NB = int32(Map->buildings.size());
    PartsOf.Reset();
    PartsOf.SetNum(NB);
    for (int32 I = 0; I < int32(Map->parts.size()); ++I)
        if (PartsOf.IsValidIndex(int32(Map->parts[I].building))) PartsOf[Map->parts[I].building].Add(I);
    BuildingTile.Init(INDEX_NONE, NB);
    BuildingBox.Init(FBox2D(ForceInit), NB);
    TileBuildings.Reset();
    TileBuildings.SetNum(TilesX * TilesY);
    const double T0 = FPlatformTime::Seconds();
    Patterns = MakeShared<FCityPatterns>();
    Patterns->Of.SetNum(NB);
    ParallelFor(NB, [&](int32 I) {
        if (Map->buildings[I].outer.size() >= 3) Patterns->Of[I] = DestructFront::PatternOf(Map->buildings[I]);
    });
    UE_LOG(LogDestructCity, Log, TEXT("city: fronts of %d buildings worked out in %.0f ms"), NB, (FPlatformTime::Seconds() - T0) * 1000.0);
    int32 Failed = 0;
    for (int32 I = 0; I < NB; ++I) {
        const BuildingRecord& B = Map->buildings[I];
        if (B.outer.size() < 3) continue;
        Eigen::Vector2d C(0, 0);
        for (const auto& P : B.outer) C += P / double(B.outer.size());
        if (!Rect.IsInside(FVector2D(C.x(), C.y()))) continue;
        const int32 Tile = Meshes->TileOf(Rect, C.x(), C.y());
        BuildingTile[I] = Tile;
        TileBuildings[Tile].Add(I);
        FBox2D Box(ForceInit);
        for (const auto& P : B.outer) Box += FVector2D(P.x(), P.y());
        BuildingBox[I] = Box;
        for (int32 GX = FMath::FloorToInt(Box.Min.X / kCell); GX <= FMath::FloorToInt(Box.Max.X / kCell); ++GX)
            for (int32 GY = FMath::FloorToInt(Box.Min.Y / kCell); GY <= FMath::FloorToInt(Box.Max.Y / kCell); ++GY)
                Live->Cells.FindOrAdd(FIntPoint(GX, GY)).Add(I);
        if (!AddMassing(I, Meshes->Massing[Tile])) ++Failed;
    }
    if (Failed) UE_LOG(LogDestructCity, Warning, TEXT("%d roofs couldn't be triangulated"), Failed);
}

UDestructCityMesh* ADestructCity::MakeTileMesh(TMap<int32, FCityBuf>& Bufs, bool bSolid, int32& Sections, int32& Triangles,
                                               TArray<int32>* SectionLooks) {
    UDestructCityMesh* C = NewObject<UDestructCityMesh>(this);
    C->bUseAsyncCooking = false;  // the player stands on it at once
    C->bUseComplexAsSimpleCollision = true;
    C->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
    C->SetCastShadow(bSolid);
    C->SetupAttachment(RootComponent);
    C->RegisterComponent();
    FillTileMesh(C, Bufs, bSolid, Sections, Triangles, SectionLooks);
    Tiles.Add(C);
    return C;
}

void ADestructCity::FillTileMesh(UProceduralMeshComponent* C, TMap<int32, FCityBuf>& Bufs, bool bSolid, int32& Sections,
                                 int32& Triangles, TArray<int32>* SectionLooks) {
    int32 Section = 0;
    for (TPair<int32, FCityBuf>& KV : Bufs) {
        FCityBuf& B = KV.Value;
        if (B.T.Num() == 0) continue;
        if (SectionLooks) SectionLooks->Add(KV.Key);
        // Without collision here: each section made with it would cook the whole component's collision again.
        if (B.Front[0].Num() && FrontMaterial) {
            for (TArray<FVector2D>& F : B.Front) F.SetNumZeroed(B.V.Num());
            C->CreateMeshSection(Section, B.V, B.T, B.N, B.Front[0], B.Front[1], B.Front[2], B.Front[3], TArray<FColor>(), TArray<FProcMeshTangent>(), false);
        } else {
            C->CreateMeshSection(Section, B.V, B.T, B.N, B.UV, TArray<FColor>(), TArray<FProcMeshTangent>(), false);
        }
        C->SetMaterial(Section, Look(KV.Key));
        ++Section;
        Triangles += B.T.Num() / 3;
    }
    if (bSolid) {
        for (int32 I = 0; I < Section; ++I) C->GetProcMeshSection(I)->bEnableCollision = true;
        C->ClearCollisionConvexMeshes();  // cooks the sections' collision, once
    } else {
        C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    }
    Sections += Section;
}

// --- Markings: lane lines and crossings, painted where the roadbed is -------------------------------------------

void ADestructCity::BuildMarkings() {
    const Terrain& Ter = Map->terrain;
    FPolygonGrid Road;
    for (const Area& A : Map->areas)
        if (A.kind == Roadbed) Road.Add(A.shape);
    // Intersections: points that two or more roads share.
    TMap<FIntPoint, int32> Shared;
    for (const Line& L : Map->lines) {
        if (!isVehicleRoad(L.kind) || (L.flags & Tunnel)) continue;
        TSet<FIntPoint> Mine;
        for (const auto& P : L.points) Mine.Add(FIntPoint(FMath::RoundToInt(P.x() * 100), FMath::RoundToInt(P.y() * 100)));
        for (const FIntPoint& K : Mine) ++Shared.FindOrAdd(K);
    }
    TArray<FVector2D> Junctions;
    for (const TPair<FIntPoint, int32>& KV : Shared)
        if (KV.Value >= 2) Junctions.Add(FVector2D(KV.Key.X, KV.Key.Y) / 100.0);
    auto NearJunction = [&](const FVector2D& P, double R) {
        for (const FVector2D& J : Junctions)
            if (FVector2D::DistSquared(P, J) < R * R) return true;
        return false;
    };
    // A flat rectangle of paint: centre, direction along it, length, width.
    const FVector Up(0, 0, 1);
    auto Paint = [&](int32 L, const FVector2D& C, const FVector2D& U, double Len, double Wid) {
        if (!Rect.IsInside(C) || !Road.Contains(C.X, C.Y)) return;
        const FVector2D V(-U.Y, U.X);
        const FVector2D P[4] = {C - U * Len * 0.5 - V * Wid * 0.5, C + U * Len * 0.5 - V * Wid * 0.5,
                                C + U * Len * 0.5 + V * Wid * 0.5, C - U * Len * 0.5 + V * Wid * 0.5};
        FVector W[4];
        for (int32 K = 0; K < 4; ++K) W[K] = ToWorld(P[K].X, P[K].Y, Ter.height(P[K].X, P[K].Y) + 0.012);
        FCityMeshes::FBuf& B = Meshes->Markings[Meshes->TileOf(Rect, C.X, C.Y)].FindOrAdd(L);
        FCityMeshes::Tri(B, Meshes->bFlip, W[0], W[1], W[2], Up, Up, Up);
        FCityMeshes::Tri(B, Meshes->bFlip, W[0], W[2], W[3], Up, Up, Up);
    };
    // Walks a polyline offset sideways by Off, calling F(point, direction) every Step m from Start.
    auto Walk = [](const std::vector<Eigen::Vector2d>& Pts, double Off, double Start, double Step, auto F) {
        double S = 0, Next = Start;
        for (size_t I = 0; I + 1 < Pts.size(); ++I) {
            const FVector2D A(Pts[I].x(), Pts[I].y()), B(Pts[I + 1].x(), Pts[I + 1].y());
            const double Len = FVector2D::Distance(A, B);
            if (Len < 1e-6) continue;
            const FVector2D U = (B - A) / Len, N(-U.Y, U.X);
            while (Next <= S + Len) {
                F(A + U * (Next - S) + N * Off, U);
                Next += Step;
            }
            S += Len;
        }
    };
    int32 Dashes = 0, Bars = 0;
    for (const Line& L : Map->lines) {
        if (L.flags & Tunnel) continue;
        if (isVehicleRoad(L.kind) && L.lanes >= 2) {
            // NYC lane lines: 10 ft dashes with 30 ft gaps, 4-6 in wide; lanes about 3.2 m.
            const double W = L.width > 0 ? L.width : L.lanes * 3.2;
            const double LaneW = W / L.lanes;
            TArray<TPair<double, int32>> Offsets;  // offset, look (white dashed or yellow solid)
            if (L.flags & OneWay) {
                for (int32 K = 1; K < L.lanes; ++K) Offsets.Add({-W / 2 + K * LaneW, LMarkWhite});
            } else {
                Offsets.Add({-0.1, LMarkYellow});
                Offsets.Add({0.1, LMarkYellow});
                for (int32 K = 1; K < L.lanes / 2; ++K) {
                    Offsets.Add({K * LaneW, LMarkWhite});
                    Offsets.Add({-K * LaneW, LMarkWhite});
                }
            }
            for (const TPair<double, int32>& O : Offsets) {
                const bool bSolid = O.Value == LMarkYellow;
                Walk(L.points, O.Key, bSolid ? 0.75 : 1.5, bSolid ? 1.5 : 12.2, [&](const FVector2D& P, const FVector2D& U) {
                    if (NearJunction(P, 10.0)) return;
                    Paint(O.Value, P, U, bSolid ? 1.5 : 3.05, 0.12);
                    ++Dashes;
                });
            }
        } else if ((L.flags & Crossing) && !isVehicleRoad(L.kind)) {
            // Continental crosswalk: bars 0.6 m wide and 3 m long, along the traffic, 0.6 m apart.
            Walk(L.points, 0.0, 0.3, 1.2, [&](const FVector2D& P, const FVector2D& U) {
                Paint(LMarkWhite, P, FVector2D(-U.Y, U.X), 3.0, 0.6);
                ++Bars;
            });
        }
    }
    UE_LOG(LogDestructCity, Log, TEXT("markings: %d lane-line pieces, %d crossing bars, %d junctions"), Dashes, Bars, Junctions.Num());
}

// --- Props: instanced shapes ---------------------------------------------------------------------------------------

void ADestructCity::BuildProps() {
    // Instanced meshes, one per shape, every prop built from them; colours as M_Structure's per-instance data. The
    // parts one bumps into (trunks, poles, hydrants, bins, bollards, bench seats, car bodies) are in solid ones, with
    // collision; crowns, wheels, cabins and lamp and signal heads aren't.
    struct FShape {
        UInstancedStaticMeshComponent* C = nullptr;
        FBox Bounds;
    };
    auto MakeShape = [this](UStaticMesh* Mesh) {
        FShape S;
        S.C = NewObject<UInstancedStaticMeshComponent>(this);
        S.C->SetStaticMesh(Mesh);
        S.C->SetMaterial(0, BaseMaterial);
        S.C->NumCustomDataFloats = 5;
        S.C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        S.C->SetCanEverAffectNavigation(false);
        S.C->SetupAttachment(RootComponent);
        S.C->RegisterComponent();
        S.Bounds = Mesh->GetBoundingBox();
        Props.Add(S.C);
        return S;
    };
    FShape Box = MakeShape(Cube), Cyl = MakeShape(Cylinder), Ball = MakeShape(Sphere);
    FShape SolidBox = MakeShape(Cube), SolidCyl = MakeShape(Cylinder);
    // A shape filling a box: centre (map-local m, z NAVD88), size along its own x, y, z (m), turned Yaw about z.
    auto Put = [this](FShape& S, const FVector& Centre, const FVector& Size, double Yaw, const FCityLook& Look,
                      const FRotator& Extra = FRotator::ZeroRotator) {
        const FVector Ext = S.Bounds.GetSize();
        const FVector Scale(Size.X * 100.0 / FMath::Max(Ext.X, 1.0), Size.Y * 100.0 / FMath::Max(Ext.Y, 1.0),
                            Size.Z * 100.0 / FMath::Max(Ext.Z, 1.0));
        const FQuat Q = FRotator(0, -FMath::RadiansToDegrees(Yaw), 0).Quaternion() * Extra.Quaternion();
        const FVector At = ToWorld(Centre.X, Centre.Y, Centre.Z) - Q.RotateVector(S.Bounds.GetCenter() * Scale);
        const int32 I = S.C->AddInstance(FTransform(Q, At, Scale), true);
        const float Data[5] = {Look.R, Look.G, Look.B, Look.Metallic, Look.Roughness};
        S.C->SetCustomData(I, MakeArrayView(Data, 5), false);
    };
    auto Offset = [](double X, double Y, double Yaw, double Fwd, double Side) {
        return FVector2D(X + Fwd * FMath::Cos(Yaw) - Side * FMath::Sin(Yaw), Y + Fwd * FMath::Sin(Yaw) + Side * FMath::Cos(Yaw));
    };
    const FCityLook Bark{0.10f, 0.08f, 0.06f, 0.f, 0.9f}, PoleGrey{0.12f, 0.13f, 0.13f, 0.4f, 0.5f};
    const FCityLook Dark{0.03f, 0.03f, 0.03f, 0.f, 0.6f}, Tyre{0.02f, 0.02f, 0.02f, 0.f, 0.9f};
    const FCityLook CarGlass{0.02f, 0.025f, 0.03f, 0.3f, 0.08f}, Steel{0.45f, 0.46f, 0.47f, 0.7f, 0.35f};
    const FCityLook HydrantRed{0.40f, 0.03f, 0.02f, 0.f, 0.5f}, BinGreen{0.03f, 0.08f, 0.04f, 0.f, 0.6f};
    const FCityLook LampHead{0.6f, 0.6f, 0.55f, 0.f, 0.4f}, Wood{0.25f, 0.14f, 0.06f, 0.f, 0.7f};
    // Car paints, roughly as common on New York streets (a tenth of them yellow cabs).
    const FCityLook Paints[8] = {{0.70f, 0.70f, 0.70f, 0.5f, 0.3f}, {0.02f, 0.02f, 0.02f, 0.5f, 0.3f},
                                 {0.35f, 0.36f, 0.37f, 0.8f, 0.3f}, {0.12f, 0.12f, 0.13f, 0.6f, 0.3f},
                                 {0.03f, 0.05f, 0.15f, 0.5f, 0.3f}, {0.35f, 0.02f, 0.02f, 0.5f, 0.3f},
                                 {0.65f, 0.45f, 0.02f, 0.3f, 0.35f}, {0.20f, 0.20f, 0.19f, 0.6f, 0.3f}};
    int32 N = 0;
    for (const Prop& P : Map->props) {
        if (!Rect.IsInside(FVector2D(P.x, P.y))) continue;
        const uint32 Hash = uint32(int64(P.x * 997.0) * 73856093 ^ int64(P.y * 991.0) * 19349663);
        const double Z = P.z;
        switch (P.kind) {
            case Tree: {
                const double H = FMath::Max(P.size, 3.0);
                const double Trunk = FMath::Clamp(0.022 * H, 0.12, 0.7);
                Put(SolidCyl, FVector(P.x, P.y, Z + 0.25 * H), FVector(Trunk, Trunk, 0.5 * H), 0, Bark);
                const float G = 0.85f + 0.3f * float(Hash % 100) / 100.f;
                const FCityLook Leaf{0.05f * G, 0.11f * G, 0.035f * G, 0.f, 0.85f};
                const double Crown = 0.55 * H;
                Put(Ball, FVector(P.x, P.y, Z + 0.62 * H), FVector(Crown, Crown, 0.75 * Crown), P.yaw, Leaf);
                const FVector2D O = Offset(P.x, P.y, P.yaw, 0.15 * H, 0.0);
                Put(Ball, FVector(O.X, O.Y, Z + 0.75 * H), FVector(0.7 * Crown, 0.7 * Crown, 0.55 * Crown), P.yaw, Leaf);
                break;
            }
            case Lamp:
                Put(SolidCyl, FVector(P.x, P.y, Z + P.size / 2), FVector(0.16, 0.16, P.size), 0, PoleGrey);
                Put(Box, FVector(P.x, P.y, Z + P.size + 0.08), FVector(0.7, 0.32, 0.16), P.yaw, LampHead);
                break;
            case Hydrant:
                Put(SolidCyl, FVector(P.x, P.y, Z + 0.3), FVector(0.26, 0.26, 0.6), 0, Steel);
                Put(Cyl, FVector(P.x, P.y, Z + 0.66), FVector(0.2, 0.2, 0.12), 0, HydrantRed);
                Put(Cyl, FVector(P.x, P.y, Z + 0.42), FVector(0.14, 0.14, 0.5), 0, HydrantRed, FRotator(0, 0, 90));
                break;
            case Bench:
                Put(Box, FVector(P.x, P.y, Z + 0.45), FVector(1.8, 0.45, 0.06), P.yaw, Wood);
                Put(Box, FVector(Offset(P.x, P.y, P.yaw, 0, -0.22).X, Offset(P.x, P.y, P.yaw, 0, -0.22).Y, Z + 0.72),
                    FVector(1.8, 0.05, 0.4), P.yaw, Wood);
                Put(SolidBox, FVector(P.x, P.y, Z + 0.22), FVector(1.6, 0.4, 0.44), P.yaw, Dark);
                break;
            case Signal: {
                Put(SolidCyl, FVector(P.x, P.y, Z + P.size / 2), FVector(0.2, 0.2, P.size), 0, PoleGrey);
                const FVector2D H = Offset(P.x, P.y, P.yaw, 0.3, 0.0);
                Put(Box, FVector(H.X, H.Y, Z + P.size - 0.6), FVector(0.3, 0.35, 1.0), P.yaw, Dark);
                Put(Box, FVector(P.x, P.y, Z + 2.6), FVector(0.25, 0.3, 0.3), P.yaw, Dark);  // pedestrian signal
                break;
            }
            case ParkedCar: {
                const double L = P.size;
                const FCityLook& Paint = Paints[Hash % 10 < 1 ? 6 : (Hash >> 4) % 8 == 6 ? 0 : (Hash >> 4) % 8];
                Put(SolidBox, FVector(P.x, P.y, Z + 0.72), FVector(L, 1.82, 0.72), P.yaw, Paint);
                const FVector2D Cab = Offset(P.x, P.y, P.yaw, -0.05 * L, 0);
                Put(Box, FVector(Cab.X, Cab.Y, Z + 1.3), FVector(0.52 * L, 1.62, 0.5), P.yaw, CarGlass);
                for (int32 W = 0; W < 4; ++W) {
                    const FVector2D At = Offset(P.x, P.y, P.yaw, (W < 2 ? 0.33 : -0.33) * L, W % 2 ? 0.8 : -0.8);
                    Put(Cyl, FVector(At.X, At.Y, Z + 0.33), FVector(0.66, 0.66, 0.22), P.yaw, Tyre, FRotator(0, 0, 90));
                }
                break;
            }
            case Bin:
                Put(SolidCyl, FVector(P.x, P.y, Z + 0.45), FVector(0.6, 0.6, 0.9), 0, BinGreen);
                break;
            case Bollard:
                Put(SolidCyl, FVector(P.x, P.y, Z + 0.45), FVector(0.25, 0.25, 0.9), 0, PoleGrey);
                break;
            default:
                continue;
        }
        ++N;
    }
    for (UInstancedStaticMeshComponent* C : Props) C->MarkRenderStateDirty();
    // The solid parts' bodies, all made at once now that the instances are in (one each).
    for (FShape* S : {&SolidBox, &SolidCyl}) {
        S->C->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
        S->C->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    }
    const int32 Solid = SolidBox.C->GetInstanceCount() + SolidCyl.C->GetInstanceCount();
    UE_LOG(LogDestructCity, Log, TEXT("props: %d placed, %d instances, %d of them solid"), N,
           Box.C->GetInstanceCount() + Cyl.C->GetInstanceCount() + Ball.C->GetInstanceCount() + Solid, Solid);
}

// --- Sky and the player's start ----------------------------------------------------------------------------------

void ADestructCity::SpawnSky() {
    UWorld* W = GetWorld();
    FActorSpawnParameters P;
    P.Owner = this;
    // The sun of a clear mid-afternoon in early summer: from the south-west, 50 degrees up, 75 000 lux (as on the test
    // block); the light travels toward the north-east (world -Y is north).
    const double Az = FMath::DegreesToRadians(230.0);  // where the sun is, clockwise from north
    // Its light travels the other way: east -sin(Az), north -cos(Az); world X is east and Y south.
    const FVector WorldDir(-FMath::Sin(Az), FMath::Cos(Az), 0.0);
    const FRotator SunRot(-50.0, WorldDir.Rotation().Yaw, 0.0);
    if (ADirectionalLight* Sun = W->SpawnActor<ADirectionalLight>(FVector(0, 0, 50000), SunRot, P)) {
        Sun->GetRootComponent()->SetMobility(EComponentMobility::Movable);
        if (UDirectionalLightComponent* L = Cast<UDirectionalLightComponent>(Sun->GetLightComponent())) {
            L->SetIntensity(75000.f);
            L->SetAtmosphereSunLight(true);
        }
    }
    W->SpawnActor<ASkyAtmosphere>(FVector::ZeroVector, FRotator::ZeroRotator, P);
    if (ASkyLight* Sky = W->SpawnActor<ASkyLight>(FVector(0, 0, 50000), FRotator::ZeroRotator, P)) {
        Sky->GetRootComponent()->SetMobility(EComponentMobility::Movable);
        Sky->GetLightComponent()->SetRealTimeCapture(true);
        Sky->GetLightComponent()->RecaptureSky();
    }
    if (AExponentialHeightFog* Fog = W->SpawnActor<AExponentialHeightFog>(FVector::ZeroVector, FRotator::ZeroRotator, P))
        Fog->GetComponent()->SetFogDensity(0.01f);
    if (APostProcessVolume* PP = W->SpawnActor<APostProcessVolume>(FVector::ZeroVector, FRotator::ZeroRotator, P)) PP->bUnbound = true;
}

void ADestructCity::SpawnPlayerStart() {
    FActorSpawnParameters P;
    P.Owner = this;
    P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    // The map's start only: the game mode picks at random among the level's starts (the Entry level has its own).
    for (TActorIterator<APlayerStart> It(GetWorld()); It; ++It) It->Destroy();
    const double Z = GroundZ(Spawn.X, Spawn.Y) + 0.15 + 1.0;
    GetWorld()->SpawnActor<APlayerStart>(ToWorld(Spawn.X, Spawn.Y, Z), FRotator(0, -FMath::RadiansToDegrees(SpawnYaw), 0), P);
}

// --- Breakable buildings: archetype structures swapped in for the massing -----------------------------------------

using dc::structure::ArchetypeBuilding;
using EState = FCityLive::EState;

int32 ADestructCity::BuildingAt(double X, double Y) const {
    if (!Map || !Live) return INDEX_NONE;
    if (const TArray<int32>* C = Live->Cells.Find(FIntPoint(FMath::FloorToInt(X / kCell), FMath::FloorToInt(Y / kCell))))
        for (const int32 I : *C) {
            const BuildingRecord& B = Map->buildings[I];
            if (!BuildingBox[I].IsInside(FVector2D(X, Y)) || !InRing(B.outer, X, Y)) continue;
            bool bInHole = false;
            for (const auto& H : B.holes) bInHole |= InRing(H, X, Y);
            if (!bInHole) return I;
        }
    return INDEX_NONE;
}

int32 ADestructCity::LiveCount() const { return Live ? Live->Count(EState::Live) : 0; }

bool ADestructCity::IsDesigning() const {
    if (!Live) return false;
    // Queued ones count when the live limit lets them start (at the next scan, as UpdateLive starts them); others may
    // wait for it as long as the player stays.
    const int32 MaxLive = FMath::Max(1, CVarMaxLive.GetValueOnGameThread());
    const int32 Busy = Live->Count(EState::Live) + Live->Count(EState::Designing) + Live->Count(EState::Ready);
    for (const auto& KV : Live->Entries) {
        const FCityLive::FEntry& E = KV.Value;
        if (E.State == EState::Designing || E.State == EState::Ready) return true;
        if (E.State == EState::Queued && (E.bHeld || Busy < MaxLive || (E.bUrgent && Busy < 2 * MaxLive))) return true;
    }
    for (const auto& KV : Live->Ground)  // and their ground
        if (KV.Value.Running || KV.Value.Want != KV.Value.Done) return true;
    return false;
}

int32 ADestructCity::MembersDamaged(int32 I) const {
    const FCityLive::FEntry* E = Live ? Live->Entries.Find(I) : nullptr;
    const ADestructBuilding* B = E ? E->Actor.Get() : nullptr;
    if (!B) return 0;
    int32 N = 0;
    for (int32 M = 0, NM = B->NumMembers(); M < NM; ++M) N += B->IsMemberGone(M) || B->MemberRemaining(M) < 0.999;
    return N;
}

namespace {
// Buildings whose footprint bounds come within R of a box, with that distance.
void BuildingsNear(const FCityLive& L, const TArray<FBox2D>& Boxes, const FBox2D& Box, double R, TMap<int32, double>& Out) {
    const FBox2D Q = Box.ExpandBy(R);
    for (int32 GX = FMath::FloorToInt(Q.Min.X / kCell); GX <= FMath::FloorToInt(Q.Max.X / kCell); ++GX)
        for (int32 GY = FMath::FloorToInt(Q.Min.Y / kCell); GY <= FMath::FloorToInt(Q.Max.Y / kCell); ++GY)
            if (const TArray<int32>* C = L.Cells.Find(FIntPoint(GX, GY)))
                for (const int32 I : *C) {
                    const FBox2D& B = Boxes[I];
                    const double DX = FMath::Max3(B.Min.X - Box.Max.X, 0.0, Box.Min.X - B.Max.X);
                    const double DY = FMath::Max3(B.Min.Y - Box.Max.Y, 0.0, Box.Min.Y - B.Max.Y);
                    const double D = FMath::Sqrt(DX * DX + DY * DY);
                    if (D > R) continue;
                    double& Best = Out.FindOrAdd(I, D);
                    Best = FMath::Min(Best, D);
                }
}
}  // namespace

void ADestructCity::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    if (Map && Live && GetWorld() && GetWorld()->IsGameWorld()) {
        UpdateLive(GetWorld()->GetTimeSeconds());
        PumpGround();
    }
}

void ADestructCity::EndPlay(const EEndPlayReason::Type Reason) {
    // Designs still running finish on their own threads; nothing waits for them (432 Park takes tens of seconds).
    // Ground jobs read the city's own data, so they are waited for (a few ms).
    if (Live)
        for (auto& KV : Live->Ground)
            if (KV.Value.Running) KV.Value.Future.Wait();
    Live.Reset();
    Super::EndPlay(Reason);
}

void ADestructCity::UpdateLive(double Now) {
    FCityLive& L = *Live;
    // Designs done on their threads.
    for (auto& KV : L.Entries) {
        FCityLive::FEntry& E = KV.Value;
        if (E.State != EState::Designing || !E.Future.IsReady()) continue;
        E.Design = E.Future.Get().Design;
        E.Frame = E.Future.Get().Frame;
        E.Facade = E.Future.Get().Facade;
        E.Future = {};
        --L.InFlight;
        E.DesignSeconds = FPlatformTime::Seconds() - E.QueuedAt;
        const BuildingRecord& R = Map->buildings[KV.Key];
        if (!E.Design || !E.Frame || E.Design->model.members.empty() || E.Design->designUtilisation <= 0) {
            UE_LOG(LogDestructCity, Warning, TEXT("city: building %d (record %u) has no archetype structure, it stays massing: %s"),
                   KV.Key, R.id, E.Design ? UTF8_TO_TCHAR(E.Design->summary.c_str()) : TEXT("no design"));
            E.Design.Reset();
            E.bFailed = true;
            E.State = EState::Massing;
            ++L.Failures;
            continue;
        }
        ++L.Designs;
        L.DesignSecondsMax = FMath::Max(L.DesignSecondsMax, E.DesignSeconds);
        E.State = EState::Ready;
    }
    // One swap a frame, the most wanted first: each spawns a frame and rebuilds a tile's massing.
    {
        const bool bSwaps = CVarBreakable.GetValueOnGameThread() != 0;
        int32 Best = INDEX_NONE;
        double BestWant = 1e30;
        for (auto& KV : L.Entries) {
            FCityLive::FEntry& E = KV.Value;
            if (E.State != EState::Ready) continue;
            if (!E.bHeld && ((!E.bUrgent && Now - E.LastWanted > 2.0) || !bSwaps)) {
                // The player went away first, or breakable buildings were turned off: the design is kept for next time.
                E.State = EState::Massing;
                continue;
            }
            const double W = E.bHeld ? -1.0 : E.Want;
            if (Best == INDEX_NONE || W < BestWant) {
                Best = KV.Key;
                BestWant = W;
            }
        }
        if (Best != INDEX_NONE) GoLive(Best);
    }
    // Buildings whose actor went (destroyed by something else) are massing again.
    {
        TArray<int32> Gone;
        for (auto& KV : L.Entries)
            if (KV.Value.State == EState::Live && !KV.Value.Actor.IsValid()) Gone.Add(KV.Key);
        for (const int32 I : Gone) BackToMassing(I);
    }

    if (Now < L.NextScan) return;
    L.NextScan = Now + 0.25;
    // Off, nothing wants buildings live but scripts: untouched ones go back to massing.
    const bool bOn = CVarBreakable.GetValueOnGameThread() != 0;
    UWorld* World = GetWorld();
    APawn* Pawn = UGameplayStatics::GetPlayerPawn(World, 0);
    // What wants buildings live, with a priority (m, lowest first).
    TMap<int32, double> Wanted;
    TSet<int32> Urgent;
    if (Pawn && bOn) {
        const FVector2D P = MapOf(Pawn->GetActorLocation());
        BuildingsNear(L, BuildingBox, FBox2D(P, P), CVarLiveRadius.GetValueOnGameThread(), Wanted);
        AddDebrisGround(FBox2D(P, P).ExpandBy(150.0));  // what the player knocks loose lands on the street
    }
    // The building the player aims at, as far as a tool reaches: its massing, or the frame of a live one (which only
    // the debris world's boxes stand for), whichever is nearer.
    if (APlayerController* PC = bOn ? World->GetFirstPlayerController() : nullptr) {
        FVector Eye;
        FRotator Rot;
        PC->GetPlayerViewPoint(Eye, Rot);
        const FVector End = Eye + Rot.Vector() * kAimRange * 100.0;
        FHitResult Hit;
        FCollisionQueryParams Q(SCENE_QUERY_STAT(CityAim), false, Pawn);
        int32 Aimed = INDEX_NONE;
        double Dist = 1e30;
        if (World->LineTraceSingleByChannel(Hit, Eye, End, ECC_Visibility, Q)) {
            Dist = Hit.Distance;
            if (MassingTiles.Contains(Cast<UProceduralMeshComponent>(Hit.GetComponent()))) {
                const FVector2D M = MapOf(Hit.ImpactPoint - Hit.ImpactNormal * 50.0);
                Aimed = BuildingAt(M.X, M.Y);
            }
        }
        ADestructDebris::FStructureHit S;
        if (ADestructDebris* D = ADestructDebris::Get(World); D && D->TraceStructure(Eye, End, S) && S.Distance < Dist)
            for (const auto& KV : L.Entries)
                if (KV.Value.State == EState::Live && KV.Value.Actor == S.Building) Aimed = KV.Key;
        if (Aimed != INDEX_NONE) {
            double& W = Wanted.FindOrAdd(Aimed, 0.0);
            W = 0.0;
        }
    }
    // A building coming down: everything its debris may reach (three quarters of its height, at least 15 m: a
    // progressive collapse spreads its rubble about half its height round it) goes live now.
    for (auto& KV : L.Entries) {
        const ADestructBuilding* B = KV.Value.Actor.Get();
        if (!bOn || KV.Value.State != EState::Live || !B || B->IsAtRest() || MembersDamaged(KV.Key) == 0) continue;
        TMap<int32, double> Near;
        BuildingsNear(L, BuildingBox, BuildingBox[KV.Key], FMath::Max(15.0, 0.75 * DrawHeight(Map->buildings[KV.Key])), Near);
        for (const auto& N : Near) {
            double& W = Wanted.FindOrAdd(N.Key, -0.5);
            W = FMath::Min(W, -0.5);
            Urgent.Add(N.Key);
        }
    }
    for (auto& KV : L.Entries) {
        KV.Value.Want = KV.Value.bHeld ? -1.0 : 1e30;
        KV.Value.bUrgent = false;
    }
    for (const auto& W : Wanted) {
        FCityLive::FEntry& E = L.Entries.FindOrAdd(W.Key);
        E.LastWanted = Now;
        E.Want = FMath::Min(E.Want, W.Value);
        E.bUrgent = Urgent.Contains(W.Key);
    }
    // Wanted ones not yet designed are queued; queued ones no longer wanted are dropped.
    for (auto& KV : L.Entries) {
        FCityLive::FEntry& E = KV.Value;
        const bool bWanted = E.bHeld || Now - E.LastWanted < 0.01;
        if (E.State == EState::Massing && bWanted && !E.bFailed) {
            E.State = E.Design && E.Frame ? EState::Ready : EState::Queued;
            E.QueuedAt = FPlatformTime::Seconds();
        } else if (E.State == EState::Queued && !bWanted && Now - E.LastWanted > 2.0) {
            E.State = EState::Massing;
        }
    }
    // Untouched buildings at rest that nothing has wanted for a while go back to massing.
    {
        TArray<int32> Back;
        for (auto& KV : L.Entries) {
            const FCityLive::FEntry& E = KV.Value;
            const ADestructBuilding* B = E.Actor.Get();
            if (E.State == EState::Live && !E.bHeld && (!bOn || Now - E.LastWanted > kForget) && B && B->IsAtRest() &&
                MembersDamaged(KV.Key) == 0)
                Back.Add(KV.Key);
        }
        for (const int32 I : Back) BackToMassing(I);
    }
    // New designs, the most wanted first, while the live limit allows.
    const int32 MaxLive = FMath::Max(1, CVarMaxLive.GetValueOnGameThread());
    const int32 Threads = FMath::Max(1, CVarDesignThreads.GetValueOnGameThread());
    while (L.InFlight < Threads) {
        int32 Best = INDEX_NONE;
        double BestWant = 1e30;
        for (auto& KV : L.Entries)
            if (KV.Value.State == EState::Queued && (Best == INDEX_NONE || KV.Value.Want < BestWant)) {
                Best = KV.Key;
                BestWant = KV.Value.Want;
            }
        if (Best == INDEX_NONE) break;
        FCityLive::FEntry& E = L.Entries[Best];
        const int32 Busy = L.Count(EState::Live) + L.Count(EState::Designing) + L.Count(EState::Ready);
        if (Busy >= MaxLive && !E.bHeld && !(E.bUrgent && Busy < 2 * MaxLive)) break;
        BuildingRecord R = Map->buildings[Best];
        R.groundZ -= OriginZ;  // the designer's origin is where ToUE puts it: world z = 0 at OriginZ
        // The design (unless one was made before) and its frame set up, both off the game thread: the frame's static
        // solve and first 0.2 s are most of what spawning a building costs.
        // Its facade is laid out there too, with no windows where a neighbour stands (copies: the thread may outlive the city).
        DestructFront::FNearby Around;
        const bool bFacade = CVarFacades.GetValueOnGameThread() != 0;
        if (bFacade) {
            TMap<int32, double> Near;
            BuildingsNear(L, BuildingBox, BuildingBox[Best], 10.0, Near);
            for (const auto& N : Near)
                if (N.Key != Best) {
                    const BuildingRecord& O = Map->buildings[N.Key];
                    Around.Add({O.outer, O.groundZ + DrawHeight(O) - Map->buildings[Best].groundZ});
                }
        }
        E.Future = Async(EAsyncExecution::Thread, [R, Made = E.Design, bFacade, Around = MoveTemp(Around)]() -> FCityLive::FMade {
            FCityLive::FMade Out;
            Out.Design = Made ? Made : MakeShared<ArchetypeBuilding>(dc::structure::designArchetype(R, DestructFront::Options()));
            Out.Frame = ADestructBuilding::PrepareFrame(*Out.Design);
            if (Out.Frame && bFacade) Out.Facade = ADestructBuilding::PrepareFacade(*Out.Design, *Out.Frame, Around);
            return Out;
        });
        E.State = EState::Designing;
        E.QueuedAt = FPlatformTime::Seconds();
        ++L.InFlight;
    }
}

void ADestructCity::GoLive(int32 I) {
    FCityLive::FEntry& E = Live->Entries[I];
    const BuildingRecord& R = Map->buildings[I];
    const double T0 = FPlatformTime::Seconds();
    ADestructBuilding* B = GetWorld()->SpawnActorDeferred<ADestructBuilding>(
        ADestructBuilding::StaticClass(), FTransform::Identity, nullptr, nullptr, ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
    if (B && !E.Facade) B->Facade = EDestructFacade::None;  // (dc.City.Facades 0 when it was made)
    if (!B || !B->SetArchetypeDesign(E.Design, E.Frame, E.Facade)) {
        if (B) B->Destroy();
        E.bFailed = true;
        E.State = EState::Massing;
        return;
    }
    B->FinishSpawning(B->ArchetypeTransform());
    E.Frame.Reset(), E.Facade.Reset();  // the building's own now
    E.Actor = B;
    E.State = EState::Live;
    FVector Centre;
    E.StartKg = B->FrameMassCentre(Centre);
    E.StartZ = Centre.Z / 100.0;
    const double DesignS = E.DesignSeconds;
    const FString Summary = UTF8_TO_TCHAR(E.Design->summary.c_str());
    const double T1 = FPlatformTime::Seconds();
    // Its massing goes from the tile and from the debris world; the street round it and its neighbours' massing
    // come into the debris world, so what falls lands on them.
    RebuildMassing(BuildingTile[I]);
    RemoveDebrisMassing(I);
    if (!Live->Dug.Contains(I)) {
        Live->Dug.Add(I);
        const FBox2D& Box = BuildingBox[I];
        const int32 TX0 = FMath::Clamp(FMath::FloorToInt((Box.Min.X - Rect.Min.X) / kTile), 0, TilesX - 1);
        const int32 TX1 = FMath::Clamp(FMath::FloorToInt((Box.Max.X - Rect.Min.X) / kTile), 0, TilesX - 1);
        const int32 TY0 = FMath::Clamp(FMath::FloorToInt((Box.Min.Y - Rect.Min.Y) / kTile), 0, TilesY - 1);
        const int32 TY1 = FMath::Clamp(FMath::FloorToInt((Box.Max.Y - Rect.Min.Y) / kTile), 0, TilesY - 1);
        for (int32 TY = TY0; TY <= TY1; ++TY)
            for (int32 TX = TX0; TX <= TX1; ++TX) RequestGround(TY * TilesX + TX);
    }
    const double Reach = FMath::Max(60.0, DrawHeight(R));
    AddDebrisGround(BuildingBox[I].ExpandBy(Reach + 50.0));
    TMap<int32, double> Near;
    BuildingsNear(*Live, BuildingBox, BuildingBox[I], Reach, Near);
    for (const auto& N : Near) {
        const FCityLive::FEntry* NE = Live->Entries.Find(N.Key);
        if (N.Key != I && (!NE || NE->State != EState::Live)) AddDebrisMassing(N.Key);
    }
    const double T2 = FPlatformTime::Seconds();
    FCityLive& L = *Live;
    ++L.Swaps;
    L.SpawnMsMax = FMath::Max(L.SpawnMsMax, (T1 - T0) * 1000.0);
    L.SwapMsMax = FMath::Max(L.SwapMsMax, (T2 - T0) * 1000.0);
    UE_LOG(LogDestructCity, Log,
           TEXT("city: building %d (record %u, %d floors, %.0f m, %d, %s) live: designed in %.2f s, spawned in %.1f ms, "
                "massing and debris solids %.1f ms; %d live; %s"),
           I, R.id, R.floors, DrawHeight(R), R.yearBuilt, UTF8_TO_TCHAR(R.bldgClass.c_str()), DesignS, (T1 - T0) * 1000.0,
           (T2 - T1) * 1000.0, L.Count(EState::Live), *Summary);
}

void ADestructCity::BackToMassing(int32 I) {
    FCityLive::FEntry& E = Live->Entries[I];
    if (ADestructBuilding* B = E.Actor.Get()) B->Destroy();
    E.Actor.Reset();
    E.State = EState::Massing;
    ++Live->Reverts;
    RebuildMassing(BuildingTile[I]);
    if (Live->GroundInDebris.Contains(BuildingTile[I])) AddDebrisMassing(I);
    UE_LOG(LogDestructCity, Log, TEXT("city: building %d back to massing; %d live"), I, Live->Count(EState::Live));
}

void ADestructCity::RebuildMassing(int32 Tile) {
    if (!TileBuildings.IsValidIndex(Tile)) return;
    TMap<int32, FCityBuf> Bufs;
    for (const int32 I : TileBuildings[Tile]) {
        const FCityLive::FEntry* E = Live->Entries.Find(I);
        if (!E || E->State != EState::Live) AddMassing(I, Bufs);
    }
    int32 Sections = 0, Triangles = 0;
    UProceduralMeshComponent* C = MassingTiles[Tile];
    if (!C) {
        if (Bufs.Num()) MassingTiles[Tile] = MakeTileMesh(Bufs, true, Sections, Triangles);
        return;
    }
    // Cooked on a worker: the old collision stays until the new is ready (each change aborts the cook before it).
    C->bUseAsyncCooking = true;
    C->ClearAllMeshSections();
    FillTileMesh(C, Bufs, true, Sections, Triangles);
}

void ADestructCity::CoverDebrisGround(const FVector& At, double RadiusCm) {
    if (!Live || At.ContainsNaN()) return;
    const FVector2D P = MapOf(At);
    AddDebrisGround(FBox2D(P, P).ExpandBy(RadiusCm / 100.0));
}

void ADestructCity::AddDebrisGround(const FBox2D& Around) {
    ADestructDebris* D = ADestructDebris::Get(GetWorld());
    if (!D) return;
    TArray<int32> Want;
    const int32 TX0 = FMath::Clamp(FMath::FloorToInt((Around.Min.X - Rect.Min.X) / kTile), 0, TilesX - 1);
    const int32 TX1 = FMath::Clamp(FMath::FloorToInt((Around.Max.X - Rect.Min.X) / kTile), 0, TilesX - 1);
    const int32 TY0 = FMath::Clamp(FMath::FloorToInt((Around.Min.Y - Rect.Min.Y) / kTile), 0, TilesY - 1);
    const int32 TY1 = FMath::Clamp(FMath::FloorToInt((Around.Max.Y - Rect.Min.Y) / kTile), 0, TilesY - 1);
    for (int32 TY = TY0; TY <= TY1; ++TY)
        for (int32 TX = TX0; TX <= TX1; ++TX) Want.Add(TY * TilesX + TX);
    if (!Rect.IsInside(Around.Min) || !Rect.IsInside(Around.Max)) Want.Add(TilesX * TilesY);  // the ground beyond
    for (const int32 T : Want) {
        if (Live->GroundInDebris.Contains(T) || !GroundTiles.IsValidIndex(T) || !GroundTiles[T]) continue;
        Live->GroundInDebris.Add(T);
        RequestGround(T);
    }
}

void ADestructCity::RequestGround(int32 T) {
    if (GroundTiles.IsValidIndex(T) && GroundTiles[T]) ++Live->Ground.FindOrAdd(T).Want;
}

void ADestructCity::LaunchGround(int32 T) {
    FCityLive::FGround& G = Live->Ground[T];
    UProceduralMeshComponent* C = GroundTiles[T];
    const bool bTerrain = T < TilesX * TilesY && GroundTerrainSection.IsValidIndex(T) && GroundTerrainSection[T] != INDEX_NONE;
    const FTransform X = C->GetComponentTransform();
    if (!G.Static) {
        TSharedPtr<FCityLive::FGroundStatic> S = MakeShared<FCityLive::FGroundStatic>();
        for (int32 Si = 0; Si < C->GetNumSections(); ++Si) {
            const FProcMeshSection* Sec = C->GetProcMeshSection(Si);
            if ((bTerrain && Si == GroundTerrainSection[T]) || !Sec || !Sec->bEnableCollision) continue;
            const int32 Base = S->V.Num();
            for (const FProcMeshVertex& PV : Sec->ProcVertexBuffer) {
                S->V.Add(X.TransformPosition(PV.Position));
                S->N.Add(X.TransformVectorNoScale(PV.Normal));
            }
            for (const uint32 Ix : Sec->ProcIndexBuffer) S->T.Add(Base + int32(Ix));
        }
        G.Static = S;
    }
    TArray<int32> Dug;
    if (bTerrain) {
        const FBox2D Box = TileRect(T);
        for (const int32 I : Live->Dug)
            if (BuildingBox[I].Intersect(Box)) Dug.Add(I);
    }
    const bool bSolid = Live->GroundInDebris.Contains(T);
    G.Running = G.Want;
    G.Future = Async(EAsyncExecution::Thread, [this, T, bTerrain, bSolid, Dug = MoveTemp(Dug), Static = G.Static, X]() {
        const double T0 = FPlatformTime::Seconds();
        FCityLive::FGroundMade M;
        FCityBuf Terrain;
        if (bTerrain) TerrainTile(T, Dug, Terrain);
        if (bSolid) {
            TArray<FVector> V = Static->V, N = Static->N;
            TArray<int32> Tri = Static->T;
            const int32 Base = V.Num();
            for (int32 K = 0; K < Terrain.V.Num(); ++K) {
                V.Add(X.TransformPosition(Terrain.V[K]));
                N.Add(X.TransformVectorNoScale(Terrain.N[K]));
            }
            for (const int32 Ix : Terrain.T) Tri.Add(Base + Ix);
            DebrisMesh(V, N, Tri, M.V, M.T);
        }
        if (Dug.Num()) M.Terrain = MoveTemp(Terrain);
        M.Ms = (FPlatformTime::Seconds() - T0) * 1000.0;
        return M;
    });
}

void ADestructCity::PumpGround() {
    ADestructDebris* D = ADestructDebris::Get(GetWorld());
    FCityLive& L = *Live;
    // One piece of game-thread work a frame (a terrain section, or a debris solid: each a few ms), the rest waits.
    bool bDone = false;
    for (auto& KV : L.Ground) {
        const int32 T = KV.Key;
        FCityLive::FGround& G = KV.Value;
        if (!bDone && G.Running && G.Future.IsReady()) {
            const FCityLive::FGroundMade& M = G.Future.Get();
            const double T0 = FPlatformTime::Seconds();
            bool bFinished = false, bSolid = false;
            int32 Id = INDEX_NONE;
            if (M.Terrain.T.Num() && !G.bTerrainIn) {
                // Its collision with the other sections' is cooked on a worker; the old stays until then.
                UProceduralMeshComponent* C = GroundTiles[T];
                C->bUseAsyncCooking = true;
                C->CreateMeshSection(GroundTerrainSection[T], M.Terrain.V, M.Terrain.T, M.Terrain.N, M.Terrain.UV,
                                     TArray<FColor>(), TArray<FProcMeshTangent>(), true);
                G.bTerrainIn = true;
                G.PutMs += (FPlatformTime::Seconds() - T0) * 1000.0;
                bFinished = M.T.Num() == 0 || !L.GroundInDebris.Contains(T) || !D;
            } else {
                bSolid = D && M.T.Num() && L.GroundInDebris.Contains(T);
                if (bSolid) {
                    Id = D->AddMeshSolid(M.V, M.T);
                    if (Id != INDEX_NONE) {
                        if (G.Solid != INDEX_NONE) D->RemoveSolid(G.Solid);
                        G.Solid = Id;
                    }
                }
                const double SolidMs = (FPlatformTime::Seconds() - T0) * 1000.0;
                L.GroundPutMsMax = FMath::Max(L.GroundPutMsMax, SolidMs);
                G.SolidMs = SolidMs;
                bFinished = true;
            }
            L.GroundPutMsMax = FMath::Max(L.GroundPutMsMax, G.PutMs);
            bDone = true;
            if (bFinished) {
                L.GroundMsMax = FMath::Max(L.GroundMsMax, M.Ms);
                UE_LOG(LogDestructCity, Log,
                       TEXT("city: ground tile %d%s%s (%d triangles, %d vertices; %.1f ms on a worker, then %.1f ms for the "
                            "terrain section and %.1f ms for the debris solid, in different frames)%s"),
                       T, M.Terrain.T.Num() ? TEXT(" levelled") : TEXT(""), bSolid ? TEXT(" in the debris world") : TEXT(""),
                       M.T.Num() / 3, M.V.Num(), M.Ms, G.PutMs, G.SolidMs, bSolid && Id == INDEX_NONE ? TEXT(", failed") : TEXT(""));
                G.Done = G.Running;
                G.Running = 0;
                G.bTerrainIn = false;
                G.PutMs = G.SolidMs = 0;
                G.Future = TFuture<FCityLive::FGroundMade>();
            }
        }
        if (!G.Running && G.Want != G.Done) LaunchGround(T);
    }
}

void ADestructCity::AddDebrisMassing(int32 I) {
    if (FCityLive::FEntry* E = Live->Entries.Find(I); E && E->DebrisSolid != INDEX_NONE) return;
    ADestructDebris* D = ADestructDebris::Get(GetWorld());
    if (!D) return;
    TMap<int32, FCityBuf> Bufs;
    AddMassing(I, Bufs);
    const FTransform& X = GetActorTransform();
    TArray<FVector> V, N, WV;
    TArray<int32> Tri, WT;
    for (const auto& KV : Bufs) {
        const int32 Base = V.Num();
        for (const FVector& P : KV.Value.V) V.Add(X.TransformPosition(P));
        for (const FVector& Nv : KV.Value.N) N.Add(X.TransformVectorNoScale(Nv));
        for (const int32 Ix : KV.Value.T) Tri.Add(Base + Ix);
    }
    DebrisMesh(V, N, Tri, WV, WT);
    if (WT.Num() == 0) return;
    Live->Entries.FindOrAdd(I).DebrisSolid = D->AddMeshSolid(WV, WT);
}

void ADestructCity::RemoveDebrisMassing(int32 I) {
    FCityLive::FEntry* E = Live->Entries.Find(I);
    if (!E || E->DebrisSolid == INDEX_NONE) return;
    if (ADestructDebris* D = ADestructDebris::Get(GetWorld())) D->RemoveSolid(E->DebrisSolid);
    E->DebrisSolid = INDEX_NONE;
}

bool ADestructCity::RunCommand(UWorld* World, const TArray<FString>& A) {
    if (A.Num() == 0 || !A[0].StartsWith(TEXT("city")) || A[0] == TEXT("city")) return false;
    ADestructCity* C = nullptr;
    for (TActorIterator<ADestructCity> It(World); It; ++It) C = *It;
    auto F = [&A](int32 K) { return A.IsValidIndex(K) ? FCString::Atod(*A[K]) : 0.0; };
    const FString& Cmd = A[0];
    if (!C || !C->Map || !C->Live) {
        UE_LOG(LogDestructCity, Error, TEXT("DcScript: %s: no city loaded"), *Cmd);
        return Cmd == TEXT("citybuilding") || Cmd == TEXT("citycut") || Cmd == TEXT("cityinfo") || Cmd == TEXT("citydebris") ||
               Cmd == TEXT("cityaim");
    }
    FCityLive& L = *C->Live;
    if (Cmd == TEXT("citybuilding") && A.Num() == 3) {
        // The building at map point (X, Y) goes live and stays live.
        const int32 I = C->BuildingAt(F(1), F(2));
        if (I == INDEX_NONE) {
            UE_LOG(LogDestructCity, Error, TEXT("DcScript: no building at (%.1f, %.1f)"), F(1), F(2));
            return true;
        }
        FCityLive::FEntry& E = L.Entries.FindOrAdd(I);
        E.bHeld = true;
        L.NextScan = 0;
        const BuildingRecord& R = C->Map->buildings[I];
        UE_LOG(LogDestructCity, Log, TEXT("DcScript: city building %d at (%.1f, %.1f): record %u, BIN %u, %d floors, %.1f m, built %d, class %s"),
               I, F(1), F(2), R.id, R.bin, R.floors, DrawHeight(R), R.yearBuilt, UTF8_TO_TCHAR(R.bldgClass.c_str()));
        return true;
    }
    if (Cmd == TEXT("citycut") && A.Num() == 5) {
        // citycut X Y S0 S1: every column and wall of storeys S0 to S1 (0 the ground storey) of the live building at
        // (X, Y) cut through: the storeys above come down on what is below.
        const int32 I = C->BuildingAt(F(1), F(2));
        const FCityLive::FEntry* E = I == INDEX_NONE ? nullptr : L.Entries.Find(I);
        ADestructBuilding* B = E ? E->Actor.Get() : nullptr;
        if (!B || !E->Design) {
            UE_LOG(LogDestructCity, Error, TEXT("DcScript: no live building at (%.1f, %.1f)"), F(1), F(2));
            return true;
        }
        const ArchetypeBuilding& D = *E->Design;
        const int32 S0 = FMath::Max(0, int32(F(3))), S1 = FMath::Min(int32(D.levels.size()) - 2, int32(F(4)));
        if (S1 < S0) {
            UE_LOG(LogDestructCity, Error, TEXT("DcScript: building %d has %d storeys"), I, int32(D.levels.size()) - 1);
            return true;
        }
        const double Z0 = D.levels[S0] - 0.05, Z1 = D.levels[S1 + 1] - 0.05;
        using EPart = ArchetypeBuilding::Part;
        int32 Cut = 0;
        for (int32 M = 0; M < int32(D.model.members.size()) && M < B->NumMembers(); ++M) {
            const EPart P = M < int32(D.parts.size()) ? D.parts[M] : EPart::Beam;
            if (P != EPart::Column && P != EPart::Wall && P != EPart::CoreWall && P != EPart::Brace) continue;
            const auto& Mem = D.model.members[M];
            const double ZA = D.model.nodes[Mem.n0].pos.z(), ZB = D.model.nodes[Mem.n1].pos.z();
            if (FMath::Abs(ZA - ZB) < 0.5) continue;  // lying down: not carrying the storey
            const double Lo = FMath::Min(ZA, ZB);
            if (Lo < Z0 || Lo >= Z1) continue;
            B->SetMemberRemaining(M, 0.0);
            ++Cut;
        }
        B->FlushCuts();
        UE_LOG(LogDestructCity, Log, TEXT("DcScript: city building %d: %d columns and walls cut on storeys %d to %d"), I, Cut, S0, S1);
        return true;
    }
    if (Cmd == TEXT("cityaim") && A.Num() == 4) {
        // cityaim X Y S: the player stands on the ground 1.2 m outside the standing column of storey S (0 the ground
        // storey) of the live building at (X, Y) that is nearest them, and looks at its middle (as aim does in the test
        // block), for the tools.
        const int32 I = C->BuildingAt(F(1), F(2));
        const FCityLive::FEntry* E = I == INDEX_NONE ? nullptr : L.Entries.Find(I);
        ADestructBuilding* B = E ? E->Actor.Get() : nullptr;
        ADestructCharacter* P = Cast<ADestructCharacter>(UGameplayStatics::GetPlayerPawn(World, 0));
        if (!B || !E->Design || !P) {
            UE_LOG(LogDestructCity, Error, TEXT("DcScript: no live building at (%.1f, %.1f), or no player"), F(1), F(2));
            return true;
        }
        const ArchetypeBuilding& D = *E->Design;
        const int32 S = FMath::Clamp(int32(F(3)), 0, int32(D.levels.size()) - 2);
        const double Z0 = D.levels[S] - 0.05, Z1 = D.levels[S + 1] - 0.05;
        const FVector From = P->GetActorLocation();
        int32 Best = INDEX_NONE;
        FVector At = FVector::ZeroVector;
        for (int32 M = 0; M < int32(D.model.members.size()) && M < B->NumMembers(); ++M) {
            if (M >= int32(D.parts.size()) || D.parts[M] != ArchetypeBuilding::Part::Column || B->IsMemberGone(M)) continue;
            const auto& Mem = D.model.members[M];
            const double ZA = D.model.nodes[Mem.n0].pos.z(), ZB = D.model.nodes[Mem.n1].pos.z();
            if (FMath::Abs(ZA - ZB) < 0.5 || FMath::Min(ZA, ZB) < Z0 || FMath::Min(ZA, ZB) >= Z1) continue;
            const FVector Mid = B->MemberCentre(M);
            if (Best == INDEX_NONE || FVector::DistSquared2D(Mid, From) < FVector::DistSquared2D(At, From)) {
                Best = M;
                At = Mid;
            }
        }
        if (Best == INDEX_NONE) {
            UE_LOG(LogDestructCity, Error, TEXT("DcScript: building %d has no standing column on storey %d"), I, S);
            return true;
        }
        // Out from the footprint's middle through the column, across the ground; then down onto whatever is there.
        const FVector2D Mid = C->BuildingBox[I].GetCenter();
        FVector Out = At - C->ToWorld(Mid.X, Mid.Y, 0.0);
        Out.Z = 0;
        Out = Out.GetSafeNormal();
        FVector Stand = At + Out * 120.0;
        FHitResult Hit;
        FCollisionQueryParams Q(TEXT("CityAim"), false, P);
        if (World->LineTraceSingleByChannel(Hit, FVector(Stand.X, Stand.Y, At.Z + 300.0), FVector(Stand.X, Stand.Y, At.Z - 1000.0),
                                            ECC_Visibility, Q))
            Stand.Z = Hit.Location.Z;
        else
            Stand.Z = At.Z - 200.0;
        P->SetActorLocation(Stand + FVector(0, 0, P->GetCapsuleComponent()->GetScaledCapsuleHalfHeight() + 2.0), false, nullptr,
                            ETeleportType::TeleportPhysics);
        P->LookAt(At);
        UE_LOG(LogDestructCity, Log, TEXT("DcScript: city building %d: aiming at column %d of storey %d, (%.1f, %.1f, %.1f) m, from "
                                          "the ground at (%.1f, %.1f, %.2f) m"),
               I, Best, S, At.X / 100, At.Y / 100, At.Z / 100, Stand.X / 100, Stand.Y / 100, Stand.Z / 100);
        return true;
    }
    if (Cmd == TEXT("citydebris") && (A.Num() == 4 || A.Num() == 5)) {
        // citydebris X Y R [Z]: the debris within R m across the ground of map point (X, Y), against all of it, and
        // what lies under world height Z m (default 20 m below the map's origin, which only what went through the
        // ground reaches: it lies on the floor 100 m down, ADestructDebris::CoverGround).
        const ADestructDebris* D = ADestructDebris::Get(World);
        double Kg = 0, AllKg = 0;
        FVector Centre, AllCentre;
        const int32 N = D ? D->MassNear(C->ToWorld(F(1), F(2), C->OriginZ), F(3), Kg, Centre) : 0;
        const int32 All = D ? D->MassNear(C->ToWorld(F(1), F(2), C->OriginZ), 1e6, AllKg, AllCentre) : 0;
        UE_LOG(LogDestructCity, Log, TEXT("DcScript: city debris within %.0f m of (%.1f, %.1f): %d of %d pieces, %.0f of %.0f t"),
               F(3), F(1), F(2), N, All, Kg / 1000.0, AllKg / 1000.0);
        const double Under = A.Num() == 5 ? F(4) : -20.0;
        if (D)
            UE_LOG(LogDestructCity, Log, TEXT("DcScript: city debris under %.1f m: %s"), Under, *D->DescribeBelow(Under * 100.0, 8));
        return true;
    }
    if (Cmd == TEXT("cityinfo") && A.Num() == 1) {
        double SimMs = 0;
        for (const auto& KV : L.Entries)
            if (const ADestructBuilding* B = KV.Value.Actor.Get()) SimMs += B->LastSimMs;
        UE_LOG(LogDestructCity, Log,
               TEXT("DcScript: city breakable buildings: %d live (their simulation %.2f ms last frame), %d designing, %d queued, "
                    "%d ready; %d designs (slowest %.2f s), %d failed, %d swaps (spawn up to %.1f ms, swap up to %.1f ms), %d back "
                    "to massing; %d ground tiles in the debris world (made in up to %.1f ms on workers, then up to %.1f ms a frame)"),
               L.Count(EState::Live), SimMs, L.Count(EState::Designing), L.Count(EState::Queued), L.Count(EState::Ready),
               L.Designs, L.DesignSecondsMax, L.Failures, L.Swaps, L.SpawnMsMax, L.SwapMsMax, L.Reverts, L.GroundInDebris.Num(),
               L.GroundMsMax, L.GroundPutMsMax);
        TArray<int32> Keys;
        L.Entries.GetKeys(Keys);
        Keys.Sort();
        for (const int32 I : Keys) {
            const FCityLive::FEntry& E = L.Entries[I];
            const ADestructBuilding* B = E.Actor.Get();
            if (E.State != EState::Live || !B) continue;
            FVector Centre;
            const double Kg = B->FrameMassCentre(Centre);
            const BuildingRecord& R = C->Map->buildings[I];
            UE_LOG(LogDestructCity, Log,
                   TEXT("DcScript: city building %d (record %u, %d floors, %.0f m%s): %s, %d of %d members damaged or gone, "
                        "%.0f t in the frame (%.0f %% of it), mass centre %.2f m (%.2f m when it went live, %+.2f m)"),
                   I, R.id, R.floors, DrawHeight(R), E.bHeld ? TEXT(", held") : TEXT(""), B->IsAtRest() ? TEXT("at rest") : TEXT("moving"),
                   C->MembersDamaged(I), B->NumMembers(), Kg / 1000.0, E.StartKg > 0 ? 100.0 * Kg / E.StartKg : 0.0,
                   Centre.Z / 100.0, E.StartZ, Centre.Z / 100.0 - E.StartZ);
            UE_LOG(LogDestructCity, Log, TEXT("DcScript: city building %d (built %d) has a %s"), I, R.yearBuilt, *B->DescribeFacade());
        }
        return true;
    }
    return false;
}
