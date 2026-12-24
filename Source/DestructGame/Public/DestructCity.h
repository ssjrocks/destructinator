// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A real place loaded from a map file (maps/<id>.dcmap, docs/maps.md) and assembled at run time, with no editor
// work per place: terrain, roadbeds with lane and crossing markings, sidewalks with their kerbs, parks, street
// furniture and parked cars as instanced props, and every building as massing extruded from its footprint to its
// real height (to its OSM parts' heights where it has them), its era's windows drawn on its walls, until the
// archetype structure with its facade takes its place near the player. Sun, sky and fog come with it.
//
// The game mode spawns it before the player when the level URL or the command line says DcMap=<id>
// (tools/game.sh --map "/Engine/Maps/Entry?DcMap=bryant-park"); OpenMap travels to a map that way.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "DestructCity.generated.h"

class UInstancedStaticMeshComponent;
class UMaterialInstanceDynamic;
class UMaterialInterface;
class UProceduralMeshComponent;
class UStaticMesh;

namespace dc::map {
struct MapFile;
}

// One map in maps/, from its file's header (what the map picker lists).
USTRUCT(BlueprintType)
struct FDestructMapInfo {
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category = "Map")
    FString Id;
    UPROPERTY(BlueprintReadOnly, Category = "Map")
    FString Name;
    UPROPERTY(BlueprintReadOnly, Category = "Map")
    FString Area;  // the place in words
    UPROPERTY(BlueprintReadOnly, Category = "Map")
    FString Path;
    UPROPERTY(BlueprintReadOnly, Category = "Map")
    double AreaKm2 = 0;
    UPROPERTY(BlueprintReadOnly, Category = "Map")
    int32 Buildings = 0;  // the header's counts.buildings
    UPROPERTY(BlueprintReadOnly, Category = "Map")
    TArray<FString> Credits;  // to show in game: the data's sources and licences
};

struct FCityBuf;
struct FCityLive;
struct FCityMeshes;
struct FCityPatterns;

UCLASS()
class DESTRUCTGAME_API ADestructCity : public AActor {
    GENERATED_BODY()

public:
    ADestructCity();

    // --- For menus -----------------------------------------------------------------------------------------
    static FString MapsDir();                    // <project>/maps
    static TArray<FDestructMapInfo> ListMaps();  // every maps/*.dcmap, reading only their headers, sorted by name
    static void OpenMap(const UObject* WorldContext, const FString& Id);  // travels to it
    static const ADestructCity* Get(const UWorld* World);                // the loaded city, or null

    // Called by the game mode before players spawn: loads the map that the level URL's options or the command line
    // name (DcMap=<id>) into this world. Returns the city, or null when none was asked for or it failed to load.
    static ADestructCity* SpawnFromOptions(UWorld* World, const FString& Options);

    // Reads maps/<Id>.dcmap and builds everything; false (logged) if it can't.
    bool Load(const FString& Id);

    UPROPERTY(BlueprintReadOnly, Category = "Map")
    FDestructMapInfo Info;

    // Map-local metres (x east, y north, z above NAVD88) to world centimetres; world Z = 0 is the ground at the map's
    // origin.
    FVector ToWorld(double X, double Y, double Z) const;
    double GroundZ(double X, double Y) const;  // terrain, m above NAVD88
    // Counts and load times, and where the player stands (for logs and test scripts).
    FString Describe(const class ACharacter* Player = nullptr) const;
    // The top surface at a point (map metres): its height above the terrain and what it is.
    FString FloorAt(double X, double Y) const;

    // Breakable buildings (docs/maps.md, "Breakable buildings"): a building near the player, or one a collapsing
    // neighbour's debris may reach, is designed from its record on a worker thread (DestructCore's ArchetypeDesigner)
    // and an ADestructBuilding takes its massing's place; an untouched one at rest goes back to massing once the
    // player has moved away. Script commands (map metres): "citybuilding X Y" makes the building there live and keeps
    // it so, "citycut X Y S0 S1" cuts its columns and walls on storeys S0 to S1, "citydebris X Y R" logs the debris
    // within R m, "cityinfo" each live building's state; false for other commands. "citywait" is DestructGameMode's.
    static bool RunCommand(UWorld* World, const TArray<FString>& Args);
    // The city's ground round world point At (cm), out to RadiusCm, into the debris world where it isn't yet: its
    // 250 m tiles' streets, terrain and kerbs as mesh solids (made on a worker; ADestructDebris::CoverGround).
    void CoverDebrisGround(const FVector& At, double RadiusCm);
    bool IsDesigning() const;                    // a design under way, or one a script asked for not yet live
    int32 BuildingAt(double X, double Y) const;  // the building whose footprint holds a map point, or INDEX_NONE
    int32 LiveCount() const;
    virtual void Tick(float DeltaSeconds) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

    double OriginZ = 0;      // m above NAVD88 at world Z = 0
    double LoadSeconds = 0;  // the whole load
    FBox2D Rect = FBox2D(ForceInit);  // the map's extent, local metres

private:
    void BuildGround();
    void BuildBuildings();
    void BuildMarkings();
    void BuildProps();
    void SpawnSky();
    void SpawnPlayerStart();
    UMaterialInstanceDynamic* Look(int32 Index);
    // Building I's massing (prisms of its parts, or of its footprint) into Out, per look; false if a roof couldn't
    // be triangulated.
    bool AddMassing(int32 I, TMap<int32, FCityBuf>& Out) const;
    class UDestructCityMesh* MakeTileMesh(TMap<int32, FCityBuf>& Bufs, bool bSolid, int32& Sections, int32& Triangles,
                                          TArray<int32>* SectionLooks = nullptr);
    void FillTileMesh(UProceduralMeshComponent* C, TMap<int32, FCityBuf>& Bufs, bool bSolid, int32& Sections,
                      int32& Triangles, TArray<int32>* SectionLooks = nullptr);  // each section's look
    FBox2D TileRect(int32 Tile) const;  // map metres
    // Tile Tile's terrain grid, with the footprints of buildings Dug (those that went live) levelled to their floors.
    void TerrainTile(int32 Tile, const TArray<int32>& Dug, FCityBuf& Out) const;
    void RequestGround(int32 Tile);  // its terrain and debris solid made again (on a worker), or first made
    void LaunchGround(int32 Tile);
    void PumpGround();               // puts in what the workers made, starts what was asked for
    void RebuildMassing(int32 Tile);  // the tile's buildings that aren't live
    void UpdateLive(double Now);
    void GoLive(int32 I);
    void BackToMassing(int32 I);
    void AddDebrisGround(const FBox2D& Around);  // the ground tiles that reach into a map rectangle, as debris solids
    void AddDebrisMassing(int32 I);
    void RemoveDebrisMassing(int32 I);
    int32 MembersDamaged(int32 I) const;  // members gone or cut into, of a live building

    TSharedPtr<dc::map::MapFile> Map;
    TSharedPtr<FCityMeshes> Meshes;  // geometry being gathered, per tile and look
    TSharedPtr<FCityPatterns> Patterns;  // each building's look and windows
    TSharedPtr<FCityLive> Live;      // each building's state: massing, being designed, live
    int32 TilesX = 1, TilesY = 1;
    bool bFlipWinding = false;
    TArray<TArray<int32>> PartsOf;        // building -> its parts
    TArray<int32> BuildingTile;           // building -> the tile its massing is in, or INDEX_NONE
    TArray<TArray<int32>> TileBuildings;  // tile -> its buildings
    TArray<FBox2D> BuildingBox;           // footprint bounds, map metres
    FVector2D Spawn = FVector2D::ZeroVector;
    double SpawnYaw = 0;
    FString Stats;

    UPROPERTY()
    TArray<TObjectPtr<UProceduralMeshComponent>> Tiles;
    UPROPERTY()
    TArray<TObjectPtr<UProceduralMeshComponent>> GroundTiles;   // per tile and the ground beyond the map, or null
    TArray<int32> GroundTerrainSection;                         // per ground tile: its terrain's section
    UPROPERTY()
    TArray<TObjectPtr<UProceduralMeshComponent>> MassingTiles;  // per tile, or null
    UPROPERTY()
    TArray<TObjectPtr<UInstancedStaticMeshComponent>> Props;
    UPROPERTY()
    TArray<TObjectPtr<UMaterialInstanceDynamic>> Looks;
    UPROPERTY()
    TObjectPtr<UMaterialInterface> BaseMaterial;
    UPROPERTY()
    TObjectPtr<UMaterialInterface> FrontMaterial;  // the buildings' walls: windows by their UVs (M_CityFront), or null
    UPROPERTY()
    TObjectPtr<UStaticMesh> Cube;
    UPROPERTY()
    TObjectPtr<UStaticMesh> Cylinder;
    UPROPERTY()
    TObjectPtr<UStaticMesh> Sphere;
};
