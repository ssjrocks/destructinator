// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A real place loaded from a map file (maps/<id>.dcmap, docs/maps.md) and assembled at run time, with no editor
// work per place: terrain, roadbeds with lane and crossing markings, sidewalks with their kerbs, parks, street
// furniture and parked cars as instanced props, and every building as massing extruded from its footprint to its
// real height (to its OSM parts' heights where it has them), with a plain facade look by era and use until the
// archetype structures and the building kit replace it. Sun, sky and fog come with it.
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

    TSharedPtr<dc::map::MapFile> Map;
    TSharedPtr<struct FCityMeshes> Meshes;  // geometry being gathered, per tile and look
    FVector2D Spawn = FVector2D::ZeroVector;
    double SpawnYaw = 0;
    FString Stats;

    UPROPERTY()
    TArray<TObjectPtr<UProceduralMeshComponent>> Tiles;
    UPROPERTY()
    TArray<TObjectPtr<UInstancedStaticMeshComponent>> Props;
    UPROPERTY()
    TArray<TObjectPtr<UMaterialInstanceDynamic>> Looks;
    UPROPERTY()
    TObjectPtr<UMaterialInterface> BaseMaterial;
    UPROPERTY()
    TObjectPtr<UStaticMesh> Cube;
    UPROPERTY()
    TObjectPtr<UStaticMesh> Cylinder;
    UPROPERTY()
    TObjectPtr<UStaticMesh> Sphere;
};
