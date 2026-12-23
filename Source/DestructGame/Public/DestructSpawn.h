// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// What the spawn menu (B) offers and puts in the world (docs/ui.md): props as loose debris (DestructProps.h), the
// vehicles (ADestructVehicle, docs/vehicles.md), storage and LPG tanks and loaded road tankers (ADestructFuel,
// docs/fuel.md), and the workboat in the test basin (DestructBoat.h), which the Ships tab takes the player to.
//
// A thing goes where the player looks, on the ground there, side on to them; when it can't (no ground in reach, the
// basin's water, a slope or a step, something in the way) it says why and nothing is put down. What the player has
// spawned can be taken away again, the last one or all of them.
#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"

#include "DestructSpawn.generated.h"

class ADestructVehicle;

struct FDestructSpawnEntry {
    FString Id;      // what the ui script calls it: prop0, sedan, tanker, tank-gasoline, lpgtank-propane, boat...
    FString Tab;     // Props, Vehicles, Fuel or Ships
    FString Name;
    FString Detail;  // its size and what it's for
};

UCLASS()
class DESTRUCTGAME_API UDestructSpawner : public UWorldSubsystem {
    GENERATED_BODY()

public:
    static UDestructSpawner* Get(const UObject* WorldContext);
    static const TArray<FDestructSpawnEntry>& Catalog();

    // Why it can't be had on this map (the boat away from the test block), or empty.
    FString Unavailable(const FString& Id) const;
    // Puts it where the player looks. What: what went where and how to use it, or why it can't go there.
    bool Spawn(const FString& Id, FString& What);
    bool RemoveLast(FString& What);
    int32 RemoveAll(FString& What);
    int32 NumSpawned();
    ADestructVehicle* LastVehicle() const;  // the last vehicle spawned that's still there

private:
    struct FSpawned {
        FString Name;
        TWeakObjectPtr<ADestructVehicle> Vehicle;
        TArray<int32> Tanks;  // ADestructFuel's (a storage or LPG tank, or a tanker's load)
        int32 Slot = INDEX_NONE;  // a prop: its debris slot and serial
        uint32 Serial = 0;
    };
    struct FSpot {
        double LengthM = 0, WidthM = 0, HeightM = 0;  // length along its facing
        double MaxStepM = 0.4;                        // from the lowest to the highest ground under it
        FString Name;
    };
    TArray<FSpawned> Spawned;

    bool FindSpot(const FSpot& Want, FVector& Ground, double& YawDeg, FString& Why) const;
    bool SpawnProp(int32 Index, FString& What);
    bool GoToBoat(FString& What);
    bool Present(const FSpawned& S) const;
    bool Take(const FSpawned& S);  // true if anything of it was still there
};
