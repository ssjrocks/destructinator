// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Maps from real places (docs/maps.md). STUB: the city-maps stream owns this file and replaces it with the real loader;
// this holds only the interface the map picker, the credits screen and the HUD use, agreed with that stream
// (2026-12-23). Until then no city maps are listed.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "DestructCity.generated.h"

// What the map picker shows of a map: from the header of maps/<id>.dcmap.
struct FDestructMapInfo {
    FString Id, Name, Area, Path;
    double AreaKm2 = 0;
    int32 Buildings = 0;      // counts.buildings
    TArray<FString> Credits;  // lines to show in game, e.g. "© OpenStreetMap contributors (ODbL)"
};

UCLASS()
class DESTRUCTGAME_API ADestructCity : public AActor {
    GENERATED_BODY()

public:
    FDestructMapInfo Info;  // the loaded map's

    static TArray<FDestructMapInfo> ListMaps();                           // reads only the headers
    static void OpenMap(const UObject* WorldContext, const FString& Id);  // travels to it
    static const ADestructCity* Get(const UWorld* World);                 // the loaded city (null on the test block)
};
