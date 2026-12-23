// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// One tile of a city map's surfaces: a procedural mesh whose collision is cooked from what it actually holds.
#pragma once

#include "CoreMinimal.h"
#include "ProceduralMeshComponent.h"

#include "DestructCityMesh.generated.h"

UCLASS()
class UDestructCityMesh : public UProceduralMeshComponent {
    GENERATED_BODY()
public:
    // Unreal 5.9 keys a body setup's cooked collision on its flags and this id (InvalidatePhysicsData no longer makes a
    // fresh GUID), and the procedural mesh leaves the id empty: in editor builds every procedural mesh with the same
    // flags then gets one cooked result from the derived-data cache, whatever its triangles. This id is a hash of the
    // triangles that collide, so each distinct mesh gets its own cook (and the same tile hits the cache next load).
    virtual void GetMeshId(FString& OutMeshId) override;
};
