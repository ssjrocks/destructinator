// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
// STUB until the city-maps stream lands its loader (see DestructCity.h).
#include "DestructCity.h"

#include "EngineUtils.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructCity, Log, All);

TArray<FDestructMapInfo> ADestructCity::ListMaps() { return {}; }

void ADestructCity::OpenMap(const UObject* WorldContext, const FString& Id) {
    UE_LOG(LogDestructCity, Warning, TEXT("No city loader in this build: can't open map '%s'"), *Id);
}

const ADestructCity* ADestructCity::Get(const UWorld* World) {
    if (!World) return nullptr;
    TActorIterator<ADestructCity> It(const_cast<UWorld*>(World));
    return It ? *It : nullptr;
}
