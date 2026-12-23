// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructSpawn.h"

#include "DestructBoat.h"
#include "DestructBuilding.h"
#include "DestructCharacter.h"
#include "DestructCity.h"
#include "DestructCrane.h"
#include "DestructDebris.h"
#include "DestructFuel.h"
#include "DestructProps.h"
#include "DestructVehicle.h"
#include "Fuel/FuelProducts.h"
#include "SoftBody/VehicleDesigns.h"

#include "Components/CapsuleComponent.h"
#include "Engine/OverlapResult.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructSpawn, Log, All);

namespace {
// Road tankers' loads and the tanks', as the fuel tests have them (docs/fuel.md).
constexpr double kTankerFill = 0.9;   // gasoline: 17.8 m3 in its four compartments
constexpr double kLpgTruckFill = 0.8; // propane, by volume (cargo tanks are filled to about 85 % at most)
constexpr double kStoreD = 6.0, kStoreH = 6.0, kStoreFill = 0.8;          // a small bulk-plant tank, 170 m3
constexpr double kBulletL = 11.0, kBulletD = 2.5, kBulletFill = 0.8;      // an LPG bullet on saddles 0.6 m high
constexpr double kSaddle = 0.6;

struct FVehicleLook {
    const TCHAR* Id;
    const TCHAR* Kind;  // ADestructVehicle::Spawn's
    const TCHAR* Name;
    const TCHAR* Note;
};
const FVehicleLook kVehicles[] = {
    {TEXT("sedan"), TEXT("sedan"), TEXT("Sedan"), TEXT("About 1.55 t. A four-door saloon, front-wheel drive, 2.5 litre, 6-speed automatic.")},
    {TEXT("truck"), TEXT("truck"), TEXT("Box truck"), TEXT("12 t empty. A three-axle rigid truck, 300 kW, driven tandem rear axles.")},
    {TEXT("bus"), TEXT("bus"), TEXT("City bus"), TEXT("12.5 t empty. A low-floor bus, rear engine, 220 kW.")},
    {TEXT("tanker"), TEXT("tanker"), TEXT("Gasoline tanker"),
     TEXT("The truck with a steel tank in four compartments, 90 % full of gasoline. Holes drain it; crashes tear it.")},
    {TEXT("lpgtruck"), TEXT("tanker"), TEXT("LPG truck"),
     TEXT("The truck with a pressure tank of propane, 80 % full. In a fire its relief valve opens; then it can BLEVE.")},
};

FString Capital(FString S) {
    if (!S.IsEmpty()) S[0] = FChar::ToUpper(S[0]);
    return S;
}

FString Product(dc::fuel::ProductId P) { return FString(ANSI_TO_TCHAR(dc::fuel::productName(P))); }

// What's in the way, in words.
FString WhatIs(const AActor* A) {
    if (const ADestructVehicle* V = Cast<ADestructVehicle>(A)) return TEXT("a ") + V->Kind();
    if (Cast<ADestructBuilding>(A) || Cast<ADestructCity>(A)) return TEXT("a building");
    if (Cast<ADestructFuel>(A)) return TEXT("a tank");
    if (Cast<ADestructWater>(A)) return TEXT("the basin's wall");
    if (Cast<ADestructBoat>(A)) return TEXT("the boat");
    if (Cast<ADestructCrane>(A)) return TEXT("the crane");
    return TEXT("something");
}

ADestructCharacter* Player(const UWorld* W) {
    const APlayerController* PC = W ? W->GetFirstPlayerController() : nullptr;
    return PC ? Cast<ADestructCharacter>(PC->GetPawn()) : nullptr;
}
}  // namespace

UDestructSpawner* UDestructSpawner::Get(const UObject* WorldContext) {
    const UWorld* W = WorldContext ? WorldContext->GetWorld() : nullptr;
    return W ? W->GetSubsystem<UDestructSpawner>() : nullptr;
}

const TArray<FDestructSpawnEntry>& UDestructSpawner::Catalog() {
    static const TArray<FDestructSpawnEntry> List = [] {
        TArray<FDestructSpawnEntry> L;
        const TConstArrayView<FDestructProp> Props = DestructProps();
        for (int32 I = 0; I < Props.Num(); ++I) {
            const FDestructProp& P = Props[I];
            L.Add({FString::Printf(TEXT("prop%d"), I), TEXT("Props"), P.Name.ToString(),
                   FString::Printf(TEXT("%.2f x %.2f x %.2f m, %.0f kg. %s"), P.SizeM.X, P.SizeM.Y, P.SizeM.Z, P.MassKg,
                                   *P.Note.ToString())});
        }
        for (const FVehicleLook& V : kVehicles) {
            const FString K = V.Kind;
            const dc::softbody::VehicleSpec S = K == TEXT("truck") ? dc::softbody::truck()
                                                : K == TEXT("bus")  ? dc::softbody::bus()
                                                : K == TEXT("tanker") ? dc::softbody::tanker()
                                                                      : dc::softbody::sedan();
            L.Add({V.Id, TEXT("Vehicles"), V.Name,
                   FString::Printf(TEXT("%.1f m long, %.1f m wide. %s"), S.length, S.width, V.Note)});
        }
        using dc::fuel::ProductId;
        for (const ProductId P : {ProductId::Gasoline, ProductId::Diesel, ProductId::JetA, ProductId::Kerosene,
                                  ProductId::CrudeOil, ProductId::Heptane}) {
            const FString N = Product(P);
            L.Add({TEXT("tank-") + N.ToLower().Replace(TEXT(" "), TEXT("")), TEXT("Fuel"), Capital(N) + TEXT(" tank"),
                   FString::Printf(TEXT("A vertical storage tank %.0f m across and %.0f m high, %.0f %% full: %.0f m3 of %s. "
                                        "Hole it to spill it; a flame lights the pool."),
                                   kStoreD, kStoreH, kStoreFill * 100, PI * 0.25 * kStoreD * kStoreD * kStoreH * kStoreFill, *N)});
        }
        for (const ProductId P : {ProductId::Propane, ProductId::Butane}) {
            const FString N = Product(P);
            L.Add({TEXT("lpgtank-") + N, TEXT("Fuel"), P == ProductId::Propane ? TEXT("LPG tank (propane)") : TEXT("Butane tank"),
                   FString::Printf(TEXT("A pressure tank (bullet) %.0f m long and %.1f m across on saddles, %.0f %% full of %s. "
                                        "A fire under it opens its relief valve; long enough, it bursts (BLEVE)."),
                                   kBulletL, kBulletD, kBulletFill * 100, *N)});
        }
        L.Add({TEXT("boat"), TEXT("Ships"), TEXT("Workboat (test basin)"),
               TEXT("A 24 m steel workboat afloat in the basin south of the start, five watertight compartments. "
                    "Takes you to its quay.")});
        return L;
    }();
    return List;
}

FString UDestructSpawner::Unavailable(const FString& Id) const {
    if (Id == TEXT("boat") && ADestructCity::Get(GetWorld()))
        return TEXT("there's no water on this map: the workboat is in the test block's basin");
    return FString();
}

bool UDestructSpawner::FindSpot(const FSpot& Want, FVector& Ground, double& YawDeg, FString& Why) const {
    UWorld* W = GetWorld();
    const APlayerController* PC = W ? W->GetFirstPlayerController() : nullptr;
    const ADestructCharacter* Pawn = Player(W);
    if (!PC || !Pawn) {
        Why = TEXT("there's no player");
        return false;
    }
    FVector Eye;
    FRotator View;
    PC->GetPlayerViewPoint(Eye, View);
    const FVector Dir = View.Vector();
    FCollisionQueryParams Q(SCENE_QUERY_STAT(DcSpawnSpot), false, Pawn);
    if (ADestructVehicle* Mine = Pawn->CurrentVehicle()) Q.AddIgnoredActor(Mine);
    constexpr double Reach = 6000.0;  // cm
    // The first thing the view meets: the ground and actors, or a building's structure (which only the debris world has).
    const ADestructDebris* Debris = ADestructDebris::Get(W);
    FHitResult Hit;
    bool bHit = W->LineTraceSingleByChannel(Hit, Eye, Eye + Dir * Reach, ECC_Visibility, Q);
    FVector At = Hit.ImpactPoint, Normal = Hit.ImpactNormal;
    ADestructDebris::FStructureHit Member;
    if (Debris && Debris->TraceStructure(Eye, Eye + Dir * Reach, Member) && (!bHit || Member.Distance < Hit.Distance)) {
        bHit = true;
        At = Member.Point;
        Normal = Member.Normal;
    }
    if (!bHit) {
        Why = TEXT("there's no ground to put it on within 60 m: look at the ground");
        return false;
    }
    // A wall or the side of something: in front of it, by half its width and a bit.
    if (Normal.Z < 0.7) {
        FVector Out(Normal.X, Normal.Y, 0.0);
        if (!Out.Normalize()) Out = -Dir;
        At += Out * (FMath::Max(Want.LengthM, Want.WidthM) * 50.0 + 50.0);
    }
    // Side on to the player (its left, the driver's door, toward them), its near side 1.5 m from them at least.
    YawDeg = View.Yaw - 90.0;
    FVector Ahead(Dir.X, Dir.Y, 0.0);
    if (!Ahead.Normalize()) Ahead = FRotator(0.0, View.Yaw, 0.0).Vector();
    const FVector Feet = Pawn->GetActorLocation();
    const double Clear = Want.WidthM * 50.0 + 150.0;
    if (const double Along = FVector::DotProduct(At - Feet, Ahead); Along < Clear) At += Ahead * (Clear - Along);

    // The basin's water (and its walls) is no place for it.
    const FQuat Turn(FRotator(0.0, YawDeg, 0.0));
    const FVector Fwd = Turn.GetForwardVector() * (Want.LengthM * 50.0), Side = Turn.GetRightVector() * (Want.WidthM * 50.0);
    const FVector Points[5] = {At, At + Fwd + Side, At + Fwd - Side, At - Fwd + Side, At - Fwd - Side};
    if (ADestructWater::Get(W)) {
        const double X0 = (ADestructWater::CentreX - ADestructWater::HalfLength - ADestructWater::Wall) * 100.0;
        const double X1 = (ADestructWater::CentreX + ADestructWater::HalfLength + ADestructWater::Wall) * 100.0;
        const double Y0 = (ADestructWater::CentreY - ADestructWater::HalfWidth - ADestructWater::Wall) * 100.0;
        const double Y1 = (ADestructWater::CentreY + ADestructWater::HalfWidth + ADestructWater::Wall) * 100.0;
        for (const FVector& P : Points)
            if (P.X > X0 && P.X < X1 && P.Y > Y0 && P.Y < Y1) {
                Why = TEXT("that's the basin: vehicles and tanks stand on dry ground (the workboat is under Ships)");
                return false;
            }
    }
    // The ground under its middle and corners: there, and level enough.
    double Lo = TNumericLimits<double>::Max(), Hi = -TNumericLimits<double>::Max();
    for (const FVector& P : Points) {
        FHitResult H;
        if (!W->LineTraceSingleByChannel(H, FVector(P.X, P.Y, At.Z + 400.0), FVector(P.X, P.Y, At.Z - 600.0), ECC_Visibility, Q)) {
            Why = FString::Printf(TEXT("there's no ground under all of the %s there"), *Want.Name);
            return false;
        }
        if (H.GetActor() && (H.GetActor()->IsA<ADestructVehicle>() || H.GetActor()->IsA<ADestructFuel>() ||
                             H.GetActor()->IsA<ADestructBoat>() || H.GetActor()->IsA<ADestructBuilding>())) {
            Why = FString::Printf(TEXT("no room for the %s there: %s is in the way"), *Want.Name, *WhatIs(H.GetActor()));
            return false;
        }
        Lo = FMath::Min(Lo, H.ImpactPoint.Z);
        Hi = FMath::Max(Hi, H.ImpactPoint.Z);
    }
    if (Hi - Lo > Want.MaxStepM * 100.0) {
        Why = FString::Printf(TEXT("the ground isn't level enough there: %.1f m from its low side to its high side (the %s "
                                   "takes %.1f m at most)"),
                              (Hi - Lo) / 100.0, *Want.Name, Want.MaxStepM);
        return false;
    }
    // Room for it: nothing in a box round it from 10 cm over the highest ground to its height.
    const FVector Half(Want.LengthM * 50.0 + 20.0, Want.WidthM * 50.0 + 20.0, Want.HeightM * 50.0);
    TArray<FOverlapResult> Over;
    W->OverlapMultiByObjectType(Over, FVector(At.X, At.Y, Hi + 10.0 + Half.Z), Turn,
                                FCollisionObjectQueryParams(FCollisionObjectQueryParams::AllObjects),
                                FCollisionShape::MakeBox(Half), Q);
    for (const FOverlapResult& O : Over)
        if (O.GetActor() && O.GetActor() != Pawn) {
            Why = FString::Printf(TEXT("no room for the %s there: %s is in the way"), *Want.Name, *WhatIs(O.GetActor()));
            return false;
        }
    // Buildings' members and slabs: a grid of lines through the box, along it and across it 25 cm apart (thinner than
    // any column), low and high.
    if (Debris) {
        const FVector F = Turn.GetForwardVector() * Half.X, R = Turn.GetRightVector() * Half.Y;
        const int32 NF = FMath::Max(2, FMath::CeilToInt(Half.X / 12.5)), NR = FMath::Max(2, FMath::CeilToInt(Half.Y / 12.5));
        for (const double Up : {50.0, FMath::Max(60.0, 2.0 * Half.Z - 30.0)}) {
            const FVector C(At.X, At.Y, Hi + Up);
            bool bStruck = false;
            ADestructDebris::FStructureHit In;
            for (int32 K = 0; K <= NR && !bStruck; ++K)
                bStruck |= Debris->TraceStructure(C + R * (2.0 * K / NR - 1.0) - F, C + R * (2.0 * K / NR - 1.0) + F, In);
            for (int32 K = 0; K <= NF && !bStruck; ++K)
                bStruck |= Debris->TraceStructure(C + F * (2.0 * K / NF - 1.0) - R, C + F * (2.0 * K / NF - 1.0) + R, In);
            if (bStruck) {
                Why = FString::Printf(TEXT("no room for the %s there: a building is in the way"), *Want.Name);
                return false;
            }
        }
    }
    if (const ADestructDebris* D = Debris) {
        double Kg = 0;
        FVector MassAt;
        if (D->MassNear(FVector(At.X, At.Y, Hi), 0.5 * FMath::Max(Want.LengthM, Want.WidthM), Kg, MassAt) > 0 && Kg > 200.0) {
            Why = FString::Printf(TEXT("no room for the %s there: %.0f kg of debris is in the way"), *Want.Name, Kg);
            return false;
        }
    }
    Ground = FVector(At.X, At.Y, Hi);
    return true;
}

bool UDestructSpawner::SpawnProp(int32 Index, FString& What) {
    const TConstArrayView<FDestructProp> Props = DestructProps();
    if (!Props.IsValidIndex(Index)) {
        What = TEXT("no such prop");
        return false;
    }
    const FDestructProp& Prop = Props[Index];
    UWorld* W = GetWorld();
    APlayerController* PC = W->GetFirstPlayerController();
    ADestructDebris* Debris = ADestructDebris::Get(W);
    if (!PC || !Debris) {
        What = TEXT("no player or no debris world");
        return false;
    }
    FVector Eye;
    FRotator View;
    PC->GetPlayerViewPoint(Eye, View);
    const FVector Dir = View.Vector();
    constexpr double Reach = 800.0;  // cm
    // The first thing in the way: the ground and other actors, or a building's structure.
    FVector Hit = Eye + Dir * Reach, Normal = -Dir;
    double Dist = Reach;
    FHitResult WorldHit;
    const FCollisionQueryParams Query(SCENE_QUERY_STAT(DcSpawnProp), false, PC->GetPawn());
    if (W->LineTraceSingleByChannel(WorldHit, Eye, Eye + Dir * Reach, ECC_Visibility, Query)) {
        Dist = WorldHit.Distance;
        Hit = WorldHit.ImpactPoint;
        Normal = WorldHit.ImpactNormal;
    }
    ADestructDebris::FStructureHit StructureHit;
    if (Debris->TraceStructure(Eye, Eye + Dir * Reach, StructureHit) && StructureHit.Distance < Dist) {
        Dist = StructureHit.Distance;
        Hit = StructureHit.Point;
        Normal = StructureHit.Normal;
    }
    // Out from what it hit by half its size, so it starts clear; if that's on top of the player, a step ahead instead.
    const FVector Half = Prop.SizeM * 50.0;  // cm
    FVector At = Dist < Reach ? Hit + Normal * ((Normal.Z > 0.7 ? Half.Z : Half.GetMax()) + 5.0) : Hit;
    const double Clear = Half.Size() + 80.0;
    if (FVector::Dist(At, Eye) < Clear) {
        FVector Ahead(Dir.X, Dir.Y, 0.0);
        if (!Ahead.Normalize()) Ahead = FRotator(0.0, View.Yaw, 0.0).Vector();
        At = Eye + Ahead * Clear;
        At.Z = FMath::Max(At.Z, Hit.Z + Half.Z + 5.0);
    }
    Debris->CoverGround(At, 2400.0);  // (a city map's ground, in the debris world)
    const FTransform Pose(FRotator(0.0, View.Yaw, 0.0), At, Prop.SizeM);  // the debris world's scale is the size in m
    const int32 Slot = Debris->AddPiece(Pose, Prop.MassKg, FVector::ZeroVector, TArrayView<const float>(Prop.Look, 5));
    if (Slot == INDEX_NONE) {
        What = TEXT("the debris world is full");
        return false;
    }
    FSpawned S;
    S.Name = Prop.Name.ToString().ToLower();
    S.Slot = Slot;
    S.Serial = Debris->PieceSerial(Slot);
    Spawned.Add(S);
    What = FString::Printf(TEXT("%s, %.0f kg, at (%.1f, %.1f, %.1f) m"), *Prop.Name.ToString(), Prop.MassKg, At.X / 100,
                           At.Y / 100, At.Z / 100);
    return true;
}

bool UDestructSpawner::Spawn(const FString& Id, FString& What) {
    UWorld* W = GetWorld();
    if (const FString Not = Unavailable(Id); !Not.IsEmpty()) {
        What = Not;
        return false;
    }
    if (Id.StartsWith(TEXT("prop"))) return SpawnProp(FCString::Atoi(*Id.Mid(4)), What);
    if (Id == TEXT("boat")) return GoToBoat(What);
    ADestructDebris* Debris = ADestructDebris::Get(W);
    ADestructFuel* Fuel = ADestructFuel::Get(W, true);
    if (!Debris || !Fuel) {
        What = TEXT("no physics world");
        return false;
    }
    const FDestructSpawnEntry* Entry = Catalog().FindByPredicate([&](const FDestructSpawnEntry& E) { return E.Id == Id; });
    if (!Entry) {
        What = FString::Printf(TEXT("nothing called %s"), *Id);
        return false;
    }
    FSpawned S;
    S.Name = Entry->Name.ToLower();
    FSpot Want;
    Want.Name = S.Name;
    FVector Ground;
    double Yaw = 0;
    for (const FVehicleLook& V : kVehicles) {
        if (Id != V.Id) continue;
        const FString K = V.Kind;
        const dc::softbody::VehicleSpec Spec = K == TEXT("truck") ? dc::softbody::truck()
                                               : K == TEXT("bus")  ? dc::softbody::bus()
                                               : K == TEXT("tanker") ? dc::softbody::tanker()
                                                                     : dc::softbody::sedan();
        Want.LengthM = Spec.length;
        Want.WidthM = Spec.width;
        Want.HeightM = Spec.height;
        Want.MaxStepM = 0.4;  // a kerb under one side is fine
        if (!FindSpot(Want, Ground, Yaw, What)) return false;
        Debris->CoverGround(Ground, 3200.0);
        FString Why;
        ADestructVehicle* Car = ADestructVehicle::Spawn(W, V.Kind, Ground, Yaw, Why);
        if (!Car) {
            What = Why;
            return false;
        }
        S.Vehicle = Car;
        if (Id == TEXT("tanker") || Id == TEXT("lpgtruck")) {
            const bool bLpg = Id == TEXT("lpgtruck");
            const int32 Before = Fuel->NumTanks();
            if (Fuel->AddVehicleTank(Car, bLpg ? dc::fuel::ProductId::Propane : dc::fuel::ProductId::Gasoline,
                                     bLpg ? kLpgTruckFill : kTankerFill) == INDEX_NONE) {
                Car->Remove();
                What = TEXT("its tank couldn't be fitted");
                return false;
            }
            for (int32 T = Before; T < Fuel->NumTanks(); ++T) S.Tanks.Add(T);
        }
        Spawned.Add(S);
        What = FString::Printf(TEXT("%s, %.0f m ahead. Walk up to it and press G to get in; W drives, S brakes, A D steer, "
                                    "Space is the hand brake, G gets out."),
                               *Entry->Name, FVector::Dist2D(Ground, Player(W)->GetActorLocation()) / 100.0);
        UE_LOG(LogDestructSpawn, Log, TEXT("DcSpawn: %s at (%.1f, %.1f, %.2f) m, facing %.0f deg: %s"), *Id, Ground.X / 100,
               Ground.Y / 100, Ground.Z / 100, Yaw, *Car->Describe());
        return true;
    }
    dc::fuel::ProductId P = dc::fuel::ProductId::Gasoline;
    const bool bStore = Id.StartsWith(TEXT("tank-"));
    if ((!bStore && !Id.StartsWith(TEXT("lpgtank-"))) || !ADestructFuel::ParseProduct(Id.Mid(Id.Find(TEXT("-")) + 1), P)) {
        What = FString::Printf(TEXT("nothing called %s"), *Id);
        return false;
    }
    Want.LengthM = bStore ? kStoreD : kBulletL;
    Want.WidthM = bStore ? kStoreD : kBulletD;
    Want.HeightM = bStore ? kStoreH : kBulletD + kSaddle;
    Want.MaxStepM = 0.25;  // its floor or saddles stand flat
    if (!FindSpot(Want, Ground, Yaw, What)) return false;
    Debris->CoverGround(Ground, 2400.0);
    const int32 T = bStore ? Fuel->AddStorageTank(P, Ground, kStoreD, kStoreH, kStoreFill)
                           : Fuel->AddPressureTank(P, Ground + FVector(0, 0, 100.0 * (0.5 * kBulletD + kSaddle)), kBulletL, kBulletD,
                                                   kBulletFill, Yaw);
    if (T == INDEX_NONE) {
        What = TEXT("the tank couldn't be made");
        return false;
    }
    S.Tanks.Add(T);
    Spawned.Add(S);
    What = FString::Printf(TEXT("%s, %.0f m ahead. Hole it with a drill, torch or C4 to let it out."), *Entry->Name,
                           FVector::Dist2D(Ground, Player(W)->GetActorLocation()) / 100.0);
    UE_LOG(LogDestructSpawn, Log, TEXT("DcSpawn: %s at (%.1f, %.1f, %.2f) m: tank %d"), *Id, Ground.X / 100, Ground.Y / 100,
           Ground.Z / 100, T);
    return true;
}

bool UDestructSpawner::GoToBoat(FString& What) {
    UWorld* W = GetWorld();
    ADestructCharacter* P = Player(W);
    if (!P) {
        What = TEXT("there's no player");
        return false;
    }
    if (P->bInVehicle || P->bInCrane) {
        What = TEXT("get out first (G)");
        return false;
    }
    ADestructBoat* Boat = ADestructBoat::Get(W, true);  // (builds the basin and launches it, the first time)
    if (!Boat) {
        What = TEXT("the basin couldn't be built");
        return false;
    }
    // On the quay on the start's side, 3 m back from its edge, looking at the boat.
    const double X = ADestructWater::CentreX + 10.0, Y = ADestructWater::CentreY + ADestructWater::HalfWidth + ADestructWater::Wall + 3.0;
    const FVector To(X * 100.0, Y * 100.0, P->GetCapsuleComponent()->GetScaledCapsuleHalfHeight() + 5.0);
    const FVector Look = FVector(ADestructWater::CentreX + 10.0, ADestructWater::CentreY, ADestructWater::Level) * 100.0 - To;
    const FRotator Facing = Look.Rotation();
    P->TeleportTo(To, FRotator(0.0, Facing.Yaw, 0.0));
    if (APlayerController* PC = W->GetFirstPlayerController()) PC->SetControlRotation(Facing);
    What = TEXT("The workboat. Cut its hull with the grinder, torch or lance, or put C4 on it: holes below the waterline "
                "flood its compartments, and enough of them sink it.");
    UE_LOG(LogDestructSpawn, Log, TEXT("DcSpawn: boat: the player on the quay at (%.1f, %.1f) m; %s"), X, Y, *Boat->Describe());
    return true;
}

bool UDestructSpawner::Present(const FSpawned& S) const {
    UWorld* W = GetWorld();
    if (S.Slot != INDEX_NONE) {
        const ADestructDebris* D = ADestructDebris::Get(W);
        return D && D->HasPiece(S.Slot, S.Serial);
    }
    if (S.Vehicle.IsValid()) return true;
    const ADestructFuel* F = ADestructFuel::Get(W);
    for (const int32 T : S.Tanks)
        if (F && !F->TankGone(T)) return true;
    return false;
}

bool UDestructSpawner::Take(const FSpawned& S) {
    UWorld* W = GetWorld();
    bool bTook = false;
    if (S.Slot != INDEX_NONE)
        if (ADestructDebris* D = ADestructDebris::Get(W)) bTook |= D->RemovePiece(S.Slot, S.Serial);
    if (ADestructFuel* F = ADestructFuel::Get(W))
        for (const int32 T : S.Tanks) bTook |= F->RemoveTank(T);
    if (ADestructVehicle* V = S.Vehicle.Get()) {
        if (ADestructCharacter* P = Player(W); P && P->CurrentVehicle() == V) P->ExitVehicle();
        V->Remove();
        bTook = true;
    }
    return bTook;
}

bool UDestructSpawner::RemoveLast(FString& What) {
    while (Spawned.Num()) {
        const FSpawned S = Spawned.Pop();
        if (Take(S)) {
            What = FString::Printf(TEXT("took away the %s"), *S.Name);
            UE_LOG(LogDestructSpawn, Log, TEXT("DcSpawn: removed the %s; %d left"), *S.Name, Spawned.Num());
            return true;
        }
    }
    What = TEXT("nothing you spawned is left");
    return false;
}

int32 UDestructSpawner::RemoveAll(FString& What) {
    int32 N = 0;
    while (Spawned.Num()) N += Take(Spawned.Pop()) ? 1 : 0;
    What = N ? FString::Printf(TEXT("took away %d thing%s you spawned"), N, N == 1 ? TEXT("") : TEXT("s"))
             : TEXT("nothing you spawned is left");
    UE_LOG(LogDestructSpawn, Log, TEXT("DcSpawn: removed all: %d"), N);
    return N;
}

int32 UDestructSpawner::NumSpawned() {
    Spawned.RemoveAll([this](const FSpawned& S) { return !Present(S); });
    return Spawned.Num();
}

ADestructVehicle* UDestructSpawner::LastVehicle() const {
    for (int32 I = Spawned.Num() - 1; I >= 0; --I)
        if (ADestructVehicle* V = Spawned[I].Vehicle.Get()) return V;
    return nullptr;
}
