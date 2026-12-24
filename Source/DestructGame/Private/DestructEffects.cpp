// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructEffects.h"

#include "DestructDebris.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "Components/PointLightComponent.h"
#include "Engine/CollisionProfile.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Materials/MaterialInterface.h"
#include "UObject/ConstructorHelpers.h"

namespace {
constexpr int32 kLights = 4;

UInstancedStaticMeshComponent* MakeMesh(AActor* Owner, const TCHAR* Name, UStaticMesh* Mesh, UMaterialInterface* Mat) {
    UInstancedStaticMeshComponent* C = Owner->CreateDefaultSubobject<UInstancedStaticMeshComponent>(Name);
    C->SetMobility(EComponentMobility::Movable);
    C->SetStaticMesh(Mesh);
    if (Mat) C->SetMaterial(0, Mat);
    C->NumCustomDataFloats = 4;  // RGB and the glow's intensity or the smoke's opacity
    C->SetCollisionProfileName(UCollisionProfile::NoCollision_ProfileName);
    C->SetCanEverAffectNavigation(false);
    C->SetCastShadow(false);
    C->bAffectDynamicIndirectLighting = false;
    C->bAffectDistanceFieldLighting = false;
    return C;
}
}  // namespace

ADestructEffects::ADestructEffects() {
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PostUpdateWork;
    static ConstructorHelpers::FObjectFinder<UStaticMesh> SphereFinder(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> GlowFinder(TEXT("/Game/Destruct/M_EffectGlow.M_EffectGlow"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> SmokeFinder(TEXT("/Game/Destruct/M_EffectSmoke.M_EffectSmoke"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeFinder(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> StructureFinder(TEXT("/Game/Destruct/M_Structure.M_Structure"));
    // Made by tools/editor/make_effects.py; referenced here so it is packaged and its shaders compile with the level's.
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> DustFinder(TEXT("/Game/Destruct/M_DustVolume.M_DustVolume"));
    DustMaterial = DustFinder.Succeeded() ? DustFinder.Object : nullptr;
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> FlameFinder(TEXT("/Game/Destruct/M_FlameVolume.M_FlameVolume"));
    FlameMaterial = FlameFinder.Succeeded() ? FlameFinder.Object : nullptr;
    GlowMesh = MakeMesh(this, TEXT("Glow"), SphereFinder.Object, GlowFinder.Succeeded() ? GlowFinder.Object : nullptr);
    // Each mesh is sorted as one: glows are drawn after the smoke, or a few puffs in front would hide them all.
    GlowMesh->SetTranslucentSortPriority(1);
    RootComponent = GlowMesh;
    SmokeMesh = MakeMesh(this, TEXT("Smoke"), SphereFinder.Object, SmokeFinder.Succeeded() ? SmokeFinder.Object : nullptr);
    SmokeMesh->SetupAttachment(GlowMesh);
    // Rubble: the engine's cube in the structure's material (RGB, metallic, roughness from instance data), casting
    // shadows like the debris, left out of Lumen's scene like the debris (decisions.md, 2026-12-19).
    RubbleMesh = MakeMesh(this, TEXT("Rubble"), CubeFinder.Object, StructureFinder.Succeeded() ? StructureFinder.Object : nullptr);
    RubbleMesh->SetupAttachment(GlowMesh);
    RubbleMesh->NumCustomDataFloats = 5;
    RubbleMesh->SetCastShadow(true);
    for (int32 I = 0; I < kLights; ++I) {
        UPointLightComponent* L = CreateDefaultSubobject<UPointLightComponent>(*FString::Printf(TEXT("Flash%d"), I));
        L->SetupAttachment(GlowMesh);
        L->SetMobility(EComponentMobility::Movable);
        L->SetIntensityUnits(ELightUnits::Candelas);
        L->SetIntensity(0.f);
        L->SetCastShadows(false);
        L->SetVisibility(false);
        L->SetLightColor(FLinearColor(1.0f, 0.72f, 0.42f));
        Lights.Add(L);
    }
    Flashes.SetNum(kLights);
}

ADestructEffects* ADestructEffects::Get(UWorld* World) {
    if (!World || !World->IsGameWorld()) return nullptr;
    if (TActorIterator<ADestructEffects> It(World); It) return *It;
    FActorSpawnParameters P;
    P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    return World->SpawnActor<ADestructEffects>(FVector::ZeroVector, FRotator::ZeroRotator, P);
}

float ADestructEffects::Rand() {
    Seed ^= Seed << 13;
    Seed ^= Seed >> 17;
    Seed ^= Seed << 5;
    return float(Seed & 0xFFFFFF) / float(0x1000000);
}

namespace {
// A unit vector within HalfAngle of Dir, spread evenly over that cap.
FVector InCone(const FVector& Dir, float HalfAngleDeg, float U, float V) {
    const FVector D = Dir.GetSafeNormal(1e-6, FVector::UpVector);
    const float CosMax = FMath::Cos(FMath::DegreesToRadians(HalfAngleDeg));
    const float C = 1.0f - U * (1.0f - CosMax), S = FMath::Sqrt(FMath::Max(0.0f, 1.0f - C * C));
    const float Phi = 2.0f * PI * V;
    FVector A, B;
    D.FindBestAxisVectors(A, B);
    return (D * C + (A * FMath::Cos(Phi) + B * FMath::Sin(Phi)) * S).GetSafeNormal();
}
}  // namespace

void ADestructEffects::Explosion(const FVector& At, const FVector& Normal, double KgTnt, const FLinearColor& Dust) {
    // Sizes from the charge: a high-explosive fireball is two to three W^(1/3) m across (W kg of TNT) and lasts a
    // tenth of a second or so; smoke and dust start about as big and spread to a few times that. The rest is looks.
    const float W13 = float(FMath::Pow(FMath::Max(KgTnt, 0.01), 1.0 / 3.0));
    const float R = 100.0f * W13;  // fireball radius, cm
    const float Push = FMath::Sqrt(W13);
    const FVector N = Normal.GetSafeNormal(1e-6, FVector::UpVector);
    Flash(At + N * 0.5f * R, 3.0e6f * W13 * W13, 4000.0f * W13, 0.12f);
    auto Spawn = [this](TArray<FParticle>& To, int32 Max, const FParticle& P) {
        if (To.Num() < Max) To.Add(P);
    };
    // The fireball: a cluster of hot blobs over the half space in front of the surface, white-yellow in the middle,
    // orange outside.
    for (int32 I = 0; I < 18; ++I) {
        FParticle P;
        const bool bCore = I < 4;
        P.P = At + N * 0.4f * R + InCone(N, 85.f, Rand(), Rand()) * Rand() * (bCore ? 0.3f : 0.8f) * R;
        P.Size0 = (bCore ? 0.6f : 0.4f) * R;
        P.Size1 = (bCore ? 1.6f : 1.0f + 0.8f * Rand()) * R;
        P.Grow = 0.03f;
        // A real one is gone in a few hundredths of a second, under two frames at 60 fps: held for about ten frames
        // here so it is seen at all.
        P.Life = (bCore ? 0.1f : 0.14f) + 0.1f * Rand() + 0.03f * W13;
        // Luminance, cd/m^2: a wall in this sun (75000 lux) is about 1e4. A detonation's fireball (3000 K and more) is
        // hundreds of times that; anything past a few tens of times shows as blown-out white-yellow anyway.
        P.Peak = bCore ? 2e5f : 6e4f;
        P.Colour = bCore ? FLinearColor(1.0f, 0.85f, 0.6f) : FLinearColor(1.0f, 0.38f + 0.2f * Rand(), 0.1f);
        Spawn(Glows, kMaxGlows, P);
    }
    const int32 Embers = FMath::Min(150, 40 + int32(30 * W13));
    for (int32 I = 0; I < Embers; ++I) {
        FParticle P;
        P.P = At + N * 5.0f;
        P.V = InCone(N, 85.f, Rand(), Rand()) * (1500.f + 3000.f * Rand()) * Push;
        P.Size0 = P.Size1 = 3.0f + 4.0f * Rand();
        P.Grow = 0.01f;
        P.Life = 0.4f + 0.8f * Rand();
        P.Drag = 1.5f;
        P.Gravity = 980.f;
        P.Peak = 5e4f;
        P.Colour = FLinearColor(1.0f, 0.45f + 0.2f * Rand(), 0.12f);
        Spawn(Glows, kMaxGlows, P);
    }
    const int32 Puffs = FMath::Min(30, 8 + int32(4 * W13));
    for (int32 I = 0; I < Puffs; ++I) {
        FParticle P;
        const FVector D = InCone(N, 75.f, Rand(), Rand());
        P.P = At + N * 0.4f * R + D * Rand() * 0.4f * R;
        P.V = D * (150.f + 250.f * Rand()) * Push;
        P.Size0 = 0.6f * R;
        P.Size1 = (1.6f + 1.0f * Rand()) * R;
        P.Grow = 1.2f;
        P.Life = 5.f + 3.f * Rand();
        P.Drag = 1.6f;
        P.Gravity = -45.f;  // the hot gas rises
        P.Peak = 0.75f;
        P.FadeIn = 0.15f + 0.15f * Rand();  // the fireball cools into it
        const float G = 0.035f + 0.03f * Rand();
        P.Colour = FLinearColor(G, G * 0.92f, G * 0.85f);
        Spawn(Smokes, kMaxSmokes, P);
    }
    if (Dust.A > 0) {
        // Dust of brick or concrete is paler and greyer than the face it came off.
        const FLinearColor Pale = FLinearColor::LerpUsingHSV(Dust, FLinearColor(0.42f, 0.40f, 0.38f), 0.55f);
        const int32 Clouds = FMath::Min(40, 10 + int32(6 * W13));
        for (int32 I = 0; I < Clouds; ++I) {
            FParticle P;
            const FVector D = InCone(I % 3 == 0 ? -N : N, 85.f, Rand(), Rand());  // out of both faces of what it broke
            P.P = At + D * Rand() * 0.4f * R;
            P.V = D * (200.f + 350.f * Rand()) * Push;
            P.Size0 = 0.4f * R;
            P.Size1 = (1.4f + 1.2f * Rand()) * R;
            P.Grow = 1.5f;
            P.Life = 6.f + 4.f * Rand();
            P.Drag = 1.4f;
            P.Gravity = 10.f;  // settles, slowly
            P.Peak = 0.5f;
            P.FadeIn = 0.08f + 0.12f * Rand();
            const float L = 0.9f + 0.25f * Rand();
            P.Colour = FLinearColor(Pale.R * L, Pale.G * L, Pale.B * L);
            Spawn(Smokes, kMaxSmokes, P);
        }
        // The breach's concrete or brick, pulverised: about ten times the charge's mass of it as fine dust (an estimate,
        // docs/effects.md), and grit thrown out of the crater.
        QueueDust(At + N * 0.4f * R, 1.5f * R, 10.0 * KgTnt, 0.0, Dust, true);
        SpawnRubble(At + N * 5.0f, N * 400.f * Push, FMath::Min(120, 30 + int32(40 * W13)), Dust, 6.f, 1200.f * Push);
    }
    // About half of the charge's energy (4.6 MJ per kg of TNT) ends up as heat in the air round it: the hot gas rises.
    QueueDust(At + N * 0.4f * R, 1.5f * R, 0.0, 0.5 * 4.6e6 * KgTnt, Dust, true);
}

void ADestructEffects::Sparks(const FVector& At, const FVector& Dir, int32 Count, double SpeedCmS, float HalfAngleDeg,
                              const FLinearColor& Colour) {
    for (int32 I = 0; I < Count && Glows.Num() < kMaxGlows; ++I) {
        FParticle P;
        P.P = At;
        P.V = InCone(Dir, HalfAngleDeg, Rand(), Rand()) * float(SpeedCmS) * (0.5f + 0.7f * Rand());
        P.Size0 = P.Size1 = 1.0f + 1.5f * Rand();
        P.Grow = 0.01f;
        P.Life = 0.25f + 0.55f * Rand();
        P.Drag = 1.8f;
        P.Gravity = 980.f;
        P.Peak = 5e4f;  // cd/m^2: steel sparks at 1500-2000 K, a few times as bright as a sunlit wall
        P.Colour = Colour;
        Glows.Add(P);
    }
}

void ADestructEffects::Dust(const FVector& At, const FVector& Dir, int32 Count, const FLinearColor& Colour, float SizeCm) {
    for (int32 I = 0; I < Count && Smokes.Num() < kMaxSmokes; ++I) {
        FParticle P;
        const bool bChip = (I % 2) == 1;  // every other one a chip: small, nearly opaque, falling
        P.P = At;
        P.V = InCone(Dir, bChip ? 50.f : 70.f, Rand(), Rand()) * (bChip ? 300.f + 400.f * Rand() : 80.f + 180.f * Rand());
        P.Size0 = bChip ? 1.0f + 1.5f * Rand() : 0.3f * SizeCm;
        P.Size1 = bChip ? P.Size0 : (1.0f + 1.0f * Rand()) * SizeCm;
        P.Grow = bChip ? 0.01f : 0.8f;
        P.Life = bChip ? 0.6f + 0.5f * Rand() : 1.5f + 1.5f * Rand();
        P.Drag = bChip ? 0.3f : 2.5f;
        P.Gravity = bChip ? 980.f : 20.f;
        P.Peak = bChip ? 1.0f : 0.45f;
        const float L = bChip ? 0.7f : 1.0f + 0.2f * Rand();
        P.Colour = FLinearColor(Colour.R * L, Colour.G * L, Colour.B * L);
        Smokes.Add(P);
    }
}

void ADestructEffects::Glow(const FVector& At, float RadiusCm, const FLinearColor& Colour, float Intensity, float Life) {
    if (Glows.Num() >= kMaxGlows) return;
    FParticle P;
    P.P = At;
    P.Size0 = P.Size1 = 2.0f * RadiusCm;
    P.Grow = 0.01f;
    P.Life = Life;
    P.Peak = Intensity;
    P.Colour = Colour;
    Glows.Add(P);
}

void ADestructEffects::Flash(const FVector& At, float Candela, float RadiusCm, float Life) {
    // The light that has least left in it.
    int32 Best = 0;
    float Left = TNumericLimits<float>::Max();
    for (int32 I = 0; I < Flashes.Num(); ++I) {
        const float L = Flashes[I].Life <= Flashes[I].Age ? 0.f : Flashes[I].Peak * (1.f - Flashes[I].Age / Flashes[I].Life);
        if (L < Left) Left = L, Best = I;
    }
    Flashes[Best] = {0.f, Life, Candela};
    UPointLightComponent* L = Lights[Best];
    L->SetWorldLocation(At);
    L->SetAttenuationRadius(RadiusCm);
    L->SetIntensity(Candela);
    L->SetVisibility(true);
}

void ADestructEffects::Move(TArray<FParticle>& Parts, float Dt) {
    for (int32 I = Parts.Num() - 1; I >= 0; --I) {
        FParticle& P = Parts[I];
        P.Age += Dt;
        if (P.Age >= P.Life) {
            Parts.RemoveAtSwap(I, EAllowShrinking::No);
            continue;
        }
        P.V *= FMath::Exp(-P.Drag * Dt);
        P.V.Z -= P.Gravity * Dt;
        P.P += P.V * Dt;
        if (P.P.Z < 0.5f * P.Size0 && P.Gravity > 0) {  // the ground: sparks and chips bounce off it, losing most
            P.P.Z = 0.5f * P.Size0;
            if (P.V.Z < 0) P.V.Z *= -0.3f;
            P.V.X *= 0.6f;
            P.V.Y *= 0.6f;
        }
    }
}

void ADestructEffects::Draw(UInstancedStaticMeshComponent* Mesh, const TArray<FParticle>& Parts, bool bGlow) {
    const int32 N = Parts.Num(), Have = Mesh->GetInstanceCount();
    if (N == 0) {
        if (Have > 0) Mesh->ClearInstances();
        return;
    }
    if (Have < N) {
        TArray<FTransform> More;
        More.Init(FTransform::Identity, N - Have);
        Mesh->AddInstances(More, false, true, false);
    } else if (Have > N) {
        TArray<int32> Gone;
        for (int32 I = N; I < Have; ++I) Gone.Add(I);
        Mesh->RemoveInstances(Gone);
    }
    TArray<FTransform> Xf;
    Xf.SetNum(N);
    for (int32 I = 0; I < N; ++I) {
        const FParticle& P = Parts[I];
        const float A = P.Age / P.Life;
        const float D = P.Size0 + (P.Size1 - P.Size0) * (1.0f - FMath::Exp(-P.Age / FMath::Max(P.Grow, 1e-3f)));
        Xf[I] = FTransform(FQuat::Identity, P.P, FVector(D / 100.0f));  // the engine's sphere is 1 m across
        // Glow fades as it cools; smoke thickens at once and thins out over its life.
        const float Level =
            bGlow ? P.Peak * (1.0f - A) * (1.0f - A) : P.Peak * FMath::Min(1.0f, P.Age / P.FadeIn) * FMath::Pow(1.0f - A, 1.5f);
        const float Data[4] = {P.Colour.R, P.Colour.G, P.Colour.B, Level};
        Mesh->SetCustomData(I, MakeArrayView(Data, 4), false);
    }
    Mesh->BatchUpdateInstancesTransforms(0, Xf, true, true, true);
}

void ADestructEffects::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    // A slow frame (a blast's own, with its cuts and debris) slows the effects down rather than skipping a
    // fireball that lasts a few frames.
    const float Dt = FMath::Min(DeltaSeconds, 1.0f / 30.0f);
    Move(Glows, Dt);
    Move(Smokes, Dt);
    Draw(GlowMesh, Glows, true);
    Draw(SmokeMesh, Smokes, false);
    MoveRubble(Dt);
    StepDust(DeltaSeconds);
    StepFires(DeltaSeconds);
    for (int32 I = 0; I < Flashes.Num(); ++I) {
        FFlash& F = Flashes[I];
        if (F.Life <= 0) continue;
        F.Age += Dt;
        if (F.Age >= F.Life) {
            F.Life = 0;
            Lights[I]->SetIntensity(0.f);
            Lights[I]->SetVisibility(false);
            continue;
        }
        const float A = 1.0f - F.Age / F.Life;
        Lights[I]->SetIntensity(F.Peak * A * A);
    }
}

// --- Rubble -----------------------------------------------------------------------------------------------------

namespace {
const FTransform kHiddenRubble(FQuat::Identity, FVector(0, 0, -100000.0), FVector(1e-4));
constexpr float kRubbleLife = 240.f, kRubbleLifeUp = 30.f, kRubbleFade = 8.f;  // s lying, s lying above the ground, s shrinking
}  // namespace

float ADestructEffects::FloorUnder(const FVector& At) const {
    // The ground (Unreal's collision: the map's ground and terrain) and the members and slabs (the debris world's
    // solids: the buildings have no collision of their own). A collapse strikes hundreds of times a frame, so floors
    // found lately within 3 m are used again, and at most 16 traces are made a frame.
    for (const FVector4f& C : FloorCache)
        if (FMath::Square(C.X - At.X) + FMath::Square(C.Y - At.Y) < 9e4f && C.W <= At.Z + 10.f && C.Z >= At.Z - 300.f) return C.W;
    if (FloorTraces >= 16) {
        float Best = 0.f, BestD = TNumericLimits<float>::Max();
        for (const FVector4f& C : FloorCache)
            if (const float D = FMath::Square(C.X - At.X) + FMath::Square(C.Y - At.Y); D < BestD && C.W <= At.Z + 10.f) Best = C.W, BestD = D;
        return Best;
    }
    ++FloorTraces;
    float Floor = -1e7f;
    FHitResult Hit;
    FCollisionQueryParams Q(SCENE_QUERY_STAT(DcRubbleFloor), false);
    if (GetWorld()->LineTraceSingleByChannel(Hit, At + FVector(0, 0, 50), At - FVector(0, 0, 20000), ECC_WorldStatic, Q))
        Floor = float(Hit.ImpactPoint.Z);
    else
        Floor = 0.f;
    if (const ADestructDebris* D = ADestructDebris::Get(GetWorld())) {
        ADestructDebris::FStructureHit S;
        if (D->TraceStructure(At + FVector(0, 0, 20), At - FVector(0, 0, 20000), S) && S.Normal.Z > 0.5)
            Floor = FMath::Max(Floor, float(S.Point.Z));
    }
    if (FloorCache.Num() < 64) FloorCache.Add(FVector4f(At.X, At.Y, At.Z, Floor));
    else FloorCache[FloorCacheNext++ % 64] = FVector4f(At.X, At.Y, At.Z, Floor);
    return Floor;
}

void ADestructEffects::SpawnRubble(const FVector& At, const FVector& VelocityCmS, int32 Count, const FLinearColor& Colour,
                                   float SizeCm, float SpeedCmS) {
    Count = FMath::Min(Count, 800 - RubbleSpawnedThisFrame);
    if (!RubbleMesh || Count <= 0) return;
    RubbleSpawnedThisFrame += Count;
    if (RubbleOrder.Num() > 4 * kMaxRubble) {
        // The spawn order (one entry a spawn) rebuilt from the live fragments, oldest first, so it stays small.
        TArray<int32> Live;
        for (int32 S = 0; S < Rubble.Num(); ++S)
            if (Rubble[S].State != 0) Live.Add(S);
        Live.Sort([this](int32 A, int32 B) { return Rubble[A].Age > Rubble[B].Age; });
        RubbleOrder = MoveTemp(Live);
        RubbleHead = 0;
    }
    const float Floor = FloorUnder(At);
    for (int32 I = 0; I < Count; ++I) {
        int32 S = INDEX_NONE;
        if (FreeRubble.Num() > 0) S = FreeRubble.Pop(EAllowShrinking::No);
        else if (Rubble.Num() < kMaxRubble) S = Rubble.AddDefaulted();
        else {
            // Full: the oldest goes.
            while (RubbleHead < RubbleOrder.Num() && Rubble[RubbleOrder[RubbleHead]].State == 0) ++RubbleHead;
            if (RubbleHead >= RubbleOrder.Num()) break;
            S = RubbleOrder[RubbleHead++];  // (still live: the new fragment takes its place in the count)
            if (RubbleHead > 4096 && RubbleHead * 2 > RubbleOrder.Num()) {
                RubbleOrder.RemoveAt(0, RubbleHead, EAllowShrinking::No);
                RubbleHead = 0;
            }
        }
        FRubble& R = Rubble[S];
        // Many small, few large: up to SizeCm (below the debris' 10 cm), flakes rather than cubes.
        const float Big = SizeCm * (0.15f + 0.85f * Rand() * Rand());
        R.Size = FVector3f(Big, Big * (0.45f + 0.55f * Rand()), Big * (0.25f + 0.45f * Rand()));
        R.P = At + InCone(FVector::UpVector, 180.f, Rand(), Rand()) * Rand() * 2.0f * SizeCm;
        R.V = VelocityCmS + InCone(FVector::UpVector, 75.f, Rand(), Rand()) * SpeedCmS * (0.25f + 0.75f * Rand());
        R.Q = FQuat(InCone(FVector::UpVector, 180.f, Rand(), Rand()), 2.f * PI * Rand());
        R.Spin = InCone(FVector::UpVector, 180.f, Rand(), Rand()) * 25.f * Rand();
        R.Floor = Floor;
        R.Age = 0;
        if (R.State == 0) ++RubbleLive;
        R.State = 1;
        RubbleOrder.Add(S);
        RubbleDirty.Add(S);
        if (S >= RubbleMesh->GetInstanceCount()) {
            TArray<FTransform> More;
            More.Init(kHiddenRubble, S + 1 - RubbleMesh->GetInstanceCount());
            RubbleMesh->AddInstances(More, false, true, false);
        }
        const float L = 0.7f + 0.4f * Rand();
        const float Look[5] = {Colour.R * L, Colour.G * L, Colour.B * L, 0.f, 0.92f};
        RubbleMesh->SetCustomData(S, MakeArrayView(Look, 5), false);
    }
    if (RubbleHead > 8192 && RubbleHead * 2 > RubbleOrder.Num()) {
        RubbleOrder.RemoveAt(0, RubbleHead);
        RubbleHead = 0;
    }
}

void ADestructEffects::MoveRubble(float Dt) {
    RubbleSpawnedThisFrame = 0;
    FloorTraces = 0;
    if ((++FloorCacheNext & 63) == 0) FloorCache.Reset();  // (floors change as buildings fall: kept about a second)
    for (int32 S = 0; S < Rubble.Num(); ++S) {
        FRubble& R = Rubble[S];
        if (R.State == 0) continue;
        R.Age += Dt;
        if (R.State == 1) {
            // Ballistic: a 1-5 cm fragment's air drag is small over a fall of a few metres.
            R.V.Z -= 980.f * Dt;
            R.P += R.V * Dt;
            if (const float Rate = float(R.Spin.Size()); Rate > 0) R.Q = FQuat(R.Spin / Rate, Rate * Dt) * R.Q;
            const float Rest = R.Floor + 0.4f * R.Size.Z;
            if (R.P.Z <= Rest) {
                R.P.Z = Rest;
                if (R.V.Z > -150.f) {  // too slow to bounce: it lies there
                    R.State = 2;
                    R.Age = 0;
                    R.V = FVector::ZeroVector;
                    R.Spin = FVector::ZeroVector;
                } else {
                    R.V.Z *= -0.25f;
                    R.V.X *= 0.45f;
                    R.V.Y *= 0.45f;
                    R.Spin *= 0.5f;
                }
            }
            RubbleDirty.Add(S);
            continue;
        }
        // Lying: it stays a few minutes, less where it may have lost what held it (on a floor of a building that
        // falls later: it isn't told), then shrinks away.
        const float Life = R.Floor > 50.f ? kRubbleLifeUp : kRubbleLife;
        if (R.Age > Life) {
            if (R.Age > Life + kRubbleFade) {
                R.State = 0;
                --RubbleLive;
                FreeRubble.Add(S);
            }
            RubbleDirty.Add(S);
        }
    }
    if (RubbleDirty.Num() == 0) return;
    RubbleDirty.Sort();
    int32 Lo = RubbleDirty[0], Hi = FMath::Min(RubbleDirty.Last(), RubbleMesh->GetInstanceCount() - 1);
    auto Xf = [this](int32 S) {
        const FRubble& R = Rubble[S];
        if (R.State == 0) return kHiddenRubble;
        const float Life = R.Floor > 50.f ? kRubbleLifeUp : kRubbleLife;
        const float Shrink = R.State == 2 && R.Age > Life ? FMath::Max(0.f, 1.f - (R.Age - Life) / kRubbleFade) : 1.f;
        return FTransform(R.Q, R.P, FVector(R.Size) * (Shrink / 100.f));  // the engine's cube is 1 m
    };
    if (Hi >= Lo && RubbleDirty.Num() * 4 >= Hi - Lo + 1) {
        TArray<FTransform> Range;
        Range.SetNumUninitialized(Hi - Lo + 1);
        for (int32 S = Lo; S <= Hi; ++S) Range[S - Lo] = Xf(S);
        RubbleMesh->BatchUpdateInstancesTransforms(Lo, Range, true, false, false);
    } else {
        int32 Last = -1;
        for (const int32 S : RubbleDirty)
            if (S != Last && S <= Hi) RubbleMesh->UpdateInstanceTransform(S, Xf(S), true, false, false), Last = S;
    }
    RubbleDirty.Reset();
}
