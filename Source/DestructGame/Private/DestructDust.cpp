// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Dust clouds (docs/effects.md): ADestructEffects' boxes of DestructCore's dust field, what puts dust into them, and
// how they are drawn. Each box is stepped 20 times a second on a worker, baked into a volume texture (extinction, the
// optical depth to the sun and to the sky, the air's warmth) and ray marched by M_DustVolume on the inside faces of a
// cube the size of the box.
#include "DestructBuilding.h"
#include "DestructEffects.h"

#include "DcConvert.h"
#include "Effects/DustField.h"
#include "Structure/DynamicFrame.h"

#include "Components/DirectionalLightComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/CollisionProfile.h"
#include "Engine/DirectionalLight.h"
#include "Engine/StaticMesh.h"
#include "Engine/VolumeTexture.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "RenderingThread.h"
#include "TextureResource.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructDust, Log, All);

namespace {

TAutoConsoleVariable<float> CVarWindSpeed(TEXT("dc.Wind.Speed"), 3.0f,
                                          TEXT("Wind 10 m above the ground, m/s (3: a light breeze). It carries dust, smoke and fuel vapour and leans flames."));
TAutoConsoleVariable<float> CVarWindDirection(TEXT("dc.Wind.Direction"), 30.0f,
                                              TEXT("Where the wind blows toward, degrees from +X toward +Y."));
TAutoConsoleVariable<int32> CVarDust(TEXT("dc.Dust"), 1, TEXT("1 (default): dust clouds are simulated and drawn; 0: not."));
TAutoConsoleVariable<int32> CVarDustDebug(TEXT("dc.Dust.Debug"), 0,
                                          TEXT("Dust drawing check: 0 (default) as lit; 1 the sun's light reaching each point only (white where "
                                               "the sun gets through, black where the dust shades it); 2 flat white (the opacity alone); 3 the "
                                               "sky's and the ground's light only; 4 half the scene behind, half flat white (the compositing); 5 the "
                                               "opacity as brightness; 6 hidden."));

// Dust from blows: the energy a blow on brittle material (concrete, brick) spends per kg of airborne fines made.
// Making 10-50 um particles of concrete creates 50-240 m^2 of new surface per kg (6 / (rho d)), at 50-100 J/m^2 of
// fracture energy 3-25 kJ/kg; crushing is a few percent efficient at that, so a few hundred kJ per kg of fines. An
// estimate (docs/effects.md): a 10-storey tower's fall (about 1.4 GJ) makes tonnes of dust, a cloud too thick to see
// through for minutes, as real collapses do.
constexpr double kFinesEnergy = 2.0e5;  // J/kg
constexpr double kHeatShare = 0.05;     // of a blow's energy into the air round it as heat (estimate)
constexpr double kBreakFines = 1e-3;    // of a brittle piece's mass, as dust off its fracture (estimate)
constexpr double kLocalMinKg = 0.3;     // the least dust that opens a box of its own (a C4 breach, a slab landing)
constexpr int32 kMaxRegions = 8;
constexpr float kStep = 0.05f;          // s: the fields step 20 times a second

int32 Even(double X, int32 Lo, int32 Hi) { return FMath::Clamp(2 * FMath::RoundToInt32(X / 2), Lo, Hi); }

// The colour of a material's dust as the single-scattering albedo of the cloud: paler and greyer than the face it came
// off, and bright (fine mineral dust scatters 90 % or more of the light it stops).
FVector3f DustAlbedo(const FLinearColor& Colour, bool bBrittle) {
    if (!bBrittle) return FVector3f(0.88f, 0.86f, 0.83f);  // steel and timber crush the concrete they land on
    const FLinearColor Pale = FLinearColor::LerpUsingHSV(Colour, FLinearColor(0.42f, 0.40f, 0.38f), 0.55f);
    const float Top = FMath::Max3(Pale.R, Pale.G, Pale.B);
    return Top > 0 ? FVector3f(Pale.R, Pale.G, Pale.B) * (0.92f / Top) : FVector3f(0.88f);
}

// Tileable noise for the clouds' detail (the billows finer than a dust cell): R inverted Worley noise in three
// octaves (rounded, cauliflower lumps), G value noise in three octaves, B and A value noise in two.
uint32 Hash(uint32 X) {
    X ^= X >> 16;
    X *= 0x7feb352dU;
    X ^= X >> 15;
    X *= 0x846ca68bU;
    X ^= X >> 16;
    return X;
}
float Hash01(int32 X, int32 Y, int32 Z, uint32 Salt) {
    return float(Hash(uint32(X) * 73856093U ^ uint32(Y) * 19349663U ^ uint32(Z) * 83492791U ^ Salt) & 0xFFFFFF) / float(0x1000000);
}
float Worley(const FVector3f& P, int32 Cells, uint32 Salt) {
    const FVector3f Q = P * float(Cells);
    const int32 X = FMath::FloorToInt32(Q.X), Y = FMath::FloorToInt32(Q.Y), Z = FMath::FloorToInt32(Q.Z);
    float Best = 10;
    for (int32 K = -1; K <= 1; ++K)
        for (int32 J = -1; J <= 1; ++J)
            for (int32 I = -1; I <= 1; ++I) {
                const int32 CX = X + I, CY = Y + J, CZ = Z + K;
                const int32 WX = (CX % Cells + Cells) % Cells, WY = (CY % Cells + Cells) % Cells, WZ = (CZ % Cells + Cells) % Cells;
                const FVector3f F(CX + Hash01(WX, WY, WZ, Salt), CY + Hash01(WX, WY, WZ, Salt + 1), CZ + Hash01(WX, WY, WZ, Salt + 2));
                Best = FMath::Min(Best, (F - Q).Size());
            }
    return FMath::Clamp(Best, 0.f, 1.f);
}
float Value(const FVector3f& P, int32 Cells, uint32 Salt) {
    const FVector3f Q = P * float(Cells);
    const int32 X = FMath::FloorToInt32(Q.X), Y = FMath::FloorToInt32(Q.Y), Z = FMath::FloorToInt32(Q.Z);
    auto S = [](float T) { return T * T * (3 - 2 * T); };
    const float FX = S(Q.X - X), FY = S(Q.Y - Y), FZ = S(Q.Z - Z);
    auto At = [&](int32 I, int32 J, int32 K) {
        return Hash01(((X + I) % Cells + Cells) % Cells, ((Y + J) % Cells + Cells) % Cells, ((Z + K) % Cells + Cells) % Cells, Salt);
    };
    const float A = FMath::Lerp(FMath::Lerp(At(0, 0, 0), At(1, 0, 0), FX), FMath::Lerp(At(0, 1, 0), At(1, 1, 0), FX), FY);
    const float B = FMath::Lerp(FMath::Lerp(At(0, 0, 1), At(1, 0, 1), FX), FMath::Lerp(At(0, 1, 1), At(1, 1, 1), FX), FY);
    return FMath::Lerp(A, B, FZ);
}

}  // namespace

UVolumeTexture* ADestructEffects::MakeNoise() {
    constexpr int32 N = 32;
    UVolumeTexture* T = UVolumeTexture::CreateTransient(N, N, N, PF_B8G8R8A8, TEXT("DustNoise"));
    if (!T) return nullptr;
    T->SRGB = false;
    T->AddressMode = TA_Wrap;
    T->Filter = TF_Bilinear;
    FTexture2DMipMap& Mip = T->GetPlatformData()->Mips[0];
    uint8* Data = static_cast<uint8*>(Mip.BulkData.Lock(LOCK_READ_WRITE));
    for (int32 Z = 0; Z < N; ++Z)
        for (int32 Y = 0; Y < N; ++Y)
            for (int32 X = 0; X < N; ++X) {
                const FVector3f P((X + 0.5f) / N, (Y + 0.5f) / N, (Z + 0.5f) / N);
                const float Billow = 0.55f * (1 - Worley(P, 4, 11)) + 0.3f * (1 - Worley(P, 8, 23)) + 0.15f * (1 - Worley(P, 16, 37));
                const float Soft = 0.55f * Value(P, 4, 51) + 0.3f * Value(P, 8, 67) + 0.15f * Value(P, 16, 83);
                // Two more soft fields, independent of G: G, B and A make a vector the renderer bends its lookups by, so a
                // cloud's edge lumps out and in at a few cells' scale.
                const float SoftB = 0.6f * Value(P, 4, 101) + 0.4f * Value(P, 8, 131);
                const float SoftA = 0.6f * Value(P, 4, 151) + 0.4f * Value(P, 8, 181);
                uint8* Px = Data + 4 * (X + N * (Y + N * Z));
                Px[2] = uint8(FMath::Clamp(Billow, 0.f, 1.f) * 255.f + 0.5f);  // (BGRA)
                Px[1] = uint8(FMath::Clamp(Soft, 0.f, 1.f) * 255.f + 0.5f);
                Px[0] = uint8(FMath::Clamp(SoftB, 0.f, 1.f) * 255.f + 0.5f);
                Px[3] = uint8(FMath::Clamp(SoftA, 0.f, 1.f) * 255.f + 0.5f);
            }
    Mip.BulkData.Unlock();
    T->UpdateResource();
    return T;
}

void ADestructEffects::EndPlay(const EEndPlayReason::Type Reason) {
    JoinDust();
    JoinFires();
    Super::EndPlay(Reason);
}

void ADestructEffects::JoinDust() {
    if (DustTask.IsValid()) DustTask.Wait();
    DustTask = UE::Tasks::FTask();
}

int32 ADestructEffects::RegionAt(const FVector& AtM, double Margin) const {
    // The largest box holding it: a building's cloud takes over from a small box opened before it came down. Dust
    // from below a box's floor (rubble resting a little under the ground's level) counts as on its floor.
    int32 Best = INDEX_NONE;
    for (int32 I = 0; I < Regions.Num(); ++I)
        if (Regions[I].Field->contains(Eigen::Vector3d(AtM.X, AtM.Y, FMath::Max(AtM.Z, Regions[I].Field->settings().origin.z() + Margin + 0.01)), Margin) &&
            (Best == INDEX_NONE || Regions[I].Field->settings().cell > Regions[Best].Field->settings().cell))
            Best = I;
    return Best;
}

bool ADestructEffects::StirsAir(const FVector& At) const { return RegionAt(At / 100.0) != INDEX_NONE; }

double ADestructEffects::DustAirborneKg() const {
    const_cast<ADestructEffects*>(this)->JoinDust();  // (the worker writes the totals)
    double Kg = 0;
    for (const FDustRegion& R : Regions) Kg += R.Airborne;
    return Kg;
}

void ADestructEffects::QueueDust(const FVector& AtCm, double RadiusCm, double Kg, double HeatJ, const FLinearColor& Colour, bool bBrittle) {
    if (bDustDisabled || (Kg <= 0 && HeatJ <= 0) || AtCm.ContainsNaN()) return;
    FPendingPuff P;
    P.At = AtCm / 100.0;
    P.Radius = FMath::Max(RadiusCm / 100.0, 0.5);
    P.Kg = Kg;
    P.Heat = HeatJ;
    P.Albedo = DustAlbedo(Colour, bBrittle);
    PendingPuffs.Add(P);
}

void ADestructEffects::Impact(const FVector& At, const FVector& VelocityCmS, double EnergyJ, const FLinearColor& Colour,
                              bool bBrittle, float SizeCm) {
    if (EnergyJ < 300 || At.ContainsNaN()) return;
    const double Kg = EnergyJ / kFinesEnergy * (bBrittle ? 1.0 : 0.3);
    if (RegionAt(At / 100.0) == INDEX_NONE && Kg < kLocalMinKg) {
        // Too little for a box of its own: a few puffs that thin out.
        const FVector3f A = DustAlbedo(Colour, bBrittle) * 0.6f;
        Dust(At, FVector::UpVector, FMath::Clamp(int32(Kg * 60), 2, 8), FLinearColor(A.X, A.Y, A.Z),
             FMath::Clamp(SizeCm, 30.f, 150.f));
    } else {
        QueueDust(At, FMath::Max(SizeCm, 50.f), Kg, kHeatShare * EnergyJ, Colour, bBrittle);
    }
    if (bBrittle) {
        // Grit and flakes off the crushed contact, thrown back up at a fraction of the blow's speed.
        const float Speed = float(FMath::Min(VelocityCmS.Size() * 0.3, 900.0));
        SpawnRubble(At, -0.1f * VelocityCmS, FMath::Clamp(int32(EnergyJ / 3000.0), 0, 24), Colour,
                    FMath::Clamp(0.15f * SizeCm, 2.f, 9.f), Speed);
    }
}

void ADestructEffects::Broke(const FVector& At, const FVector& VelocityCmS, double MassKg, const FLinearColor& Colour,
                             bool bBrittle, float SizeCm) {
    if (!bBrittle || MassKg <= 0 || At.ContainsNaN()) return;
    const double Kg = kBreakFines * MassKg;
    if (RegionAt(At / 100.0) == INDEX_NONE && Kg < kLocalMinKg) {
        const FVector3f A = DustAlbedo(Colour, true) * 0.6f;
        Dust(At, FVector::UpVector, FMath::Clamp(int32(Kg * 40), 1, 4), FLinearColor(A.X, A.Y, A.Z), FMath::Clamp(SizeCm * 0.5f, 30.f, 120.f));
    } else {
        QueueDust(At, FMath::Max(0.5f * SizeCm, 50.f), Kg, 0.0, Colour, true);
    }
    SpawnRubble(At, VelocityCmS, FMath::Clamp(int32(MassKg / 80.0), 1, 10), Colour, FMath::Clamp(0.1f * SizeCm, 2.f, 8.f), 200.f);
}

void ADestructEffects::DragAir(const FVector& At, const FVector& ImpulseNs, const FVector& VelocityCmS) {
    if (bDustDisabled || At.ContainsNaN() || ImpulseNs.ContainsNaN()) return;
    PendingPushes.Add({At / 100.0, ImpulseNs, VelocityCmS / 100.0});
}

void ADestructEffects::BuildingStepped(const ADestructBuilding& B) {
    const dc::structure::DynamicFrame* F = B.Frame.Get();
    if (!F || !B.Members || bDustDisabled) return;
    const FTransform& X = B.Members->GetComponentTransform();
    TArray<FVector3f>& Prev = NodeVelocities.FindOrAdd(&B);
    const int32 N = int32(F->nodeCount());
    const bool bHad = Prev.Num() == N;
    Prev.SetNumZeroed(N);
    const FLinearColor Colour = ADestructBuilding::MaterialColour(
        B.System == EDestructSystem::BrickWalkup ? EDestructMaterial::Masonry : EDestructMaterial::Concrete);
    const bool bStirs = RegionAt(X.GetLocation() / 100.0) != INDEX_NONE;
    const float Dt = FMath::Max(GetWorld()->GetDeltaSeconds(), 1e-3f);
    float Fastest = 0;
    FBox Box(ForceInit);
    for (int32 I = 0; I < N; ++I) {
        const double M = F->nodeMass(uint32(I));
        const FVector3f V(X.TransformVectorNoScale(B.NodeVelocity(uint32(I))));  // cm/s
        const FVector3f V0 = Prev[I];
        Prev[I] = M > 0 ? V : FVector3f::ZeroVector;
        if (M <= 0) continue;
        const FVector At = X.TransformPosition(B.NodeLocal(uint32(I)));
        Box += At;
        const float Speed = V.Size();
        Fastest = FMath::Max(Fastest, Speed);
        // The floor round a node, from its mass: a floor of slab, beams and fit-out weighs about 500 kg/m^2 (estimate:
        // a 150 mm slab is 360, steel and finishes the rest), so a node of M kg stands for about M / 500 m^2 of it.
        const double Area = M / 500.0;
        // A moving floor drags the air with it (a flat plate broadside, Cd about 1.2): falling floors drive the air
        // down and, at the ground or the floor below, out sideways, which is what throws a collapse's dust outward.
        if (bStirs && Speed > 300.f)
            DragAir(At, FVector(V) * (0.5 * 1.2 * 1.2 * Area * (Speed / 100.0) * Dt / 100.0), FVector(V));
        // A blow: the node lost speed fast (over 4 m/s within the frame), as a floor does landing on the one below.
        const float Lost = V0.SizeSquared() - V.SizeSquared();
        if (!bHad || Lost <= 0 || (V - V0).Size() < 400.f) continue;
        const double E = 0.5 * M * Lost * 1e-4;  // J
        if (E > 2000) Impact(At, FVector(V0), E, Colour, true, float(100.0 * FMath::Sqrt(Area / PI)));
    }
    // A building coming down gets a box of its own over it, wide enough for the cloud to spread and rise.
    // (Asked for here, opened at the next StepDust: the boxes may be stepping on the worker now.)
    if (Fastest < 500.f || !Box.IsValid) return;
    for (const FDustRegion& R : Regions)
        if (R.Building.Get() == &B) return;
    for (const FPendingOpen& P : PendingOpens)
        if (P.Building.Get() == &B) return;
    const double Width = FMath::Max(Box.GetSize().X, Box.GetSize().Y) / 100.0, Height = Box.GetSize().Z / 100.0;
    const double Length = FMath::Max3(6.0 * Width, 4.0 * Height, 160.0);
    const double Cell = FMath::Clamp(Length / 64.0, 2.5, 12.0);
    PendingOpens.Add({Box.GetCenter() / 100.0, Box.Min.Z / 100.0, Length, FMath::Max(2.5 * Height, 60.0), Cell, &B});
}

int32 ADestructEffects::OpenRegion(const FVector& CentreM, double GroundZM, double LengthM, double HeightM, double CellM,
                                   const ADestructBuilding* For) {
    if (!DustMaterial) {
        UE_LOG(LogDestructDust, Warning, TEXT("M_DustVolume is missing (tools/editor/make_effects.py): no dust clouds"));
        bDustDisabled = true;
        return INDEX_NONE;
    }
    if (!NoiseTexture) NoiseTexture = MakeNoise();
    if (Regions.Num() >= kMaxRegions) {
        // Full: the thinnest box that wasn't opened for a building goes.
        int32 Thin = INDEX_NONE;
        for (int32 I = 0; I < Regions.Num(); ++I)
            if (!Regions[I].Building.IsValid() && (Thin == INDEX_NONE || Regions[I].Airborne < Regions[Thin].Airborne)) Thin = I;
        if (Thin == INDEX_NONE) return INDEX_NONE;
        CloseRegion(Thin);
    }
    dc::effects::DustSettings S;
    S.cell = CellM;
    S.nx = S.ny = Even(LengthM / CellM, 16, 64);
    S.nz = Even(HeightM / CellM, 12, 48);
    S.origin = Eigen::Vector3d(CentreM.X - 0.5 * S.nx * CellM, CentreM.Y - 0.5 * S.ny * CellM, GroundZM);
    FDustRegion R;
    R.Field = MakeShared<dc::effects::DustField>(S);
    R.Building = For;
    UVolumeTexture* T = UVolumeTexture::CreateTransient(S.nx, S.ny, S.nz, PF_FloatRGBA);
    if (!T) return INDEX_NONE;
    T->SRGB = false;
    T->AddressMode = TA_Clamp;
    T->Filter = TF_Bilinear;
    T->UpdateResource();
    UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(DustMaterial, this);
    const FVector Size = FVector(S.nx, S.ny, S.nz) * CellM * 100.0;
    const FVector Min = FVector(S.origin.x(), S.origin.y(), S.origin.z()) * 100.0;
    M->SetTextureParameterValue(TEXT("Dust"), T);
    if (NoiseTexture) M->SetTextureParameterValue(TEXT("Noise"), NoiseTexture);
    M->SetVectorParameterValue(TEXT("BoxMin"), FLinearColor(Min.X, Min.Y, Min.Z, 0));
    M->SetVectorParameterValue(TEXT("BoxSize"), FLinearColor(Size.X, Size.Y, Size.Z, 0));
    M->SetVectorParameterValue(TEXT("Dims"), FLinearColor(S.nx, S.ny, S.nz, 0));
    UStaticMeshComponent* Box = NewObject<UStaticMeshComponent>(this);
    Box->SetMobility(EComponentMobility::Movable);
    Box->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube")));
    Box->SetMaterial(0, M);
    Box->SetCollisionProfileName(UCollisionProfile::NoCollision_ProfileName);
    Box->SetCanEverAffectNavigation(false);
    Box->SetCastShadow(false);
    // Drawn with ordinary blending, not as Nanite: Unreal 5.9 draws translucent Nanite meshes through its
    // order-independent translucency (AVBOIT, r.AVBOIT.Nanite), which files the whole march's opacity at the box's back
    // face and dims the dust by its own opacity there (black where it is thickest).
    Box->bForceDisableNanite = true;
    Box->bVisibleInRayTracing = false;
    Box->bAffectDynamicIndirectLighting = false;
    Box->bAffectDistanceFieldLighting = false;
    Box->SetupAttachment(RootComponent);
    Box->RegisterComponent();
    Box->SetWorldTransform(FTransform(FQuat::Identity, Min + 0.5 * Size, Size / 100.0));
    Regions.Add(MoveTemp(R));
    DustTextures.Add(T);
    DustMaterials.Add(M);
    DustBoxes.Add(Box);
    UE_LOG(LogDestructDust, Log, TEXT("dust box %d opened%s: %.0f x %.0f x %.0f m in %.1f m cells, at %.0f %.0f %.0f m"),
           Regions.Num() - 1, For ? *FString::Printf(TEXT(" for %s"), *For->GetName()) : TEXT(""), Size.X / 100, Size.Y / 100,
           Size.Z / 100, CellM, CentreM.X, CentreM.Y, GroundZM);
    return Regions.Num() - 1;
}

void ADestructEffects::CloseRegion(int32 I) {
    UE_LOG(LogDestructDust, Log, TEXT("dust box %d closed after %.0f s: %.0f kg put in, %.0f kg settled"), I,
           Regions[I].Field->time(), Regions[I].Field->put(), Regions[I].Field->deposited());
    if (UStaticMeshComponent* Box = DustBoxes[I]) Box->DestroyComponent();
    Regions.RemoveAt(I);
    DustTextures.RemoveAt(I);
    DustMaterials.RemoveAt(I);
    DustBoxes.RemoveAt(I);
}

void ADestructEffects::UpdateLight() {
    // The sun as the scene's directional light shows it (intensity in lux, through the atmosphere). The sky's light
    // comes from the scene's sky light, in the material (M_DustVolume).
    for (TActorIterator<ADirectionalLight> It(GetWorld()); It; ++It) {
        const UDirectionalLightComponent* L = Cast<UDirectionalLightComponent>(It->GetLightComponent());
        if (!L || !L->IsVisible()) continue;
        SunDir = -L->GetForwardVector();
        FLinearColor T(1, 1, 1);
        for (TActorIterator<ASkyAtmosphere> Sky(GetWorld()); Sky; ++Sky)
            if (USkyAtmosphereComponent* A = Sky->GetComponent())
                T = A->GetAtmosphereTransmitanceOnGroundAtPlanetTop(const_cast<UDirectionalLightComponent*>(L));
        SunLux = L->GetLightColor() * T * L->Intensity;
        break;
    }
}

void ADestructEffects::StepDust(float Dt) {
    if (CVarDust.GetValueOnGameThread() == 0 || bDustDisabled) {
        PendingPuffs.Reset();
        PendingPushes.Reset();
        return;
    }
    JoinDust();
    // What the last step baked, to the textures.
    for (int32 I = 0; I < Regions.Num(); ++I) {
        FDustRegion& R = Regions[I];
        if (!R.bBaked) continue;
        R.bBaked = false;
        UVolumeTexture* T = DustTextures[I];
        const dc::effects::DustSettings& S = R.Field->settings();
        if (UStaticMeshComponent* Box = DustBoxes[I]; Box && !Box->GetComponentLocation().Equals(R.BakedMin + 0.5 * Box->GetComponentScale() * 100.0, 1.0)) {
            // The box moved with its cloud: the drawing data are for where it is now.
            DustMaterials[I]->SetVectorParameterValue(TEXT("BoxMin"), FLinearColor(R.BakedMin.X, R.BakedMin.Y, R.BakedMin.Z, 0));
            Box->SetWorldLocation(R.BakedMin + 0.5 * Box->GetComponentScale() * 100.0);
        }
        DustMaterials[I]->SetVectorParameterValue(TEXT("CloudLo"), FLinearColor(R.BakedLo.X, R.BakedLo.Y, R.BakedLo.Z, 0));
        DustMaterials[I]->SetVectorParameterValue(TEXT("CloudHi"), FLinearColor(R.BakedHi.X, R.BakedHi.Y, R.BakedHi.Z, 0));
        TArray<FFloat16>* Data = new TArray<FFloat16>(MoveTemp(R.Baked));
        const int32 NX = S.nx, NY = S.ny, NZ = S.nz;
        ENQUEUE_RENDER_COMMAND(DcDustUpload)([T, Data, NX, NY, NZ](FRHICommandListImmediate& RHICmdList) {
            const FTextureResource* Res = T ? T->GetResource() : nullptr;
            if (Res && Res->TextureRHI && Data->Num() == 4 * NX * NY * NZ) {
                const FUpdateTextureRegion3D Box(0, 0, 0, 0, 0, 0, NX, NY, NZ);
                RHICmdList.UpdateTexture3D(Res->TextureRHI, 0, Box, NX * 8, NX * NY * 8, reinterpret_cast<const uint8*>(Data->GetData()));
            }
            delete Data;
        });
    }
    for (const FPendingOpen& P : PendingOpens)
        if (P.Building.IsValid()) OpenRegion(P.Centre, P.Ground, P.Length, P.Height, P.Cell, P.Building.Get());
    PendingOpens.Reset();
    // Dust and pushes collected since, to the boxes they fall in; dust outside every box opens one.
    for (const FPendingPuff& P : PendingPuffs) {
        int32 I = RegionAt(P.At);
        if (I == INDEX_NONE) {
            if (P.Kg < kLocalMinKg) continue;
            FHitResult Hit;
            const FVector At = P.At * 100.0;
            const double Ground = GetWorld()->LineTraceSingleByChannel(Hit, At + FVector(0, 0, 50), At - FVector(0, 0, 20000), ECC_WorldStatic)
                                      ? Hit.ImpactPoint.Z / 100.0
                                      : 0.0;
            I = OpenRegion(FVector(P.At.X, P.At.Y, Ground), Ground, 48.0, 24.0, 1.5, nullptr);
            if (I == INDEX_NONE) continue;
            UE_LOG(LogDestructDust, Log, TEXT("  for %.1f kg of dust from %s at (%.0f, %.0f, %.0f) m, %.1f m across"), P.Kg,
                   P.Heat > 0 ? TEXT("a blow") : TEXT("a break"), P.At.X, P.At.Y, P.At.Z, 2 * P.Radius);
        }
        FDustRegion& R = Regions[I];
        R.Field->addDust({Eigen::Vector3d(P.At.X, P.At.Y, P.At.Z), P.Radius, P.Kg, P.Heat});
        R.AlbedoSum += P.Albedo * float(P.Kg);
        R.AlbedoKg += P.Kg;
    }
    PendingPuffs.Reset();
    for (const FPendingPush& P : PendingPushes)
        if (const int32 I = RegionAt(P.At); I != INDEX_NONE) {
            dc::effects::AirPush Push;
            Push.at = Eigen::Vector3d(P.At.X, P.At.Y, P.At.Z);
            Push.impulse = Eigen::Vector3d(P.Impulse.X, P.Impulse.Y, P.Impulse.Z);
            Push.velocity = Eigen::Vector3d(P.Velocity.X, P.Velocity.Y, P.Velocity.Z);
            Regions[I].Field->pushAir(Push);
        }
    PendingPushes.Reset();
    // Boxes whose cloud has gone close.
    for (int32 I = Regions.Num() - 1; I >= 0; --I) {
        FDustRegion& R = Regions[I];
        R.Quiet = R.MaxExtinction < 0.002f && R.Field->time() > 5.0 ? R.Quiet + Dt : 0.f;
        if (R.Quiet > 10.f) CloseRegion(I);
    }
    for (auto It = NodeVelocities.CreateIterator(); It; ++It)
        if (!It->Key.IsValid()) It.RemoveCurrent();
    if (Regions.Num() == 0) return;
    UpdateLight();
    const float Wind = CVarWindSpeed.GetValueOnGameThread(), Dir = FMath::DegreesToRadians(CVarWindDirection.GetValueOnGameThread());
    const Eigen::Vector3d W(Wind * FMath::Cos(Dir), Wind * FMath::Sin(Dir), 0);
    for (int32 I = 0; I < Regions.Num(); ++I) {
        UMaterialInstanceDynamic* M = DustMaterials[I];
        const FDustRegion& R = Regions[I];
        const FVector3f A = R.AlbedoKg > 0 ? R.AlbedoSum / float(R.AlbedoKg) : FVector3f(0.88f, 0.86f, 0.83f);
        M->SetVectorParameterValue(TEXT("Sun"), FLinearColor(SunDir.X, SunDir.Y, SunDir.Z, 0));
        M->SetVectorParameterValue(TEXT("SunE"), SunLux);
        M->SetVectorParameterValue(TEXT("Albedo"), FLinearColor(A.X, A.Y, A.Z, 0));
        M->SetVectorParameterValue(TEXT("Wind"), FLinearColor(W.x(), W.y(), 0.0, 0));
        M->SetScalarParameterValue(TEXT("Debug"), float(CVarDustDebug.GetValueOnGameThread()));
    }
    // The next step, on a worker, to be picked up next frame.
    DustClock += Dt;
    if (DustClock < kStep) return;
    const double Step = FMath::Min(DustClock, 2 * kStep);
    DustClock = 0;
    const Eigen::Vector3d ToSun(SunDir.X, SunDir.Y, SunDir.Z);
    DustTask = UE::Tasks::Launch(
        UE_SOURCE_LOCATION,
        [this, Step, W, ToSun] {
            const double T0 = FPlatformTime::Seconds();
            static thread_local std::vector<float> Out;
            for (FDustRegion& R : Regions) {
                // Keep a drifting cloud inside its box: once its centre is a sixth of the box from the middle, the box
                // moves (in whole air cells) to centre it again.
                if (R.bCloud) {
                    const dc::effects::DustSettings& S0 = R.Field->settings();
                    const double H = R.Field->airCell();
                    const double OX = R.CloudCentre.X - (S0.origin.x() + 0.5 * S0.nx * S0.cell);
                    const double OY = R.CloudCentre.Y - (S0.origin.y() + 0.5 * S0.ny * S0.cell);
                    if (FMath::Sqrt(OX * OX + OY * OY) > S0.nx * S0.cell / 6.0)
                        R.Field->shift(int32(FMath::RoundToDouble(OX / H)), int32(FMath::RoundToDouble(OY / H)), W);
                }
                R.Field->step(Step, W);
                R.Field->bake(ToSun, Out);
                R.Baked.SetNumUninitialized(int32(Out.size()));
                for (int32 K = 0; K < R.Baked.Num(); ++K) R.Baked[K] = FFloat16(Out[std::size_t(K)]);
                R.bBaked = true;
                const dc::effects::DustSettings& S = R.Field->settings();
                R.BakedMin = FVector(S.origin.x(), S.origin.y(), S.origin.z()) * 100.0;
                const dc::effects::DustField::Shape Sh = R.Field->shape(
                    S.origin + Eigen::Vector3d(0.5 * S.nx * S.cell, 0.5 * S.ny * S.cell, 0), 0.01);
                R.Airborne = R.Field->airborne();
                R.MaxExtinction = float(Sh.maxExtinction);
                R.Top = float(Sh.top - S.origin.z());
                R.Reach = float(Sh.reach);
                R.PeakKg = FMath::Max(R.PeakKg, R.Airborne);
                R.bCloud = Sh.cells > 0;
                R.CloudCentre = FVector(Sh.centre.x(), Sh.centre.y(), Sh.centre.z());
                const Eigen::Vector3d Lo = (Sh.lo - S.origin) * 100.0, Hi = (Sh.hi - S.origin) * 100.0;
                R.BakedLo = FVector(Lo.x(), Lo.y(), Lo.z());
                R.BakedHi = FVector(Hi.x(), Hi.y(), Hi.z());
            }
            DustStepMs = (FPlatformTime::Seconds() - T0) * 1e3;
        },
        UE::Tasks::ETaskPriority::BackgroundHigh);
}

FString ADestructEffects::DescribeDust() const {
    const_cast<ADestructEffects*>(this)->JoinDust();
    FString S = FString::Printf(TEXT("dust: %d boxes, %.0f kg in the air, last step %.2f ms; rubble: %d fragments"), Regions.Num(),
                                DustAirborneKg(), DustStepMs, RubbleLive);
    S += FString::Printf(TEXT("; sun: toward (%.2f, %.2f, %.2f), %.0f lux"), SunDir.X, SunDir.Y, SunDir.Z, SunLux.G);
    for (int32 I = 0; I < Regions.Num(); ++I) {
        const FDustRegion& R = Regions[I];
        const dc::effects::DustSettings& D = R.Field->settings();
        S += FString::Printf(TEXT("\n  box %d%s: %.0f m across in %.1f m cells, middle at (%.0f, %.0f) m, %.0f s: %.0f kg put in, ")
                                 TEXT("%.0f in the air, %.0f settled, %.0f gone out of the box; cloud top %.0f m, reach %.0f m, densest %.3f /m"),
                             I, R.Building.IsValid() ? *FString::Printf(TEXT(" (%s)"), *R.Building->GetName()) : TEXT(""),
                             D.nx * D.cell, D.cell, D.origin.x() + 0.5 * D.nx * D.cell, D.origin.y() + 0.5 * D.ny * D.cell,
                             R.Field->time(), R.Field->put(), R.Airborne, R.Field->deposited(), R.Field->exited(), R.Top,
                             R.Reach, R.MaxExtinction);
    }
    return S;
}
