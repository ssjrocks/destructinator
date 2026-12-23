// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructKit.h"

#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"

namespace {

const TCHAR* const kNames[] = {TEXT("Box"),         TEXT("BoxChamfer"), TEXT("Cornice"),   TEXT("WindowFrame"), TEXT("Chunk"),
                               TEXT("ConcreteEnd"), TEXT("SlabEdge"),   TEXT("BrickCluster"), TEXT("BrickFew"), TEXT("SteelI"),
                               TEXT("SteelBox"),    TEXT("TimberEnd"),  TEXT("GlassShard"),
                               TEXT("GlassPane")};
static_assert(UE_ARRAY_COUNT(kNames) == static_cast<int32>(EKitMesh::Count), "a name for every kit mesh");

FString MeshPath(EKitMesh Kind) {
    const FString Name = FString(TEXT("SM_Kit")) + kNames[static_cast<int32>(Kind)];
    return FString::Printf(TEXT("/Game/Destruct/Kit/%s.%s"), *Name, *Name);
}

constexpr const TCHAR* kMaterialPath = TEXT("/Game/Destruct/Kit/M_Kit.M_Kit");

}  // namespace

namespace DestructKit {

const TCHAR* MeshName(EKitMesh Kind) { return kNames[static_cast<int32>(Kind)]; }

UStaticMesh* Mesh(EKitMesh Kind) {
    // (Found in memory once loaded; LOAD_NoWarn: the kit may not have been made yet, and the cube stands in.)
    if (UStaticMesh* M = LoadObject<UStaticMesh>(nullptr, *MeshPath(Kind), nullptr, LOAD_NoWarn | LOAD_Quiet)) return M;
    return LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
}

UMaterialInterface* Material() {
    if (UMaterialInterface* M = LoadObject<UMaterialInterface>(nullptr, kMaterialPath, nullptr, LOAD_NoWarn | LOAD_Quiet)) return M;
    return LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
}

bool IsMade() {
    return LoadObject<UMaterialInterface>(nullptr, kMaterialPath, nullptr, LOAD_NoWarn | LOAD_Quiet) &&
           LoadObject<UStaticMesh>(nullptr, *MeshPath(EKitMesh::GlassShard), nullptr, LOAD_NoWarn | LOAD_Quiet);
}

void SetFrame(FKitLook& Look, const FTransform& Box) {
    const FQuat Q = Box.GetRotation();
    const FVector A[3] = {Q.GetAxisX(), Q.GetAxisY(), Q.GetAxisZ()};
    const FVector Corner = Box.TransformPosition(FVector(-50.0)) / 100.0;
    uint8 UpIdx = 2, Bits = 0;
    double Most = -1;
    for (int32 I = 0; I < 3; ++I) {
        if (FMath::Abs(A[I].Z) > Most) Most = FMath::Abs(A[I].Z), UpIdx = static_cast<uint8>(I);
        const FVector Ab = A[I].GetAbs();
        const int32 K = Ab.X >= Ab.Y && Ab.X >= Ab.Z ? 0 : (Ab.Y >= Ab.Z ? 1 : 2);
        const bool bAgainst = A[I][K] < 0;
        if (bAgainst) Bits |= 1 << I;
        const double D = FVector::DotProduct(Corner, A[I]);
        Look.Offset[I] = static_cast<float>(bAgainst ? -D : D);
    }
    Look.Up = static_cast<uint8>(UpIdx + 3 * Bits);
}

void Shift(FKitLook& Look, int32 Axis, float Metres) {
    if (Axis < 0 || Axis > 2) return;
    const bool bAgainst = ((Look.Up / 3) >> Axis) & 1;
    Look.Offset[Axis] += bAgainst ? -Metres : Metres;
}

FTransform WithUpAxis(const FTransform& Box, int32 UpIdx) {
    UpIdx = FMath::Clamp(UpIdx, 0, 2);
    if (UpIdx == 2) return Box;
    const FQuat Q = Box.GetRotation();
    const FVector S = Box.GetScale3D();
    const FVector A[3] = {Q.GetAxisX(), Q.GetAxisY(), Q.GetAxisZ()};
    const int32 I = (UpIdx + 1) % 3, J = (UpIdx + 2) % 3;  // (A_I, A_J, A_Up) keeps the hand of (X, Y, Z)
    FVector X = A[I], Y = A[J];
    double SX = S[I], SY = S[J];
    if (SY > SX) {
        X = A[J], Y = -A[I];
        Swap(SX, SY);
    }
    return FTransform(FMatrix(X, Y, A[UpIdx], FVector::ZeroVector).ToQuat(), Box.GetLocation(), FVector(SX, SY, S[UpIdx]));
}

FTransform HalfTurn(const FTransform& Box, int32 Axis) {
    const FVector Local = Axis == 0 ? FVector::XAxisVector : Axis == 1 ? FVector::YAxisVector : FVector::ZAxisVector;
    return FTransform(Box.GetRotation() * FQuat(Local, UE_DOUBLE_PI), Box.GetLocation(), Box.GetScale3D());
}

}  // namespace DestructKit
