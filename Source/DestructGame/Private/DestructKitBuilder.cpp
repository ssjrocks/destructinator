// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The kit's meshes, made in code (docs/kit.md). In the editor, the console command dc.MakeKit makes them as Nanite
// static meshes under /Game/Destruct/Kit; tools/editor/make_kit.py runs it and saves them. Every mesh fills the box
// from -50 to 50 cm (the 1 m unit), so an instance's scale is its size in metres.
//
// UV0 holds each vertex's place across the unit box along its face's two axes, UV1 the face's normal axis and a flag
// for M_Kit (0 the surface as made, 1 broken, 2 bar steel, 3 mortar, 4 + r a modelled brick of shade r): the material
// works out real sizes from the instance's scale, so one mesh serves every size.
#include "DestructKit.h"

#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
#include "Engine/StaticMesh.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInterface.h"
#include "MeshDescription.h"
#include "StaticMeshAttributes.h"
#include "UObject/Package.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructKit, Log, All);

namespace {

float Hash(uint32 A, uint32 B = 0, uint32 C = 0, uint32 Seed = 0) {
    uint32 H = A * 0x9E3779B1u ^ (B + 0x7F4A7C15u) * 0x85EBCA77u ^ (C + 0x165667B1u) * 0xC2B2AE3Du ^ (Seed + 1u) * 0x27D4EB2Fu;
    H ^= H >> 15;
    H *= 0x2C1B3C6Du;
    H ^= H >> 12;
    H *= 0x297A2D39u;
    H ^= H >> 15;
    return static_cast<float>(H & 0xFFFFFFu) / static_cast<float>(0x1000000u);
}

// Triangles in cm, wound so that (B - A) x (C - A) points out of the surface. (They go to Unreal as A, C, B: its
// meshes take the cross product the other way round, StaticMeshOperations.cpp.)
struct FKitBuilder {
    struct FVert {
        FVector3f P, N;
        FVector2f UV0, UV1;
    };
    TArray<FVert> V;

    static int32 FaceAxis(const FVector3f& N) {
        const FVector3f A = N.GetAbs();
        return A.X >= A.Y && A.X >= A.Z ? 0 : (A.Y >= A.Z ? 1 : 2);
    }
    void Add(const FVector3f& P, const FVector3f& N, int32 Axis, float Flag) {
        const int32 IA = Axis == 0 ? 1 : 0, IB = Axis == 2 ? 1 : 2;
        V.Add({P, N, FVector2f(P[IA] / 100.f + 0.5f, P[IB] / 100.f + 0.5f), FVector2f(static_cast<float>(Axis), Flag)});
    }
    void Tri(const FVector3f& A, const FVector3f& B, const FVector3f& C, float Flag) {
        FVector3f N = FVector3f::CrossProduct(B - A, C - A);
        if (N.SizeSquared() < 1e-8f) return;
        N.Normalize();
        const int32 Axis = FaceAxis(N);
        Add(A, N, Axis, Flag);
        Add(B, N, Axis, Flag);
        Add(C, N, Axis, Flag);
    }
    // A triangle turned to face Out.
    void TriOut(const FVector3f& A, const FVector3f& B, const FVector3f& C, const FVector3f& Out, float Flag) {
        if (FVector3f::DotProduct(FVector3f::CrossProduct(B - A, C - A), Out) >= 0.f) Tri(A, B, C, Flag);
        else Tri(A, C, B, Flag);
    }
    // A quad (corners in order round it) turned to face Out.
    void Quad(const FVector3f& A, const FVector3f& B, const FVector3f& C, const FVector3f& D, const FVector3f& Out, float Flag) {
        TriOut(A, B, C, Out, Flag);
        TriOut(A, C, D, Out, Flag);
    }
    void Box(const FVector3f& Lo, const FVector3f& Hi, float Flag) {
        auto P = [&](int X, int Y, int Z) { return FVector3f(X ? Hi.X : Lo.X, Y ? Hi.Y : Lo.Y, Z ? Hi.Z : Lo.Z); };
        Quad(P(1, 0, 0), P(1, 1, 0), P(1, 1, 1), P(1, 0, 1), FVector3f(1, 0, 0), Flag);
        Quad(P(0, 0, 0), P(0, 1, 0), P(0, 1, 1), P(0, 0, 1), FVector3f(-1, 0, 0), Flag);
        Quad(P(0, 1, 0), P(1, 1, 0), P(1, 1, 1), P(0, 1, 1), FVector3f(0, 1, 0), Flag);
        Quad(P(0, 0, 0), P(1, 0, 0), P(1, 0, 1), P(0, 0, 1), FVector3f(0, -1, 0), Flag);
        Quad(P(0, 0, 1), P(1, 0, 1), P(1, 1, 1), P(0, 1, 1), FVector3f(0, 0, 1), Flag);
        Quad(P(0, 0, 0), P(1, 0, 0), P(1, 1, 0), P(0, 1, 0), FVector3f(0, 0, -1), Flag);
    }
    // A bar of radius R from A to B, eight-sided, capped.
    void Bar(const FVector3f& A, const FVector3f& B, float R, float Flag) {
        const FVector3f D = (B - A).GetSafeNormal();
        const FVector3f U = FVector3f::CrossProduct(D, FMath::Abs(D.Z) < 0.9f ? FVector3f(0, 0, 1) : FVector3f(1, 0, 0)).GetSafeNormal();
        const FVector3f W = FVector3f::CrossProduct(D, U);
        constexpr int32 N = 8;
        for (int32 K = 0; K < N; ++K) {
            const float T0 = 2.f * UE_PI * K / N, T1 = 2.f * UE_PI * (K + 1) / N;
            const FVector3f R0 = (U * FMath::Cos(T0) + W * FMath::Sin(T0)) * R, R1 = (U * FMath::Cos(T1) + W * FMath::Sin(T1)) * R;
            Quad(A + R0, B + R0, B + R1, A + R1, (R0 + R1).GetSafeNormal(), Flag);
            TriOut(B, B + R0, B + R1, D, Flag);
            TriOut(A, A + R0, A + R1, -D, Flag);
        }
    }
    // A thin plate along X from -50 to a ragged end: across axis Ac (1 Y or 2 Z) from A0 to A1 in M strips, thickness
    // axis Th from T0 to T1. EndX: M + 1 ends of the strips' edges (the torn end, flagged broken).
    void RaggedPlate(int32 Ac, float A0, float A1, int32 Th, float T0, float T1, const TArray<float>& EndX) {
        const int32 M = EndX.Num() - 1;
        auto P = [&](float X, float A, float T) {
            FVector3f R(X, 0, 0);
            R[Ac] = A;
            R[Th] = T;
            return R;
        };
        FVector3f OutTh(0), OutAc(0);
        OutTh[Th] = 1.f;
        OutAc[Ac] = 1.f;
        for (int32 K = 0; K < M; ++K) {
            const float Aa = FMath::Lerp(A0, A1, float(K) / M), Ab = FMath::Lerp(A0, A1, float(K + 1) / M);
            for (const float T : {T0, T1})
                Quad(P(-50, Aa, T), P(-50, Ab, T), P(EndX[K + 1], Ab, T), P(EndX[K], Aa, T), T == T1 ? OutTh : -OutTh, 0.f);
            Quad(P(EndX[K], Aa, T0), P(EndX[K + 1], Ab, T0), P(EndX[K + 1], Ab, T1), P(EndX[K], Aa, T1), FVector3f(1, 0, 0), 1.f);
        }
        Quad(P(-50, A0, T0), P(EndX[0], A0, T0), P(EndX[0], A0, T1), P(-50, A0, T1), -OutAc, 0.f);
        Quad(P(-50, A1, T0), P(EndX[M], A1, T0), P(EndX[M], A1, T1), P(-50, A1, T1), OutAc, 0.f);
        Quad(P(-50, A0, T0), P(-50, A1, T0), P(-50, A1, T1), P(-50, A0, T1), FVector3f(-1, 0, 0), 0.f);
    }
};

void MakeBox(FKitBuilder& B) { B.Box(FVector3f(-50), FVector3f(50), 0.f); }

void MakeBoxChamfer(FKitBuilder& B) {
    constexpr float H = 50.f, K = 47.f;  // chamfer 3 % of the size
    auto Pt = [&](int32 Ax, const FIntVector& S) {
        FVector3f P(S.X * K, S.Y * K, S.Z * K);
        P[Ax] = S[Ax] * H;
        return P;
    };
    // Faces.
    for (int32 Ax = 0; Ax < 3; ++Ax)
        for (const int32 Sg : {-1, 1}) {
            const int32 A1 = (Ax + 1) % 3, A2 = (Ax + 2) % 3;
            FIntVector C[4];
            const int32 Ring[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
            for (int32 I = 0; I < 4; ++I) {
                C[I] = FIntVector(0);
                C[I][Ax] = Sg;
                C[I][A1] = Ring[I][0];
                C[I][A2] = Ring[I][1];
            }
            FVector3f Out(0);
            Out[Ax] = float(Sg);
            B.Quad(Pt(Ax, C[0]), Pt(Ax, C[1]), Pt(Ax, C[2]), Pt(Ax, C[3]), Out, 0.f);
        }
    // Edges: between the faces of axes Ax and Ay, along the third.
    for (int32 Ax = 0; Ax < 3; ++Ax) {
        const int32 Ay = (Ax + 1) % 3, Az = (Ax + 2) % 3;
        for (const int32 S1 : {-1, 1})
            for (const int32 S2 : {-1, 1}) {
                FIntVector Lo(0), Hi(0);
                Lo[Ax] = Hi[Ax] = S1;
                Lo[Ay] = Hi[Ay] = S2;
                Lo[Az] = -1;
                Hi[Az] = 1;
                FVector3f Out(0);
                Out[Ax] = float(S1);
                Out[Ay] = float(S2);
                B.Quad(Pt(Ax, Lo), Pt(Ax, Hi), Pt(Ay, Hi), Pt(Ay, Lo), Out, 0.f);
            }
    }
    // Corners.
    for (const int32 SX : {-1, 1})
        for (const int32 SY : {-1, 1})
            for (const int32 SZ : {-1, 1}) {
                const FIntVector C(SX, SY, SZ);
                B.TriOut(Pt(0, C), Pt(1, C), Pt(2, C), FVector3f(SX, SY, SZ), 0.f);
            }
}

// A simple polygon (counter-clockwise) cut into triangles by ear clipping: indices, three a triangle.
TArray<int32> EarClip(const TArray<FVector2f>& P) {
    TArray<int32> Idx, Out;
    for (int32 I = 0; I < P.Num(); ++I) Idx.Add(I);
    auto Cross = [](const FVector2f& A, const FVector2f& B, const FVector2f& C) {
        return (B.X - A.X) * (C.Y - A.Y) - (B.Y - A.Y) * (C.X - A.X);
    };
    int32 Guard = 0;
    while (Idx.Num() > 3 && Guard++ < 10000) {
        const int32 M = Idx.Num();
        bool bCut = false;
        for (int32 I = 0; I < M && !bCut; ++I) {
            const int32 A = Idx[(I + M - 1) % M], B = Idx[I], C = Idx[(I + 1) % M];
            if (Cross(P[A], P[B], P[C]) <= 1e-6f) continue;  // reflex
            bool bInside = false;
            for (const int32 O : Idx) {
                if (O == A || O == B || O == C) continue;
                if (Cross(P[A], P[B], P[O]) >= 0 && Cross(P[B], P[C], P[O]) >= 0 && Cross(P[C], P[A], P[O]) >= 0) {
                    bInside = true;
                    break;
                }
            }
            if (bInside) continue;
            Out.Append({A, B, C});
            Idx.RemoveAt(I);
            bCut = true;
        }
        if (!bCut) break;
    }
    if (Idx.Num() == 3) Out.Append({Idx[0], Idx[1], Idx[2]});
    return Out;
}

void MakeCornice(FKitBuilder& B) {
    // The profile in (out from the wall, up), 0-1: a frieze band, a cove out to the corona's soffit, the corona's
    // face, and an ogee crown leaning out over it; back along the top to the wall.
    TArray<FVector2f> P = {{0.f, 0.f}, {0.12f, 0.f}, {0.12f, 0.18f}, {0.16f, 0.20f}};
    for (int32 T = 1; T <= 8; ++T) {
        const float A = 0.5f * UE_PI * T / 8;
        P.Add({0.45f - 0.29f * FMath::Cos(A), 0.20f + 0.20f * FMath::Sin(A)});
    }
    P.Append({{0.90f, 0.42f}, {0.90f, 0.62f}, {0.93f, 0.62f}, {0.93f, 0.64f}});
    for (int32 T = 1; T <= 10; ++T) {
        const float S = T / 10.f;
        P.Add({0.93f + 0.07f * S * S * (3.f - 2.f * S), 0.64f + 0.30f * S});
    }
    P.Append({{1.f, 1.f}, {0.f, 1.f}});
    for (FVector2f& Q : P) Q = Q * 100.f - FVector2f(50.f);
    const int32 N = P.Num();
    for (int32 I = 0; I < N; ++I) {
        const FVector2f A = P[I], C = P[(I + 1) % N];
        const FVector2f D = C - A;
        const FVector3f Out(0.f, D.Y, -D.X);  // right of the way round a counter-clockwise outline
        B.Quad(FVector3f(-50, A.X, A.Y), FVector3f(50, A.X, A.Y), FVector3f(50, C.X, C.Y), FVector3f(-50, C.X, C.Y), Out, 0.f);
    }
    const TArray<int32> T = EarClip(P);
    for (int32 K = 0; K + 2 < T.Num(); K += 3)
        for (const float X : {-50.f, 50.f})
            B.TriOut(FVector3f(X, P[T[K]].X, P[T[K]].Y), FVector3f(X, P[T[K + 1]].X, P[T[K + 1]].Y),
                     FVector3f(X, P[T[K + 2]].X, P[T[K + 2]].Y), FVector3f(X > 0 ? 1.f : -1.f, 0, 0), 0.f);
}

void MakeWindowFrame(FKitBuilder& B) {
    constexpr float W = 5.f;  // bars, % of the window's size
    B.Box(FVector3f(-50, -50, -50), FVector3f(-50 + W, 50, 50), 0.f);
    B.Box(FVector3f(50 - W, -50, -50), FVector3f(50, 50, 50), 0.f);
    B.Box(FVector3f(-50 + W, -50, 50 - W), FVector3f(50 - W, 50, 50), 0.f);
    B.Box(FVector3f(-50 + W, -50, -50), FVector3f(50 - W, 50, -50 + W), 0.f);
    B.Box(FVector3f(-50 + W, -25, -1.5f), FVector3f(50 - W, 25, 1.5f), 0.f);  // meeting rail
}

void MakeChunk(FKitBuilder& B) {
    // The cube's surface as a grid, every point pulled in by its own amount (more at edges and corners): a broken lump.
    constexpr int32 N = 6;
    auto Point = [&](int32 I, int32 J, int32 K) {
        FVector3f P(-50.f + 100.f * I / N, -50.f + 100.f * J / N, -50.f + 100.f * K / N);
        const int32 OnEdge = (I == 0 || I == N) + (J == 0 || J == N) + (K == 0 || K == N);
        const float D = 0.04f + 0.20f * Hash(I, J, K, 11) + (OnEdge >= 2 ? 0.08f * Hash(I, J, K, 12) : 0.f) + (OnEdge == 3 ? 0.12f : 0.f);
        return P * (1.f - D);
    };
    for (int32 Ax = 0; Ax < 3; ++Ax)
        for (const int32 Sg : {0, N}) {
            FVector3f Out(0);
            Out[Ax] = Sg ? 1.f : -1.f;
            for (int32 U = 0; U < N; ++U)
                for (int32 W = 0; W < N; ++W) {
                    auto G = [&](int32 A, int32 C) {
                        FIntVector L(0);
                        L[Ax] = Sg;
                        L[(Ax + 1) % 3] = A;
                        L[(Ax + 2) % 3] = C;
                        return Point(L.X, L.Y, L.Z);
                    };
                    const FVector3f P00 = G(U, W), P10 = G(U + 1, W), P11 = G(U + 1, W + 1), P01 = G(U, W + 1);
                    if ((U + W) % 2) {
                        B.TriOut(P00, P10, P11, Out, 1.f);
                        B.TriOut(P00, P11, P01, Out, 1.f);
                    } else {
                        B.TriOut(P00, P10, P01, Out, 1.f);
                        B.TriOut(P10, P11, P01, Out, 1.f);
                    }
                }
        }
}

void MakeConcreteEnd(FKitBuilder& B) {
    // Formed faces from -50 to a broken face round x = 36-46, its edges spalled in; four corner bars standing out of the
    // break, bent this way and that (a cut column or beam's half: the break at +X faces the cut).
    constexpr int32 M = 6;
    FVector3f End[M + 1][M + 1];
    for (int32 J = 0; J <= M; ++J)
        for (int32 K = 0; K <= M; ++K) {
            const bool bRim = J == 0 || J == M || K == 0 || K == M;
            const float Y = -50.f + 100.f * J / M, Z = -50.f + 100.f * K / M;
            const float In = bRim ? 1.f - 0.14f * Hash(J, K, 0, 21) : 1.f;
            End[J][K] = FVector3f(36.f + 10.f * Hash(J, K, 0, 22) - (bRim ? 6.f * Hash(J, K, 0, 23) : 0.f), Y * In, Z * In);
        }
    for (int32 J = 0; J < M; ++J)
        for (int32 K = 0; K < M; ++K)
            B.Quad(End[J][K], End[J + 1][K], End[J + 1][K + 1], End[J][K + 1], FVector3f(1, 0, 0), 1.f);
    // The four sides, each strip from the formed end to the broken rim.
    for (int32 S = 0; S < M; ++S) {
        const float A = -50.f + 100.f * S / M, C = -50.f + 100.f * (S + 1) / M;
        B.Quad(FVector3f(-50, A, -50), FVector3f(-50, C, -50), End[S + 1][0], End[S][0], FVector3f(0, 0, -1), 0.f);
        B.Quad(FVector3f(-50, A, 50), FVector3f(-50, C, 50), End[S + 1][M], End[S][M], FVector3f(0, 0, 1), 0.f);
        B.Quad(FVector3f(-50, -50, A), FVector3f(-50, -50, C), End[0][S + 1], End[0][S], FVector3f(0, -1, 0), 0.f);
        B.Quad(FVector3f(-50, 50, A), FVector3f(-50, 50, C), End[M][S + 1], End[M][S], FVector3f(0, 1, 0), 0.f);
    }
    B.Quad(FVector3f(-50, -50, -50), FVector3f(-50, 50, -50), FVector3f(-50, 50, 50), FVector3f(-50, -50, 50), FVector3f(-1, 0, 0), 0.f);
    int32 Seed = 0;
    for (const float SY : {-1.f, 1.f})
        for (const float SZ : {-1.f, 1.f}) {
            ++Seed;
            const FVector3f Root(20.f, SY * 37.f, SZ * 37.f);
            const FVector3f Knee(34.f + 8.f * Hash(Seed, 1, 0, 24), Root.Y, Root.Z);
            const float Angle = FMath::DegreesToRadians(15.f + 50.f * Hash(Seed, 2, 0, 24));
            const FVector3f Side = FVector3f(0, SY * (0.4f + 0.6f * Hash(Seed, 3, 0, 24)), SZ * (0.4f + 0.6f * Hash(Seed, 4, 0, 24))).GetSafeNormal();
            const FVector3f Dir = (FVector3f(1, 0, 0) * FMath::Cos(Angle) + Side * FMath::Sin(Angle)).GetSafeNormal();
            const float L = FMath::Min(12.f, (46.5f - Knee.X) / FMath::Max(Dir.X, 0.1f));
            B.Bar(Root, Knee, 2.6f, 2.f);
            B.Bar(Knee - Dir * 1.f, Knee + Dir * L, 2.6f, 2.f);
        }
}

void MakeSlabEdge(FKitBuilder& B) {
    // Thickness along Z; broken edges along +X and +Y (wavy in plan, ridged through the thickness); formed edges at
    // -X and -Y and formed faces top and bottom.
    constexpr int32 M = 8;
    float XE[M + 1], YE[M + 1];
    for (int32 I = 0; I <= M; ++I) XE[I] = 38.f + 10.f * Hash(I, 0, 0, 31), YE[I] = 38.f + 10.f * Hash(I, 0, 0, 32);
    auto At = [&](int32 U, int32 W, float Z) {
        return FVector3f(-50.f + (XE[W] + 50.f) * U / M, -50.f + (YE[U] + 50.f) * W / M, Z);
    };
    for (int32 U = 0; U < M; ++U)
        for (int32 W = 0; W < M; ++W)
            for (const float Z : {-50.f, 50.f})
                B.Quad(At(U, W, Z), At(U + 1, W, Z), At(U + 1, W + 1, Z), At(U, W + 1, Z), FVector3f(0, 0, Z > 0 ? 1.f : -1.f), 0.f);
    for (int32 K = 0; K < M; ++K) {
        // Broken edges: two faces through the thickness, meeting at a ridge.
        const FVector3f RX0 = At(M, K, 0.f) + FVector3f(5.f * Hash(K, 1, 0, 33) - 2.5f, 0, 0);
        const FVector3f RX1 = At(M, K + 1, 0.f) + FVector3f(5.f * Hash(K + 1, 1, 0, 33) - 2.5f, 0, 0);
        B.Quad(At(M, K, 50.f), At(M, K + 1, 50.f), RX1, RX0, FVector3f(1, 0, 0), 1.f);
        B.Quad(RX0, RX1, At(M, K + 1, -50.f), At(M, K, -50.f), FVector3f(1, 0, 0), 1.f);
        const FVector3f RY0 = At(K, M, 0.f) + FVector3f(0, 5.f * Hash(K, 2, 0, 33) - 2.5f, 0);
        const FVector3f RY1 = At(K + 1, M, 0.f) + FVector3f(0, 5.f * Hash(K + 1, 2, 0, 33) - 2.5f, 0);
        B.Quad(At(K, M, 50.f), At(K + 1, M, 50.f), RY1, RY0, FVector3f(0, 1, 0), 1.f);
        B.Quad(RY0, RY1, At(K + 1, M, -50.f), At(K, M, -50.f), FVector3f(0, 1, 0), 1.f);
        // Formed edges.
        B.Quad(At(0, K, 50.f), At(0, K + 1, 50.f), At(0, K + 1, -50.f), At(0, K, -50.f), FVector3f(-1, 0, 0), 0.f);
        B.Quad(At(K, 0, 50.f), At(K + 1, 0, 50.f), At(K + 1, 0, -50.f), At(K, 0, -50.f), FVector3f(0, -1, 0), 0.f);
    }
    // Where the two broken edges meet, their ridges stop short of each other: close the gap.
    const FVector3f RX = At(M, M, 0.f) + FVector3f(5.f * Hash(M, 1, 0, 33) - 2.5f, 0, 0);
    const FVector3f RY = At(M, M, 0.f) + FVector3f(0, 5.f * Hash(M, 2, 0, 33) - 2.5f, 0);
    B.TriOut(At(M, M, 50.f), RX, RY, FVector3f(1, 1, 0), 1.f);
    B.TriOut(At(M, M, -50.f), RX, RY, FVector3f(1, 1, 0), 1.f);
}

void MakeBrickCluster(FKitBuilder& B, bool bFew) {
    if (bFew) {
        // Two bricks bedded on each other and a broken one, in a cell about a quarter metre on a side.
        B.Box(FVector3f(-50, -21, -50), FVector3f(50, 21, -24), 4.3f);
        B.Box(FVector3f(-46, -19, -24), FVector3f(46, 19, -20), 3.f);
        B.Box(FVector3f(-50, -21, -20), FVector3f(36, 21, 6), 4.7f);
        B.Box(FVector3f(-40, -19, 6), FVector3f(26, 19, 10), 3.f);
        B.Box(FVector3f(-32, -21, 10), FVector3f(30, 21, 36), 4.1f);
        return;
    }
    // Courses along Z (ten, of a brick and its bed joint), the wall's face along X, its thickness along Y in three
    // leaves; bricks half a brick apart course to course; the outermost bricks missing at random: a stepped edge.
    constexpr int32 NC = 10, NW = 3;
    constexpr float CH = 100.f / NC, BL = 28.f, WT = 100.f / NW;
    for (int32 C = 0; C < NC; ++C) {
        const float Z0 = -50.f + C * CH;
        float XLo = 1e9f, XHi = -1e9f;
        for (int32 W = 0; W < NW; ++W)
            for (int32 I = 0; I < 5; ++I) {
                float X0 = -50.f + (I - 0.5f * (C % 2)) * BL, X1 = X0 + BL;
                X0 = FMath::Max(X0, -50.f);
                X1 = FMath::Min(X1, 50.f);
                if (X1 - X0 < 6.f) continue;
                const float XC = 0.5f * (X0 + X1), ZC = Z0 + 0.5f * CH;
                const float R = FMath::Max(FMath::Abs(XC), FMath::Abs(ZC)) / 50.f;
                if (R + 0.4f * Hash(C, W, I, 41) > 1.08f) continue;
                if (W != 1 && Hash(C, W, I, 42) < 0.06f) continue;  // a brick gone from a face
                const float Y0 = -50.f + W * WT;
                B.Box(FVector3f(X0 + 0.8f, Y0 + 0.9f, Z0 + 0.7f), FVector3f(X1 - 0.8f, Y0 + WT - 0.9f, Z0 + CH - 0.7f),
                      4.f + 0.95f * Hash(C, W, I, 43));
                XLo = FMath::Min(XLo, X0);
                XHi = FMath::Max(XHi, X1);
            }
        if (XHi > XLo)  // the course's mortar, a little back from the bricks' faces
            B.Box(FVector3f(XLo + 1.6f, -48.3f, Z0), FVector3f(XHi - 1.6f, 48.3f, Z0 + CH), 3.f);
    }
}

void MakeSteel(FKitBuilder& B, bool bBox) {
    TArray<float> End;
    auto Ragged = [&](int32 M, float From, float Span, uint32 Seed) {
        End.SetNum(M + 1);
        for (int32 K = 0; K <= M; ++K) End[K] = FMath::Min(48.f, From + Span * Hash(K, Seed, 0, 51));
        return End;
    };
    if (bBox) {
        constexpr float T = 7.f;
        B.RaggedPlate(2, -50, 50, 1, 50 - T, 50, Ragged(8, 32, 14, 1));
        B.RaggedPlate(2, -50, 50, 1, -50, -50 + T, Ragged(8, 32, 14, 2));
        B.RaggedPlate(1, -50 + T, 50 - T, 2, 50 - T, 50, Ragged(7, 32, 14, 3));
        B.RaggedPlate(1, -50 + T, 50 - T, 2, -50, -50 + T, Ragged(7, 32, 14, 4));
        return;
    }
    constexpr float TF = 8.f, TW = 6.f;
    B.RaggedPlate(2, -50, 50, 1, 50 - TF, 50, Ragged(8, 34, 12, 5));
    B.RaggedPlate(2, -50, 50, 1, -50, -50 + TF, Ragged(8, 30, 16, 6));
    // The web torn on a slant from flange to flange.
    TArray<float> Web;
    for (int32 K = 0; K <= 6; ++K) Web.Add(FMath::Min(48.f, 26.f + 3.f * K + 5.f * Hash(K, 7, 0, 51)));
    B.RaggedPlate(1, -50 + TF, 50 - TF, 2, -TW / 2, TW / 2, Web);
}

void MakeTimberEnd(FKitBuilder& B) {
    // The sound part, then splinters of every length: fibres torn out along the grain.
    constexpr float X0 = 10.f;
    B.Box(FVector3f(-50, -50, -50), FVector3f(X0, 50, 50), 0.f);
    constexpr int32 NY = 4, NZ = 2;
    for (int32 A = 0; A < NY; ++A)
        for (int32 C = 0; C < NZ; ++C) {
            const float Y0 = -50.f + 100.f * A / NY + 0.5f, Y1 = -50.f + 100.f * (A + 1) / NY - 0.5f;
            const float Z0 = -50.f + 100.f * C / NZ + 0.5f, Z1 = -50.f + 100.f * (C + 1) / NZ - 0.5f;
            const float Tip = Hash(A, C, 0, 61) < 0.2f ? X0 + 4.f : FMath::Min(49.f, X0 + 14.f + 26.f * Hash(A, C, 0, 62));
            const float S = 0.2f + 0.4f * Hash(A, C, 0, 63);
            const float CY = FMath::Lerp(Y0, Y1, 0.25f + 0.5f * Hash(A, C, 0, 64)), CZ = FMath::Lerp(Z0, Z1, 0.25f + 0.5f * Hash(A, C, 0, 65));
            const FVector3f Base[4] = {{X0, Y0, Z0}, {X0, Y1, Z0}, {X0, Y1, Z1}, {X0, Y0, Z1}};
            FVector3f TipP[4];
            for (int32 K = 0; K < 4; ++K) TipP[K] = FVector3f(Tip, CY + (Base[K].Y - CY) * S, CZ + (Base[K].Z - CZ) * S);
            const FVector3f Outs[4] = {{0, 0, -1}, {0, 1, 0}, {0, 0, 1}, {0, -1, 0}};
            for (int32 K = 0; K < 4; ++K) B.Quad(Base[K], Base[(K + 1) % 4], TipP[(K + 1) % 4], TipP[K], Outs[K], 1.f);
            B.Quad(TipP[0], TipP[1], TipP[2], TipP[3], FVector3f(1, 0, 0), 1.f);
        }
}

void MakeGlassShard(FKitBuilder& B) {
    const FVector2f P[5] = {{-50, -46}, {18, -50}, {50, -8}, {-2, 50}, {-48, 14}};
    for (int32 K = 1; K + 1 < 5; ++K)
        for (const float Z : {-50.f, 50.f})
            B.TriOut(FVector3f(P[0].X, P[0].Y, Z), FVector3f(P[K].X, P[K].Y, Z), FVector3f(P[K + 1].X, P[K + 1].Y, Z),
                     FVector3f(0, 0, Z > 0 ? 1.f : -1.f), 0.f);
    for (int32 K = 0; K < 5; ++K) {
        const FVector2f A = P[K], C = P[(K + 1) % 5], D = C - A;
        B.Quad(FVector3f(A.X, A.Y, -50), FVector3f(C.X, C.Y, -50), FVector3f(C.X, C.Y, 50), FVector3f(A.X, A.Y, 50),
               FVector3f(D.Y, -D.X, 0), 1.f);
    }
}

void MakeGlassPane(FKitBuilder& B) {
    B.Quad(FVector3f(-50, 0, -50), FVector3f(50, 0, -50), FVector3f(50, 0, 50), FVector3f(-50, 0, 50), FVector3f(0, 1, 0), 0.f);
}

UStaticMesh* SaveMesh(const FString& Name, const FKitBuilder& B, UMaterialInterface* Material) {
    const FString PackageName = TEXT("/Game/Destruct/Kit/") + Name;
    UPackage* Package = CreatePackage(*PackageName);
    Package->FullyLoad();
    UStaticMesh* Mesh = FindObject<UStaticMesh>(Package, *Name);
    const bool bNew = Mesh == nullptr;
    if (bNew) Mesh = NewObject<UStaticMesh>(Package, FName(*Name), RF_Public | RF_Standalone | RF_Transactional);
    Mesh->PreEditChange(nullptr);
    Mesh->GetStaticMaterials().Reset();
    Mesh->GetStaticMaterials().Add(FStaticMaterial(Material, TEXT("Kit"), TEXT("Kit")));
    if (Mesh->GetNumSourceModels() == 0) Mesh->AddSourceModel();
    FStaticMeshSourceModel& Source = Mesh->GetSourceModel(0);
    Source.BuildSettings.bRecomputeNormals = false;
    Source.BuildSettings.bRecomputeTangents = true;
    Source.BuildSettings.bUseMikkTSpace = true;
    Source.BuildSettings.bGenerateLightmapUVs = false;
    Source.BuildSettings.bRemoveDegenerates = true;
    Source.BuildSettings.bUseFullPrecisionUVs = true;
    FMeshDescription* MD = Mesh->CreateMeshDescription(0);
    MD->Empty();
    FStaticMeshAttributes Attributes(*MD);
    Attributes.Register();
    TVertexAttributesRef<FVector3f> Positions = Attributes.GetVertexPositions();
    TVertexInstanceAttributesRef<FVector3f> Normals = Attributes.GetVertexInstanceNormals();
    TVertexInstanceAttributesRef<FVector2f> UVs = Attributes.GetVertexInstanceUVs();
    TVertexInstanceAttributesRef<FVector4f> Colours = Attributes.GetVertexInstanceColors();
    UVs.SetNumChannels(2);
    const FPolygonGroupID Group = MD->CreatePolygonGroup();
    Attributes.GetPolygonGroupMaterialSlotNames()[Group] = TEXT("Kit");
    TMap<FVector3f, FVertexID> Welded;
    auto VertexAt = [&](const FVector3f& P) {
        if (const FVertexID* Has = Welded.Find(P)) return *Has;
        const FVertexID Id = MD->CreateVertex();
        Positions[Id] = P;
        Welded.Add(P, Id);
        return Id;
    };
    for (int32 T = 0; T + 2 < B.V.Num(); T += 3) {
        TArray<FVertexInstanceID, TFixedAllocator<3>> Corners;
        for (const int32 K : {0, 2, 1}) {  // Unreal's winding (see FKitBuilder)
            const FKitBuilder::FVert& Vt = B.V[T + K];
            const FVertexInstanceID I = MD->CreateVertexInstance(VertexAt(Vt.P));
            Normals[I] = Vt.N;
            UVs.Set(I, 0, Vt.UV0);
            UVs.Set(I, 1, Vt.UV1);
            Colours[I] = FVector4f(1.f, 1.f, 1.f, 1.f);
            Corners.Add(I);
        }
        MD->CreateTriangle(Group, Corners);
    }
    Mesh->CommitMeshDescription(0);
    FMeshNaniteSettings Nanite = Mesh->GetNaniteSettings();
    Nanite.bEnabled = true;
    Mesh->SetNaniteSettings(Nanite);
    Mesh->Build(true);
    Mesh->PostEditChange();
    Mesh->MarkPackageDirty();
    if (bNew) FAssetRegistryModule::AssetCreated(Mesh);
    UE_LOG(LogDestructKit, Log, TEXT("dc.MakeKit: %s, %d triangles"), *Name, B.V.Num() / 3);
    return Mesh;
}

void MakeKit() {
    UMaterialInterface* Material = DestructKit::Material();
    for (int32 K = 0; K < static_cast<int32>(EKitMesh::Count); ++K) {
        const EKitMesh Kind = static_cast<EKitMesh>(K);
        FKitBuilder B;
        switch (Kind) {
            case EKitMesh::Box: MakeBox(B); break;
            case EKitMesh::BoxChamfer: MakeBoxChamfer(B); break;
            case EKitMesh::Cornice: MakeCornice(B); break;
            case EKitMesh::WindowFrame: MakeWindowFrame(B); break;
            case EKitMesh::Chunk: MakeChunk(B); break;
            case EKitMesh::ConcreteEnd: MakeConcreteEnd(B); break;
            case EKitMesh::SlabEdge: MakeSlabEdge(B); break;
            case EKitMesh::BrickCluster: MakeBrickCluster(B, false); break;
            case EKitMesh::BrickFew: MakeBrickCluster(B, true); break;
            case EKitMesh::SteelI: MakeSteel(B, false); break;
            case EKitMesh::SteelBox: MakeSteel(B, true); break;
            case EKitMesh::TimberEnd: MakeTimberEnd(B); break;
            case EKitMesh::GlassShard: MakeGlassShard(B); break;
            case EKitMesh::GlassPane: MakeGlassPane(B); break;
            default: break;
        }
        SaveMesh(FString(TEXT("SM_Kit")) + DestructKit::MeshName(Kind), B, Material);
    }
    UE_LOG(LogDestructKit, Log, TEXT("dc.MakeKit: done (%s)"), *GetPathNameSafe(Material));
}

FAutoConsoleCommand GMakeKit(TEXT("dc.MakeKit"), TEXT("Makes the modular kit's meshes under /Game/Destruct/Kit (editor only; docs/kit.md)."),
                             FConsoleCommandDelegate::CreateStatic(&MakeKit));

}  // namespace
#endif  // WITH_EDITOR
