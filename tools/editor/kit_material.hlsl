// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// M_Kit's surfaces, all made here from the instance's own data (no textures): the body of the material's Custom node,
// put in by tools/editor/make_kit.py. docs/kit.md describes the inputs.
//
// Inputs: UV0 (place across the unit box along the face's two axes) and UV1 (the face's axis; flag: 0 surface as made,
// 1 broken, 2 bar steel, 3 mortar, 4 + r a modelled brick of shade r), from DestructKitBuilder.cpp. AX, AY, AZ: the
// instance's local axes in the world (their lengths are its size in metres). NW: the face's normal, world. Per-instance
// custom data: Tint (0-2), Met (3), Rough (4), Surf (5, EKitSurface), Up (6: which local axis was up when the piece was
// made, plus 3 x bits for axes that run against the building's), Off (7-9: where the piece's lower corner was, along
// its axes, metres). Rnd: per-instance random. Depth: pixel depth, cm. CamV: the camera vector.
// Outputs: base colour (returned), KitRough, KitMetal, KitNormal (world space), KitAO.
struct FKitFn
{
    float H(float2 P)
    {
        float3 Q = frac(P.xyx * 0.1031);
        Q += dot(Q, Q.yzx + 33.33);
        return frac((Q.x + Q.y) * Q.z);
    }
    float N(float2 P)
    {
        float2 I = floor(P), Fr = frac(P), W = Fr * Fr * (3.0 - 2.0 * Fr);
        return lerp(lerp(H(I), H(I + float2(1, 0)), W.x), lerp(H(I + float2(0, 1)), H(I + float2(1, 1)), W.x), W.y);
    }
    float Fbm(float2 P)
    {
        float Sum = 0.0, A = 0.5;
        for (int K = 0; K < 4; ++K)
        {
            Sum += A * N(P);
            P = P * 2.07 + 13.7;
            A *= 0.5;
        }
        return Sum * 1.0667;
    }
    // 1 where a pixel covers less than W metres of the surface, 0 where it covers 2 W or more: details finer than a pixel
    // fade to their average instead of shimmering.
    float Fade(float W, float Px) { return saturate(2.0 * W / Px - 1.0); }
    // Smoothstep and its slope.
    float2 Step(float A, float B, float X)
    {
        float T = saturate((X - A) / (B - A));
        return float2(T * T * (3.0 - 2.0 * T), (X > A && X < B) ? 6.0 * T * (1.0 - T) / (B - A) : 0.0);
    }
    // Units in a bond: rows of height Hgt, units of length Len shifted by Shift; returns the distance to the nearest joint's
    // centre line (x), its slope along u and v (yz) and the unit's id (w: hash).
    float4 Cell(float U, float V, float Len, float Hgt, float Shift, float Row)
    {
        float UU = U + Shift;
        float Col = floor(UU / Len);
        float FU = UU - (Col + 0.5) * Len, FV = V - (Row + 0.5) * Hgt;
        float EX = 0.5 * Len - abs(FU), EY = 0.5 * Hgt - abs(FV);
        float2 G = EX < EY ? float2(-sign(FU), 0.0) : float2(0.0, -sign(FV));
        return float4(min(EX, EY), G, H(float2(Col, Row) + 0.37));
    }
};
FKitFn F;

const int Axis = (int)round(UV1.x);
const float Flag = UV1.y;
const int Kind = (int)round(Surf);
const float3 Size = max(float3(length(AX), length(AY), length(AZ)), 1e-4);
float3 E[3] = {AX / Size.x, AY / Size.y, AZ / Size.z};
const int Code = (int)round(Up);
const int UpAx = Code % 3;
const int Bits = Code / 3;
const float3 Sg = float3((Bits & 1) ? -1.0 : 1.0, (Bits & 2) ? -1.0 : 1.0, (Bits & 4) ? -1.0 : 1.0);
const int IA = Axis == 0 ? 1 : 0, IB = Axis == 2 ? 1 : 2;
// The face's two coordinates in metres in the building's frame, u along the face and v up it (on a level face, the
// first and second axes).
const float CA = Off[IA] + Sg[IA] * UV0.x * Size[IA], CB = Off[IB] + Sg[IB] * UV0.y * Size[IB];
const bool AUp = IA == UpAx;
const bool Level = !AUp && IB != UpAx;
const float U = AUp ? CB : CA, V = AUp ? CA : CB;
const float3 TU = AUp ? E[IB] * Sg[IB] : E[IA] * Sg[IA], TV = AUp ? E[IA] * Sg[IA] : E[IB] * Sg[IB];
// Which of the instance's axes is its length (grain and brushing run along it).
const int Long = Size.x >= Size.y && Size.x >= Size.z ? 0 : (Size.y >= Size.z ? 1 : 2);
const float ULong = (AUp ? (IB == Long) : (IA == Long)) ? 1.0 : 0.0;  // 1 when u runs along the length
const float Px = Depth * 1.1e-5 / max(abs(dot(NW, CamV)), 0.25);  // metres of surface one pixel covers

float3 C = Tint;
float R = Rough, M = Met, Ao = 1.0;
float2 G = 0.0;  // slope of the surface's height along u and v
const float2 P = float2(U, V);

if (Flag > 3.5)
{
    // A modelled brick (brick clusters): its own shade, a fired face.
    const float Shade = Flag - 4.0;
    C = Tint * (0.7 + 0.55 * Shade) * (0.9 + 0.2 * F.N(P * 55.0 + Shade * 40.0));
    C = lerp(C, C * float3(0.55, 0.47, 0.42), step(0.9, Shade));
    R = 0.88;
    M = 0.0;
    G = (float2(F.N(P * 90.0), F.N(P * 90.0 + 5.0)) - 0.5) * 0.25 * F.Fade(0.01, Px);
}
else if (Flag > 2.5)
{
    // Mortar.
    C = float3(0.40, 0.38, 0.35) * (0.85 + 0.3 * F.N(P * 120.0));
    R = 0.95;
    M = 0.0;
    Ao = 0.75;
}
else if (Flag > 1.5)
{
    // Reinforcing bar: rusted, with the mill scale showing through.
    const float Rust = F.Fbm(P * 40.0 + Rnd * 10.0);
    C = lerp(float3(0.16, 0.15, 0.14), float3(0.30, 0.12, 0.05), saturate(Rust * 1.6 - 0.2));
    R = 0.7;
    M = lerp(0.7, 0.2, saturate(Rust * 1.6 - 0.2));
}
else if (Flag > 0.5)
{
    // A broken face: what the material is like inside.
    const float Lump = F.N(P * 30.0 + Rnd * 17.0);
    G = (float2(F.N(P * 25.0 + 3.0), F.N(P * 25.0 + 9.0)) - 0.5) * 1.2;
    R = 0.95;
    M = 0.0;
    if (Kind == 5 || Kind == 8)
    {
        // Torn steel or aluminium: bright, drawn out along the tear.
        C = float3(0.55, 0.56, 0.57) * (0.85 + 0.3 * F.N(float2(U * 200.0, V * 8.0)));
        M = 1.0;
        R = 0.38;
        G *= 0.3;
    }
    else if (Kind == 6)
    {
        // Splintered wood: pale, stringy fibres.
        const float Fib = F.N(ULong > 0.5 ? float2(U * 3.0, V * 140.0) : float2(U * 140.0, V * 3.0));
        C = float3(0.70, 0.55, 0.37) * (0.75 + 0.45 * Fib);
        R = 0.9;
    }
    else if (Kind == 7)
    {
        // The edge of a pane: green.
        C = float3(0.06, 0.16, 0.12);
        R = 0.12;
        G = 0.0;
    }
    else if (Kind == 2 || Kind == 10)
    {
        // Brick in section: bricks broken through, fresher than the face, in their mortar.
        const float Row = floor(V / 0.0853);
        const float4 Cl = F.Cell(U, V, 0.235, 0.0853, 0.1175 * (Row - 2.0 * floor(Row / 2.0)), Row);
        const float Br = F.Step(0.005, 0.0065, Cl.x).x;
        C = lerp(float3(0.42, 0.40, 0.36), Tint * float3(1.35, 1.2, 1.05) * (0.8 + 0.4 * Cl.w), Br);
    }
    else if (Kind == 3 || Kind == 4 || Kind == 12)
    {
        // Stone or terracotta inside: the body without its weathered skin or glaze.
        C = (Kind == 4 ? float3(0.62, 0.42, 0.30) : Tint * 1.15) * (0.85 + 0.3 * Lump);
        G *= 0.6;
    }
    else
    {
        // Concrete: cement paste and aggregate of every size, and bar ends where the reinforcement was cut.
        const float2 Cells = floor(P * 70.0);
        const float Stone = F.H(Cells);
        float3 Agg = lerp(float3(0.36, 0.35, 0.33), float3(0.55, 0.52, 0.47), F.H(Cells + 3.1));
        Agg = lerp(Agg, float3(0.30, 0.26, 0.22), step(0.85, F.H(Cells + 7.7)));
        C = lerp(float3(0.50, 0.49, 0.46), Agg, step(0.55, Stone) * F.Fade(0.007, Px)) * (0.85 + 0.25 * Lump);
        if (Kind == 1 || Kind == 9)
        {
            // Bars at 50 mm cover, 200 mm apart, along every edge of the section.
            const float2 Sz = float2(AUp ? Size[IB] : Size[IA], AUp ? Size[IA] : Size[IB]);
            const float2 T = abs(float2(AUp ? UV0.y : UV0.x, AUp ? UV0.x : UV0.y) - 0.5) * Sz;  // from the centre, m
            const float2 Edge = 0.5 * Sz - 0.05 - T;  // from the bar line, m
            const float2 Along = abs(frac(P / 0.2 + 0.5) - 0.5) * 0.2;
            const float Dot = max(1.0 - smoothstep(0.008, 0.011, length(float2(Edge.x, Along.y))),
                                  1.0 - smoothstep(0.008, 0.011, length(float2(Along.x, Edge.y))));
            C = lerp(C, float3(0.28, 0.12, 0.05), Dot * F.Fade(0.009, Px));
        }
    }
}
else if (Kind == 1 || Kind == 9 || Kind == 11)
{
    // Concrete cast in place (1), precast panels of exposed aggregate (9), render (11).
    const float Blot = F.Fbm(P * 0.6 + Rnd * 31.0);
    const float Streak = Level ? 0.5 : F.Fbm(float2(U * 2.5, V * 0.2) + 7.0);  // rain runs down the face
    C = Tint * (0.84 + 0.3 * Blot) * (Level ? 1.0 : (0.88 + 0.22 * Streak));
    R = 0.9;
    M = 0.0;
    if (Kind == 9)
    {
        const float2 Cells = floor(P * 90.0);
        const float3 Agg = lerp(float3(0.72, 0.70, 0.64), float3(0.35, 0.33, 0.30), F.H(Cells + 1.3));
        C = lerp(C, Agg * (0.6 + 0.6 * Tint), 0.55 * step(0.45, F.H(Cells)) * F.Fade(0.006, Px));
        // Joints between panels at the piece's edges, sealed.
        const float2 Sz = float2(AUp ? Size[IB] : Size[IA], AUp ? Size[IA] : Size[IB]);
        const float2 T = (0.5 - abs(float2(AUp ? UV0.y : UV0.x, AUp ? UV0.x : UV0.y) - 0.5)) * Sz;
        const float J = 1.0 - smoothstep(0.008, 0.012, min(T.x, T.y));
        C = lerp(C, float3(0.08, 0.08, 0.08), J * F.Fade(0.01, Px));
        Ao = lerp(1.0, 0.6, J);
    }
    else if (Kind == 1)
    {
        // Form-tie holes and the plywood's joints.
        const float2 Tie = (frac(P / float2(0.6, 0.45)) - 0.5) * float2(0.6, 0.45);
        const float Hole = (1.0 - smoothstep(0.009, 0.013, length(Tie))) * F.Fade(0.012, Px);
        const float2 Ply = (0.5 - abs(frac(P / float2(1.22, 2.44)) - 0.5)) * float2(1.22, 2.44);  // to the sheet's edge, m
        const float Seam = lerp(1.0, smoothstep(0.001, 0.003, min(Ply.x, Ply.y)), F.Fade(0.003, Px));
        C *= (1.0 - 0.45 * Hole) * (Level ? 1.0 : lerp(0.93, 1.0, Seam));
        C *= 0.93 + 0.14 * F.H(floor(P * 160.0)) * F.Fade(0.006, Px) + 0.07 * (1.0 - F.Fade(0.006, Px));
        Ao = 1.0 - 0.4 * Hole;
    }
    else
    {
        C *= 0.92 + 0.16 * F.N(P * 140.0) * F.Fade(0.007, Px) + 0.08 * (1.0 - F.Fade(0.007, Px));
        G = (float2(F.N(P * 160.0), F.N(P * 160.0 + 4.0)) - 0.5) * 0.3 * F.Fade(0.006, Px);
    }
}
else if (Kind == 2)
{
    // Brick in American common bond (a course of headers every sixth course): 225 x 75 mm bricks, 10 mm joints raked
    // back 5 mm, every brick its own shade.
    const float Hgt = 0.0853, Len = 0.235;
    const float Row = floor(V / Hgt);
    const bool Header = Row - 6.0 * floor(Row / 6.0) < 0.5;
    const float L = Header ? 0.5 * Len : Len;
    const float Shift = Header ? 0.25 * Len : 0.5 * Len * (Row - 2.0 * floor(Row / 2.0));
    const float4 Cl = F.Cell(U, V, L, Hgt, Shift, Row);
    const float2 St = F.Step(0.005, 0.0065, Cl.x);
    const float Fd = F.Fade(0.01, Px);
    const float H2 = F.H(float2(Cl.w, Row) * 7.13);
    float3 B = Tint * (0.74 + 0.5 * Cl.w) * (0.9 + 0.2 * F.N(P * 60.0));
    B = lerp(B, B * float3(0.55, 0.45, 0.42), step(0.92, H2));  // overburnt
    B = lerp(B, B * float3(1.18, 1.08, 0.92), step(H2, 0.07));  // pale
    const float3 Mo = float3(0.40, 0.38, 0.35);
    const float3 Avg = lerp(Tint * 0.98, Mo, 0.16);
    C = lerp(Avg, lerp(Mo, B, St.x), Fd);
    // Soot and grime gathered over a century, heavier under every course of sills.
    C *= 0.82 + 0.18 * F.Fbm(float2(U * 0.8, V * 0.15) + Rnd * 9.0);
    G = 0.005 * St.y * Cl.yz * Fd;
    R = lerp(0.95, 0.85, St.x);
    M = 0.0;
    Ao = lerp(1.0, lerp(0.6, 1.0, St.x), Fd);
}
else if (Kind == 3 || Kind == 4 || Kind == 12)
{
    // Ashlar: limestone (3), glazed terracotta (4) or granite (12) in courses.
    const float Hgt = Kind == 4 ? 0.40 : (Kind == 12 ? 0.75 : 0.55);
    const float Row = floor(V / Hgt);
    const float Len = (Kind == 4 ? 0.6 : 1.2) * (0.8 + 0.4 * F.H(float2(Row, 3.3)));
    const float4 Cl = F.Cell(U, V, Len, Hgt, Len * F.H(float2(Row, 9.1)), Row);
    const float Jw = Kind == 12 ? 0.0015 : 0.003;
    const float2 St = F.Step(Jw, Jw + 0.002, Cl.x);
    const float Fd = F.Fade(2.0 * Jw, Px);
    float3 B = Tint * (0.92 + 0.14 * Cl.w);
    if (Kind == 3)
    {
        B *= 0.9 + 0.2 * F.Fbm(P * 6.0 + Cl.w * 20.0);  // the stone's beds and fossils
        B *= 0.85 + 0.15 * F.Fbm(float2(U * 1.5, V * 0.3) + 2.0);  // weathering runs
        R = 0.8;
    }
    else if (Kind == 4)
    {
        B *= 0.95 + 0.1 * F.N(P * 12.0);
        R = 0.3;  // glaze
    }
    else
    {
        // Granite: feldspar, quartz and mica grains, polished.
        const float2 Gr = floor(P * 160.0);
        const float Pick = F.H(Gr + Cl.w);
        B = Pick < 0.25 ? float3(0.03, 0.03, 0.03) : (Pick < 0.55 ? Tint * 1.25 : Tint * (0.8 + 0.3 * F.H(Gr + 2.0)));
        B = lerp(Tint, B, F.Fade(0.004, Px));
        R = 0.22;
    }
    const float3 Mo = Kind == 4 ? float3(0.55, 0.53, 0.50) : Tint * 0.8;
    C = lerp(lerp(B, Mo, 0.05), lerp(Mo, B, St.x), Fd);
    G = 0.004 * St.y * Cl.yz * Fd;
    M = 0.0;
    Ao = lerp(1.0, lerp(0.7, 1.0, St.x), Fd);
}
else if (Kind == 5)
{
    // Painted steel: primer, rust coming through where water stands.
    const float Rust = saturate((F.Fbm(P * 1.7 + Rnd * 23.0) - 0.6) * 3.5) * (Level ? 1.3 : 0.8);
    C = lerp(Tint * (0.92 + 0.16 * F.N(P * 30.0)), float3(0.22, 0.09, 0.04), saturate(Rust));
    R = lerp(Rough, 0.85, saturate(Rust));
    M = lerp(Met, 0.15, saturate(Rust));
}
else if (Kind == 6)
{
    // Timber: grain along the length, growth rings on the ends, joints between boards on a deck.
    const bool End = Axis == Long;
    float Grain;
    if (End)
        Grain = frac(length((UV0 - 0.5) * float2(Size[IA], Size[IB]) + 0.03) * 45.0 + 0.4 * F.N(P * 20.0));
    else
        Grain = frac((ULong > 0.5 ? V : U) * 35.0 + 1.5 * F.Fbm((ULong > 0.5 ? float2(U * 0.8, V * 6.0) : float2(U * 6.0, V * 0.8))));
    C = Tint * lerp(0.75, 1.05, smoothstep(0.0, 0.6, Grain) * (1.0 - smoothstep(0.6, 1.0, Grain))) * (0.9 + 0.2 * Rnd);
    if (Level && !End)
    {
        const float Board = abs(frac((ULong > 0.5 ? V : U) / 0.14) - 0.5) * 0.14;
        C *= lerp(0.45, 1.0, smoothstep(0.0015, 0.003, 0.07 - Board) * F.Fade(0.003, Px) + (1.0 - F.Fade(0.003, Px)));
    }
    R = 0.72;
    M = 0.0;
}
else if (Kind == 7)
{
    // Glass: each pane sits a little out of true, so reflections break from pane to pane.
    C = Tint;
    R = Rough;
    M = Met;
    G = float2(Rnd - 0.5, frac(Rnd * 7.31) - 0.5) * 0.012 + float2(0.0, 0.002 * sin(V * 9.0 + Rnd * 6.0));
}
else if (Kind == 8)
{
    // Aluminium, bronze or pressed tin: brushed along the length.
    C = Tint * (0.95 + 0.1 * F.N(P * 3.0));
    M = Met;
    R = Rough * (0.85 + 0.3 * F.N(ULong > 0.5 ? float2(U * 4.0, V * 400.0) : float2(U * 400.0, V * 4.0)));
}
else if (Kind == 10)
{
    // A brick on its own: fired clay.
    C = Tint * (0.85 + 0.3 * F.N(P * 50.0));
    R = 0.88;
    M = 0.0;
}

// The surface's slope turns the face's normal.
float3 Tu = TU - NW * dot(TU, NW), Tv = TV - NW * dot(TV, NW);
Tu = normalize(Tu + 1e-6);
Tv = normalize(Tv + 1e-6);
KitNormal = normalize(NW - G.x * Tu - G.y * Tv);
KitRough = saturate(R);
KitMetal = saturate(M);
KitAO = Ao;
return max(C, 0.0);
