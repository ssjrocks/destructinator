// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// M_CityFront's surface: the windows, spandrels and piers of the city's massing (docs/maps.md, "Buildings"), drawn on
// plain walls where the building's facade will have them when it goes live. The body of the material's Custom node, put
// in by tools/editor/make_city_front.py. The measures are DestructFacade.cpp's (FDestructFacadeLayout::LayOut).
//
// Inputs: UV0: u along the wall in bays from its first column line, v up it in storeys from the ground. UV1: a bay's
// width and the storey's height, m. UV2: x = 16 x style + wall (EFrontStyle and EFrontWall, DestructFront.h; 0: plain),
// y = bays along the wall. UV3: windows (or curtain-wall modules) a bay, storeys up to the wall's top.
// Tint, Met, Rough: the wall's look. NW: normal; Depth: pixel depth, cm; CamV: camera vector.
// Outputs: base colour (returned), FrontRough, FrontMetal.
struct FFrontFn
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
    // How much of a pixel W wide, centred on X, lies between A and B.
    float Cover(float X, float A, float B, float W) { return saturate((min(X + 0.5 * W, B) - max(X - 0.5 * W, A)) / W); }
};
FFrontFn F;

const int Code = (int)round(UV2.x);
const int Style = Code / 16, Wall = Code - 16 * (Code / 16);
FrontRough = Rough;
FrontMetal = Met;
if (Style == 0) return Tint;

const float W = max(UV1.x, 0.1), H = max(UV1.y, 0.1);
const float NB = UV2.y, NW1 = max(1.0, round(UV3.x)), Top = UV3.y;
// Metres of wall one pixel covers, along it and up it.
const float Px = Depth * 1.1e-5;
const float PU = max(Px / max(abs(dot(NW, CamV)), 0.08), 0.01), PV = max(Px / max(sqrt(saturate(1.0 - CamV.z * CamV.z)), 0.2), 0.01);

const float Row = max(floor(UV0.y + 1e-3), 0.0);  // (what runs into the ground is the first storey's)
const float X = (UV0.x - floor(UV0.x)) * W, Y = (UV0.y - Row) * H;
const bool Ground = Row < 0.5;
const float Inside = (UV0.x > 0.0 && UV0.x < NB) ? 1.0 : 0.0;  // past the outer column lines: the corner's pier
const float Storeys = floor(Top + 0.3);

const float3 Limestone = float3(0.48, 0.44, 0.36), Terracotta = float3(0.60, 0.53, 0.40), Granite = float3(0.14, 0.12, 0.11);
const float3 Clear = float3(0.020, 0.028, 0.028), Silver = float3(0.62, 0.63, 0.64);
const float3 Brownstone = float3(0.16, 0.09, 0.06);

// The wall as M_Kit draws it from afar: brick with its mortar, stone with its joints, weathered.
float3 C = Tint;
const bool Brick = Wall == 3 || Wall == 5 || Wall == 6;
const bool Stone = Wall == 4 || Wall == 7;
const float2 M = float2(UV0.x * W, UV0.y * H);
const float Weather = 0.5 * F.N(float2(M.x * 0.8, M.y * 0.15) + Wall * 7.0) + 0.5 * F.N(float2(M.x * 1.9, M.y * 0.4) + 3.0);
C = Brick ? lerp(Tint * 0.98, float3(0.40, 0.38, 0.35), 0.16) * (0.82 + 0.18 * Weather) : Tint * (Stone ? 0.95 : 1.0) * (0.88 + 0.16 * Weather);
float R = Rough, Mt = Met;

// The openings: windows from VS to VH up the storey, NW1 a bay, each WW wide every Pitch from B0.
float VS = 0.9, VH = H - 0.45, B0 = 0.45, WW = 1.0, Pitch = 1.4, Bar = 0.05;
float3 GlassC = Clear, FrameC = Silver, SpanC = C;
float FrameM = 0.2, FrameR = 0.45, SpanR = R, Sill = 0.0;
bool Curtain = false;
if (Style == 1)
{
    // Tenement1900: a sash window in the middle of each bay between piers, stone lintel and sill.
    const float Band = max(0.2, 0.5 * (H - 1.68));
    VS = Ground ? 0.9 : Band;
    VH = H - Band;
    WW = 0.91;
    B0 = 0.5 * (W - WW);
    Pitch = W;
    FrameC = float3(0.025, 0.05, 0.035);
    FrameM = 0.0;
    const float3 Trim = Wall == 4 ? Limestone : Brownstone;
    const float Across = F.Cover(X, B0 - 0.1, B0 + WW + 0.1, PU) * Inside;
    C = lerp(C, Trim, Across * max(F.Cover(Y, VH, VH + 0.28, PV), F.Cover(Y, VS - 0.08, VS, PV)));
    // The cornice.
    C = lerp(C, float3(0.30, 0.27, 0.21), F.Cover(UV0.y * H, Top * H - 0.6, Top * H + 1.0, PV));
}
else if (Style == 2)
{
    // Masonry1930s: piers on the column lines, steel windows between narrow ones; a stone base storey, a crown.
    const float Crowns = Storeys >= 12.0 ? 2.0 : (Storeys >= 5.0 ? 1.0 : 0.0);
    const bool Crown = !Ground && Row >= Storeys - Crowns && Crowns > 0.0;
    if (Ground) C = (Wall == 4 ? Granite : Limestone) * (0.88 + 0.16 * Weather);
    else if (Crown && Wall != 7) C = (Wall == 4 ? Limestone : Terracotta) * (0.9 + 0.12 * Weather);
    if (Ground && Wall == 4) R = 0.3;
    VS = Ground ? 0.6 : 0.9;
    VH = Ground ? H - 0.5 : H - 0.9;
    WW = (W - 0.9 - (NW1 - 1.0) * 0.4) / NW1;
    Pitch = WW + 0.4;
    FrameC = float3(0.03, 0.035, 0.03);
    // The piers stand 10 cm proud: a line of shade beside them; and the sills.
    C *= 1.0 - 0.25 * Inside * F.Cover(X, 0.45, 0.52, PU) * step(0.5, 1.0 - F.Cover(Y, VS, VH, PV));
    if (!Ground) C = lerp(C, Limestone, 0.8 * Inside * F.Cover(X, 0.45, W - 0.45, PU) * F.Cover(Y, VS - 0.07, VS, PV));
}
else if (Style == 3 || Style == 4)
{
    // CurtainWall1960s, GlassModern: mullions on their module, spandrel glass over the floors.
    Curtain = true;
    const bool Green = Wall == 1;
    WW = W / NW1;
    Pitch = WW;
    B0 = 0.0;
    if (Style == 3)
    {
        VS = Ground ? 0.15 : 0.85;
        VH = H - 0.45;
        Bar = 0.05;
        GlassC = Green ? float3(0.022, 0.032, 0.026) : float3(0.022, 0.028, 0.034);
        FrameC = Green ? Silver : float3(0.09, 0.095, 0.10);
        FrameM = Green ? 1.0 : 0.8;
        FrameR = Green ? 0.28 : 0.4;
    }
    else
    {
        VS = Ground ? 0.0 : 0.3;
        VH = H - 0.2;
        Bar = 0.03;
        GlassC = Green ? float3(0.022, 0.032, 0.026) : float3(0.015, 0.030, 0.036);
        FrameM = 1.0;
        FrameR = 0.28;
    }
    SpanC = Green ? float3(0.050, 0.075, 0.060) : float3(0.045, 0.060, 0.080);
    SpanR = 0.12;
}
else if (Style == 5)
{
    // GlassModern with bands: a tower of flats, its slabs' white edges between the storeys.
    Curtain = true;
    WW = W / NW1;
    Pitch = WW;
    B0 = 0.0;
    VS = Ground ? 0.0 : 0.3;
    VH = H - 0.2;
    Bar = 0.03;
    GlassC = Wall == 1 ? float3(0.022, 0.032, 0.026) : float3(0.015, 0.030, 0.036);
    FrameM = 1.0;
    FrameR = 0.28;
    SpanC = float3(0.55, 0.55, 0.52) * (0.9 + 0.12 * Weather);
    SpanR = 0.8;
}
else if (Style == 6)
{
    // Postwar1950s: wide aluminium windows in brick, or narrow ones in a precast grid; a granite plinth.
    const float Pier = Wall == 2 ? 0.45 : max(0.6, W / NW1 - 2.1);
    VS = Ground ? 0.5 : (Wall == 2 ? 0.8 : 0.9);
    B0 = 0.5 * Pier;
    WW = W / NW1 - Pier;
    Pitch = W / NW1;
    FrameM = 1.0;
    FrameR = 0.28;
    if (Ground && Y < 0.5) C = Granite;
}
else
{
    // Sheeting: a dwarf wall of brick, sheets with their ribs, a strip of windows under the eaves.
    WW = W / NW1;
    Pitch = WW;
    B0 = 0.0;
    VH = H - 0.6;
    VS = max(1.0, VH - 1.3);
    C = Y < 1.0 && Ground ? float3(0.28, 0.17, 0.12) : C * (0.94 + 0.06 * sin(M.x * 31.4) * saturate(0.1 / PU - 0.5));
    FrameM = 1.0;
}

const float XX = X - B0;
const float K = clamp(floor(XX / Pitch), 0.0, NW1 - 1.0);
const float LX = XX - K * Pitch;
// Coverage of the openings and of their panes (inside the frames), falling to their average where a pixel spans several.
float2 Open = float2(F.Cover(LX, 0.0, WW, PU), F.Cover(Y, VS, VH, PV));
float2 Pane = float2(F.Cover(LX, Bar, WW - Bar, PU), F.Cover(Y, VS + Bar, VH - Bar, PV));
const float FU = saturate(PU / Pitch * 2.0 - 0.6), FV = saturate(PV / H * 2.0 - 0.6);
Open = lerp(Open, float2(NW1 * WW / W, (VH - VS) / H), float2(FU, FV));
Pane = lerp(Pane, float2(NW1 * (WW - 2.0 * Bar) / W, (VH - VS - 2.0 * Bar) / H), float2(FU, FV));
if (!Curtain && Style != 7)
{
    // A meeting rail across the middle of the sash.
    const float Mid = 0.5 * (VS + VH);
    Pane.y *= 1.0 - (1.0 - FV) * F.Cover(Y, Mid - 0.03, Mid + 0.03, PV);
}
const float PastTop = step(Storeys, UV0.y + 1e-3);  // what is left over the last whole storey: the parapet
// (A curtain wall's glass goes on round the corners.)
const float Wide = Curtain ? 1.0 : Inside;
float OpenA = Open.x * Open.y * Wide * (1.0 - PastTop), PaneA = Pane.x * Pane.y * Wide * (1.0 - PastTop);
if (Curtain)
{
    // Bars, spandrels behind them, panes.
    const float Mull = 1.0 - Pane.x;  // the mullions' share, all the way up
    C = lerp(SpanC, FrameC, Style == 5 ? 0.0 : Mull);
    R = lerp(SpanR, FrameR, Mull);
    Mt = Style == 5 ? 0.0 : FrameM * Mull;
}
C = lerp(C, FrameC, OpenA);
Mt = lerp(Mt, FrameM, OpenA);
R = lerp(R, FrameR, OpenA);
C = lerp(C, GlassC, PaneA);
Mt = lerp(Mt, 0.0, PaneA);
R = lerp(R, 0.06 + 0.10 * saturate(FU + FV), PaneA);
FrontRough = saturate(R);
FrontMetal = saturate(Mt);
return max(C, 0.0);
