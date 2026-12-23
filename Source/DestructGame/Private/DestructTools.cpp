// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructTools.h"

#include <cmath>

namespace {

// Rates are section area removed per second (m^2/s) for steel, concrete, masonry, timber. A tool that
// removes a volume works a slot about as wide as its bit or blade, so area = volume rate / slot width.
//  - Claw hammer: chips a few tenths of a cm^3 of concrete or brick per blow; no effect on steel.
//    Blow: 0.6 kg head at about 8 m/s.
//  - Sledgehammer (5 kg at about 10 m/s, under one blow a second): spalls some cm^3 of concrete per blow,
//    more of brick.
//  - Jackhammer (30 kg breaker): about 0.4 m^3/h of concrete working a 0.1 m slot; can't cut steel.
//  - Angle grinder (125 mm, 1.4 kW): about 3 mm/s through 10 mm steel plate; diamond blade in concrete.
//  - Oxy-fuel torch: about 400 mm/min through 25 mm steel plate (cutting charts); doesn't cut concrete.
//  - Thermal lance: burns through steel and concrete alike, steel faster.
const FDestructToolSpec kTools[] = {
    {TEXT("Hammer"), TEXT("0.6 kg claw hammer: chips brick and concrete, dents nothing"), 1.5f,
     {0.f, 4e-6f, 8e-6f, 5e-6f}, 5.f, 2.f},
    {TEXT("Sledgehammer"), TEXT("5 kg sledge: spalls concrete and knocks out brick"), 2.0f,
     {0.f, 7e-5f, 2e-4f, 5e-5f}, 50.f, 0.7f},
    {TEXT("Jackhammer"), TEXT("30 kg breaker: about 0.4 m3 of concrete an hour, useless on steel"), 1.5f,
     {0.f, 1.1e-3f, 2e-3f, 2e-4f}, 0.f, 0.f},
    {TEXT("Angle grinder"), TEXT("125 mm disc: about 3 mm a second through 10 mm steel"), 1.2f,
     {3e-5f, 1e-4f, 1.5e-4f, 2e-4f}, 0.f, 0.f},
    {TEXT("Oxy-fuel torch"), TEXT("Cuts 25 mm steel at about 400 mm a minute; no use on concrete"), 1.2f,
     {1.7e-4f, 0.f, 0.f, 2e-5f}, 0.f, 0.f},
    {TEXT("Thermal lance"), TEXT("Burning iron rod: through steel and concrete alike"), 1.5f,
     {3e-4f, 1.5e-4f, 2e-4f, 1e-4f}, 0.f, 0.f},
    {TEXT("C4"), TEXT("0.57 kg blocks against a member or a floor; right-click detonates"), 2.0f, {0.f, 0.f, 0.f, 0.f}, 0.f, 0.f},
    // The crane and its ball are ADestructCrane; reach is how far away the crane can be called to.
    {TEXT("Wrecking ball"), TEXT("2.7 t ball on a truck crane: click the ground to bring it, a wall to rig it there; hold to haul the "
                                 "ball back, let go to swing; G gets in to drive it; right-click sends it away"),
     150.0f, {0.f, 0.f, 0.f, 0.f}, 0.f, 0.f},
};
static_assert(UE_ARRAY_COUNT(kTools) == static_cast<int>(EDestructTool::Count));

constexpr double kLbPerKg = 2.20462;
constexpr double kC4PerTnt = 1.0 / 1.34;  // relative effectiveness of C4

}  // namespace

const FDestructToolSpec& DestructToolSpec(EDestructTool Tool) { return kTools[static_cast<int>(Tool)]; }

double C4ToCut(EDestructMaterial Material, double AreaM2, double DepthM, double WidthM, bool bWall) {
    double TntLb = 0;
    if (bWall && Material == EDestructMaterial::Concrete) {
        // Through its thickness (K 0.7 for reinforced concrete), one charge for every breach width along it.
        const double T = WidthM > 0 ? FMath::Min(DepthM, WidthM) : DepthM;
        const double R = FMath::Max(T * 3.28084, 1.0);
        const double Charges = FMath::Max(1.0, FMath::CeilToDouble(FMath::Max(DepthM, WidthM) / (2.0 * R / 3.28084)));
        return R * R * R * 0.7 * 1.8 * Charges / kLbPerKg * kC4PerTnt;
    }
    switch (Material) {
        case EDestructMaterial::Steel:
            // US Army steel-cutting charge (FM 3-34.214): P = 3/8 A, P in lb of TNT, A in in^2.
            TntLb = 0.375 * AreaM2 * 1550.0031;
            break;
        case EDestructMaterial::Timber: {
            // External timber-cutting charge: P = D^2 / 40, D in inches.
            const double D = DepthM * 39.3701;
            TntLb = D * D / 40.0;
            break;
        }
        case EDestructMaterial::Concrete: {
            // Breaching charge P = R^3 K C (R breaching radius in ft = the member's depth; K material factor,
            // about 0.7 for reinforced concrete; C = 1.8 for an untamped charge).
            const double R = FMath::Max(DepthM * 3.28084, 1.0);
            TntLb = R * R * R * 0.7 * 1.8;
            break;
        }
        case EDestructMaterial::Masonry: {
            // A wall is breached through its thickness (K about 0.35 for masonry), one charge for every
            // breach width (2 R) along the piece of wall.
            const double T = WidthM > 0 ? FMath::Min(DepthM, WidthM) : DepthM;
            const double R = FMath::Max(T * 3.28084, 1.0);
            const double Charges = FMath::Max(1.0, FMath::CeilToDouble(FMath::Max(DepthM, WidthM) / (2.0 * R / 3.28084)));
            TntLb = R * R * R * 0.35 * 1.8 * Charges;
            break;
        }
    }
    return TntLb / kLbPerKg * kC4PerTnt;
}

double C4BreachRadius(EDestructMaterial Material, double Kg) {
    const double K = Material == EDestructMaterial::Masonry ? 0.35 : Material == EDestructMaterial::Concrete ? 0.7 : 0.0;
    if (K <= 0 || Kg <= 0) return 0.0;
    const double TntLb = Kg / kC4PerTnt * kLbPerKg;
    return std::cbrt(TntLb / (K * 1.8)) * 0.3048;
}

// ---- Tool settings. Sources and the working are in docs/tools.md, "Tool settings".
namespace {

constexpr double kG = 9.81;
constexpr double kLbKg = 0.45359237;
constexpr double kInM = 0.0254;

// Hammers and sledges. A swing puts about the same work W into the head and the arms swinging it (their effective
// mass at the head about 1 kg, from arm segment masses), so a heavier head lands slower and only a little harder:
// v = sqrt(2 W / (m + 1 kg)). Lifting the head for the next swing (h) costs m g h more, and the swinger keeps up a
// steady power, so heavier heads swing less often. W and the power come from the default: 20 oz at 8 m/s two
// blows a second, and 5 kg at 10 m/s 0.7 a second (the figures the spec's rates were set for). Each blow takes
// away material in proportion to its energy.
struct FSwing {
    double DefaultKg, DefaultV, DefaultBps, LiftM;
};
constexpr double kArmKg = 1.0;
FDestructToolOption Swung(const FSwing& S, double Kg, const TCHAR* Label, const TCHAR* What) {
    const double W = 0.5 * (S.DefaultKg + kArmKg) * S.DefaultV * S.DefaultV;
    const double Power = S.DefaultBps * (W + S.DefaultKg * kG * S.LiftM);
    const double V = FMath::Sqrt(2.0 * W / (Kg + kArmKg));
    const double E = 0.5 * Kg * V * V, E0 = 0.5 * S.DefaultKg * S.DefaultV * S.DefaultV;
    FDestructToolOption O;
    O.Label = Label;
    O.Impulse = Kg * V;
    O.BlowsPerSecond = Power / (W + Kg * kG * S.LiftM);
    O.BlowJ = E;
    O.RateScale = E * O.BlowsPerSecond / (E0 * S.DefaultBps);
    O.ModelScale = FMath::Pow(Kg / S.DefaultKg, 1.0 / 3.0);
    O.MassKg = Kg;
    O.Note = FString::Printf(TEXT("%s: %.1f kg head, lands at %.1f m/s with %.0f J, %.1f swings a second"), What, Kg, V, E,
                             O.BlowsPerSecond);
    return O;
}

// Breakers: Bosch's data (impact energy, blows a minute, weight). Material taken away goes with the impact power
// (energy times blow rate, Teale's specific energy): the 30 kg breaker's 62 J at 1000 a minute is the spec's
// 0.4 m3 of concrete an hour.
FDestructToolOption Breaker(const TCHAR* Label, const TCHAR* What, double J, double Bpm, double Kg) {
    FDestructToolOption O;
    O.Label = Label;
    O.BlowJ = J;
    O.RateScale = J * Bpm / (62.0 * 1000.0);
    O.ModelScale = FMath::Pow(Kg / 29.5, 1.0 / 3.0);
    O.MassKg = Kg;
    O.Note = FString::Printf(TEXT("%s: %.1f J at %.0f blows a minute, %.1f kg; %.2f m3 of concrete an hour"), What, J, Bpm, Kg,
                             0.4 * O.RateScale);
    return O;
}

// Grinders: DeWalt's corded range (input power, no-load speed, weight), the disc's cutting depth past its flange
// and guard from Metabo (115 and 125 mm), Bosch (180 mm) and Hoffmann (230 mm) data, and Bosch's standard metal
// cutting discs (115 and 125 x 2.5 mm, 180 and 230 x 3 mm). An abrasive or diamond disc takes away material at
// about the same energy per volume whatever its size, so the section cut a second goes with the motor's power
// over the kerf's width: the 5" (900 W, 2.5 mm) is the spec's rate.
FDestructToolOption Grinder(const TCHAR* Label, double DiscMm, double Watts, double Rpm, double Kg, double DepthMm, double KerfMm) {
    FDestructToolOption O;
    O.Label = Label;
    O.RateScale = (Watts / 900.0) * (2.5 / KerfMm);
    O.DepthM = DepthMm / 1000.0;
    O.ModelScale = DiscMm / 125.0;
    O.MassKg = Kg;
    O.Note = FString::Printf(TEXT("%.0f mm disc, %.0f W at %.0f rpm, %.1f kg: cuts %.0f mm deep, %.1f mm a second through 10 mm steel"),
                             DiscMm, Watts, Rpm, Kg, DepthMm, 3.0 * O.RateScale);
    return O;
}

// Oxy-acetylene cutting tips, Victor style (1-101 and the rest of its series), from the Stoody/Victor tip chart:
// the thickest plate each size is rated for, the speed at that thickness (the middle of the chart's range) and the
// cutting oxygen it uses. The chart's speeds by thickness are OxyCutSpeed's.
struct FTip {
    const TCHAR* Size;
    double MaxIn, Ipm, OxygenScfh;
};
constexpr FTip kTips[] = {
    {TEXT("000"), 0.125, 30, 22.5}, {TEXT("00"), 0.25, 28.5, 32.5}, {TEXT("0"), 0.5, 22, 62.5}, {TEXT("1"), 0.75, 19, 82.5},
    {TEXT("2"), 1.5, 15, 155},     {TEXT("3"), 2.5, 11.5, 232.5},  {TEXT("4"), 3.0, 10.5, 295}, {TEXT("5"), 5.0, 8, 437.5},
    {TEXT("6"), 8.0, 5.5, 550},
};
// The chart's cutting speeds (in/min, the middle of each range) by plate thickness (in).
constexpr double kChart[][2] = {{0.125, 30},  {0.25, 28.5}, {0.375, 26}, {0.5, 22},  {0.75, 19}, {1.0, 17},  {1.5, 15}, {2.0, 13.5},
                                {2.5, 11.5}, {3.0, 10.5}, {4.0, 9.5},  {5.0, 8.0}, {6.0, 7.0}, {8.0, 5.5}, {10.0, 4.5}, {12.0, 4.0}};

// Thermal lance rods: the burning iron needs its oxygen, and the heat it gives (what melts the steel or the
// concrete) goes with the oxygen it burns. Stoody's figures at 80 psi, 1/4" 7-7.5 cfm and 3/8" 11-12 cfm, and a
// 5/8" burning bar's 25-40 cfm (90-150 psi) from Lenco's catalogue; the 3/8" rod is the spec's rate.
FDestructToolOption Rod(const TCHAR* Label, const TCHAR* What, double DiaIn, double Cfm, double BurnS) {
    FDestructToolOption O;
    O.Label = Label;
    O.RateScale = Cfm / 11.5;
    O.ModelScale = DiaIn / 0.375;
    O.Note = FString::Printf(TEXT("%s: about %.0f cfm of oxygen, burns down in about %.0f s"), What, Cfm, BurnS);
    return O;
}

TArray<FDestructToolOption> MakeOptions(EDestructTool Tool) {
    TArray<FDestructToolOption> L;
    switch (Tool) {
        case EDestructTool::Hammer: {
            const FSwing S{20 * 0.0283495, 8.0, 2.0, 0.4};
            L.Add(Swung(S, 16 * 0.0283495, TEXT("16 oz"), TEXT("16 oz claw hammer")));
            L.Add(Swung(S, 20 * 0.0283495, TEXT("20 oz"), TEXT("20 oz claw hammer")));
            L.Add(Swung(S, 28 * 0.0283495, TEXT("28 oz"), TEXT("28 oz framing hammer")));
            L.Add(Swung(S, 4 * kLbKg, TEXT("4 lb club"), TEXT("4 lb club hammer, one hand")));
            break;
        }
        case EDestructTool::Sledgehammer: {
            const FSwing S{5.0, 10.0, 0.7, 1.2};
            L.Add(Swung(S, 8 * kLbKg, TEXT("8 lb"), TEXT("8 lb sledge")));
            L.Add(Swung(S, 10 * kLbKg, TEXT("10 lb"), TEXT("10 lb sledge")));
            L.Add(Swung(S, 5.0, TEXT("5 kg (11 lb)"), TEXT("5 kg sledge")));
            L.Add(Swung(S, 12 * kLbKg, TEXT("12 lb"), TEXT("12 lb sledge")));
            L.Add(Swung(S, 16 * kLbKg, TEXT("16 lb"), TEXT("16 lb sledge")));
            L.Add(Swung(S, 20 * kLbKg, TEXT("20 lb"), TEXT("20 lb sledge")));
            break;
        }
        case EDestructTool::Jackhammer:
            L.Add(Breaker(TEXT("SDS-plus"), TEXT("SDS-plus rotary hammer chiselling (Bosch GBH 2-26)"), 2.7, 4000, 2.7));
            L.Add(Breaker(TEXT("SDS-max"), TEXT("SDS-max chiselling hammer (Bosch GSH 500)"), 7.5, 2900, 5.8));
            L.Add(Breaker(TEXT("11 kg"), TEXT("11 kg demolition hammer (Bosch GSH 11 VC)"), 23, 1700, 11.4));
            L.Add(Breaker(TEXT("30 kg"), TEXT("30 kg breaker (Bosch GSH 27 VC)"), 62, 1000, 29.5));
            break;
        case EDestructTool::AngleGrinder:
            L.Add(Grinder(TEXT("4½\" (115 mm)"), 115, 800, 11800, 1.8, 27, 2.5));
            L.Add(Grinder(TEXT("5\" (125 mm)"), 125, 900, 11800, 2.1, 33, 2.5));
            L.Add(Grinder(TEXT("7\" (180 mm)"), 180, 2200, 8500, 6.1, 61, 3.0));
            L.Add(Grinder(TEXT("9\" (230 mm)"), 230, 2600, 6500, 5.9, 68, 3.0));
            break;
        case EDestructTool::OxyTorch:
            for (const FTip& T : kTips) {
                FDestructToolOption O;
                O.Label = FString::Printf(TEXT("tip %s"), T.Size);
                O.TipMaxM = T.MaxIn * kInM;
                O.Note = FString::Printf(TEXT("Size %s tip: steel up to %.0f mm at %.0f mm a minute, %.0f L of cutting oxygen a minute"),
                                         T.Size, O.TipMaxM * 1000.0, T.Ipm * 25.4, T.OxygenScfh * 28.3168 / 60.0);
                L.Add(O);
            }
            break;
        case EDestructTool::ThermalLance:
            L.Add(Rod(TEXT("1/4\" rod"), TEXT("1/4\" (6 mm) lance rod, 0.6 m"), 0.25, 7.25, 50));
            L.Add(Rod(TEXT("3/8\" rod"), TEXT("3/8\" (10 mm) lance rod, 0.6 m"), 0.375, 11.5, 60));
            L.Add(Rod(TEXT("5/8\" bar"), TEXT("5/8\" (16 mm) burning bar, 3.2 m"), 0.625, 32.5, 270));
            break;
        case EDestructTool::C4:
            // One M112 block (1.25 lb) at a time, up to the 16 of an M183 demolition charge assembly.
            for (int32 N = 1; N <= 16; ++N) {
                FDestructToolOption O;
                O.Blocks = N;
                O.MassKg = N * kC4BlockKg;
                O.Label = N == 16 ? FString(TEXT("16 blocks (M183)")) : FString::Printf(TEXT("%d block%s"), N, N == 1 ? TEXT("") : TEXT("s"));
                O.Note = FString::Printf(TEXT("%s of C4, %.2f kg, placed with each click; right-click detonates"),
                                         N == 16 ? TEXT("An M183 assembly's 16 blocks") : *O.Label, O.MassKg);
                L.Add(O);
            }
            break;
        default:
            break;
    }
    return L;
}

}  // namespace

const TArray<FDestructToolOption>& DestructToolOptions(EDestructTool Tool) {
    static TArray<FDestructToolOption> All[static_cast<int>(EDestructTool::Count)];
    static bool bMade = false;
    if (!bMade) {
        for (int32 I = 0; I < static_cast<int>(EDestructTool::Count); ++I) All[I] = MakeOptions(static_cast<EDestructTool>(I));
        bMade = true;
    }
    return All[FMath::Clamp(static_cast<int>(Tool), 0, static_cast<int>(EDestructTool::Count) - 1)];
}

int32 DestructToolDefaultOption(EDestructTool Tool) {
    switch (Tool) {
        case EDestructTool::Hammer: return 1;        // 20 oz
        case EDestructTool::Sledgehammer: return 2;  // 5 kg
        case EDestructTool::Jackhammer: return 3;    // 30 kg
        case EDestructTool::AngleGrinder: return 1;  // 5"
        case EDestructTool::OxyTorch: return 4;      // tip 2
        case EDestructTool::ThermalLance: return 1;  // 3/8"
        case EDestructTool::C4: return 0;            // one block
        default: return INDEX_NONE;
    }
}

double OxyCutSpeed(double PlateM) {
    const double In = PlateM / kInM;
    constexpr int32 N = UE_ARRAY_COUNT(kChart);
    if (In <= kChart[0][0]) return kChart[0][1] * kInM / 60.0;
    for (int32 I = 1; I < N; ++I)
        if (In <= kChart[I][0]) {
            const double F = (In - kChart[I - 1][0]) / (kChart[I][0] - kChart[I - 1][0]);
            return FMath::Lerp(kChart[I - 1][1], kChart[I][1], F) * kInM / 60.0;
        }
    return kChart[N - 1][1] * kInM / 60.0;
}
