// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructTools.h"

#include "Fire/FireTools.h"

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
    // Thrown (ADestructCharacter::Throw): reach is about how far a throw carries.
    {TEXT("Molotov"), TEXT("A bottle of gasoline with a burning rag: thrown, it bursts into a burning pool where it lands; "
                           "through a window it lights the room behind"),
     25.0f, {0.f, 0.f, 0.f, 0.f}, 0.f, 0.f},
    // A stream of burning gasoline (UDestructFireWorld::Stream): reach is about its farthest.
    {TEXT("Flamethrower"), TEXT("Hold to fire a stream of burning gasoline: it breaks windows, lights rooms, pools on the ground "
                                "and heats steel"),
     35.0f, {0.f, 0.f, 0.f, 0.f}, 0.f, 0.f},
    // Burns where it is put (UDestructFireWorld::PlaceThermite).
    {TEXT("Thermite"), TEXT("A charge that burns white-hot on the member it is put on: melts through steel plate and softens the "
                            "steel round it; nothing to concrete or brick"),
     1.5f, {0.f, 0.f, 0.f, 0.f}, 0.f, 0.f},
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

// ---- Tool settings. Sources and the working are in docs/tools.md.
namespace {

constexpr double kG = 9.81;
constexpr double kLbKg = 0.45359237, kOzKg = kLbKg / 16.0;
constexpr double kInM = 0.0254;
constexpr double kBallKg = 2700.0, kBallM = 0.45;  // the default ball and its radius (DestructCore's Striker)

// Hammers and sledges. A swing puts about the same work W into the head and the arms swinging it (their effective
// mass at the head about 1 kg, from arm segment masses), so a heavier head lands slower and only a little harder:
// v = sqrt(2 W / (m + 1 kg)). Lifting the head for the next swing (h) costs m g h more, and the swinger keeps up a
// steady power, so heavier heads swing less often. W and the power come from the default: 20 oz at 8 m/s two
// blows a second, and 5 kg at 10 m/s 0.7 a second (the figures the spec's rates were set for). Each blow takes
// away material in proportion to its energy.
struct FSwing {
    EDestructTool Tool;
    double DefaultKg, DefaultV, LiftM;
};
constexpr double kArmKg = 1.0;
FDestructToolOption Swung(const FSwing& S, double Kg, const TCHAR* Label, const TCHAR* What) {
    const FDestructToolSpec& Spec = DestructToolSpec(S.Tool);
    const double Bps0 = Spec.BlowsPerSecond;
    const double W = 0.5 * (S.DefaultKg + kArmKg) * S.DefaultV * S.DefaultV;
    const double Power = Bps0 * (W + S.DefaultKg * kG * S.LiftM);
    const double V = FMath::Sqrt(2.0 * W / (Kg + kArmKg));
    const double E = 0.5 * Kg * V * V, E0 = 0.5 * S.DefaultKg * S.DefaultV * S.DefaultV;
    FDestructToolOption O;
    O.Label = Label;
    O.Impulse = Spec.Impulse * (Kg * V) / (S.DefaultKg * S.DefaultV);
    O.BlowsPerSecond = Power / (W + Kg * kG * S.LiftM);
    O.RateScale = E * O.BlowsPerSecond / (E0 * Bps0);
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

// Oxy-acetylene cutting tips, Victor style (1-101 and the rest of its series), from the Stoody/Victor tip chart: the
// thickest plate each size is rated for and the cutting oxygen it uses. The chart cuts a given plate at one speed
// whichever tip is used: a bigger tip only goes through thicker plate, so the tips all cut at the spec's rate and differ
// in what they can cut at all.
struct FTip {
    const TCHAR* Size;
    double MaxIn, OxygenScfh;
};
constexpr FTip kTips[] = {
    {TEXT("000"), 0.125, 22.5}, {TEXT("00"), 0.25, 32.5}, {TEXT("0"), 0.5, 62.5}, {TEXT("1"), 0.75, 82.5}, {TEXT("2"), 1.5, 155},
    {TEXT("3"), 2.5, 232.5},    {TEXT("4"), 3.0, 295},    {TEXT("5"), 5.0, 437.5}, {TEXT("6"), 8.0, 550},
};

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

// Wrecking balls. OSHA 1926.859(b) limits a ball to half the crane's rated load, at the boom's length and lowest
// working angle, and to a quarter of its line's breaking strength. This crane tips at 10.5 t on the hook with its boom
// 17 degrees up (core/tests/CraneTests.cpp); 85 % of that is its rated load, as load charts rate cranes on outriggers,
// and half of it 4.5 t. A 5/8" rotation-resistant hoist line breaks at 50 000 lb (Tadano TC 500's data), a quarter of
// it 5.7 t. So the heaviest here is 8000 lb.
FDestructToolOption Ball(const TCHAR* Label, double Kg) {
    FDestructToolOption O;
    O.Label = Label;
    O.MassKg = Kg;
    O.Note = FString::Printf(TEXT("%.1f t ball, %.2f m across, on a truck crane: click the ground to bring it, a wall to rig it there; "
                                  "hold to haul the ball back, let go to swing; G gets in to drive it; right-click sends it away"),
                             Kg / 1000.0, 2.0 * BallRadius(Kg));
    return O;
}

TArray<FDestructToolOption> MakeOptions(EDestructTool Tool) {
    TArray<FDestructToolOption> L;
    switch (Tool) {
        case EDestructTool::Hammer: {
            const FSwing S{EDestructTool::Hammer, 20 * kOzKg, 8.0, 0.4};
            L.Add(Swung(S, 16 * kOzKg, TEXT("16 oz"), TEXT("16 oz claw hammer")));
            L.Add(Swung(S, 20 * kOzKg, TEXT("20 oz"), TEXT("20 oz claw hammer")));
            L.Add(Swung(S, 28 * kOzKg, TEXT("28 oz"), TEXT("28 oz framing hammer")));
            L.Add(Swung(S, 4 * kLbKg, TEXT("4 lb club"), TEXT("4 lb club hammer, one hand")));
            break;
        }
        case EDestructTool::Sledgehammer: {
            const FSwing S{EDestructTool::Sledgehammer, 5.0, 10.0, 1.2};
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
                O.Note = FString::Printf(TEXT("Size %s tip: cuts steel up to %.0f mm thick, %.0f L of cutting oxygen a minute; no use on concrete"),
                                         T.Size, O.TipMaxM * 1000.0, T.OxygenScfh * 28.3168 / 60.0);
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
                O.Label = FString::Printf(TEXT("%d block%s"), N, N == 1 ? TEXT("") : TEXT("s"));
                O.Note = FString::Printf(TEXT("%s of C4, %.2f kg, placed with each click; Ctrl and the wheel set its detonator's delay; right-click fires"),
                                         N == 16 ? TEXT("An M183 assembly's 16 blocks") : *O.Label, O.MassKg);
                L.Add(O);
            }
            break;
        case EDestructTool::WreckingBall:
            L.Add(Ball(TEXT("0.9 t (2,000 lb)"), 2000 * kLbKg));
            L.Add(Ball(TEXT("1.8 t (4,000 lb)"), 4000 * kLbKg));
            L.Add(Ball(TEXT("2.7 t (6,000 lb)"), kBallKg));
            L.Add(Ball(TEXT("3.6 t (8,000 lb)"), 8000 * kLbKg));
            break;
        case EDestructTool::Molotov: {
            // Bottles of gasoline (0.74 kg/L), each with its glass's weight; lighter ones leave the hand faster (an
            // overhand throw: about 18 m/s for a beer bottle, 14 m/s for a litre one).
            auto Bottle = [](const TCHAR* Label, const TCHAR* What, double Litres, double GlassKg, double Speed) {
                FDestructToolOption O;
                O.Label = Label;
                O.VolumeL = Litres;
                O.MassKg = GlassKg + 0.74 * Litres;
                O.SpeedMs = Speed;
                O.ModelScale = FMath::Pow(Litres / 0.75, 1.0 / 3.0);
                O.Note = FString::Printf(TEXT("%s, %.2f L of gasoline, %.1f kg: thrown at %.0f m/s with each click"), What, Litres,
                                         O.MassKg, Speed);
                return O;
            };
            L.Add(Bottle(TEXT("0.33 L"), TEXT("A beer bottle"), 0.33, 0.20, 18));
            L.Add(Bottle(TEXT("0.75 L"), TEXT("A wine bottle"), 0.75, 0.45, 15));
            L.Add(Bottle(TEXT("1 L"), TEXT("A litre bottle"), 1.0, 0.55, 14));
            break;
        }
        case EDestructTool::Flamethrower: {
            // A backpack set of the US Army M2's class (about 15 L gone in 7 s, 31 kg full, 20 m in use) and a light one.
            auto Set = [](const TCHAR* Label, const TCHAR* What, double Litres, double Flow, double Speed, double Kg, double Scale) {
                FDestructToolOption O;
                O.Label = Label;
                O.VolumeL = Litres;
                O.FlowLs = Flow;
                O.SpeedMs = Speed;
                O.MassKg = Kg;
                O.ModelScale = Scale;
                O.Note = FString::Printf(TEXT("%s: %.0f L of gasoline at %.1f L a second, %.0f s of fire, %.0f kg; carries about %.0f m "
                                              "aimed a little up"),
                                         What, Litres, Flow, Litres / Flow, Kg, dc::fire::jetReach(Speed, 1.5, 10.0 * PI / 180.0));
                return O;
            };
            L.Add(Set(TEXT("light, 9 L"), TEXT("A light flamethrower"), 9, 0.5, 15, 14, 0.8));
            L.Add(Set(TEXT("backpack, 18 L"), TEXT("A backpack flamethrower"), 18, 2.5, 25, 31, 1.0));
            break;
        }
        case EDestructTool::Thermite:
            // From an AN-M14 incendiary grenade's filling (0.75 kg, 40 s) up.
            for (const double Kg : {0.75, 2.0, 5.0}) {
                FDestructToolOption O;
                O.Label = FString::Printf(TEXT("%s kg"), *FString::SanitizeFloat(Kg, 0));
                O.MassKg = Kg;
                O.BurnS = dc::fire::thermiteBurnTime(Kg);
                O.ModelScale = FMath::Pow(Kg / 0.75, 1.0 / 3.0);
                O.Note = FString::Printf(TEXT("A %s charge: burns %.0f s on what it is put on, lit with each click"), *O.Label, O.BurnS);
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
    static const TArray<TArray<FDestructToolOption>> All = [] {
        TArray<TArray<FDestructToolOption>> A;
        for (int32 I = 0; I < static_cast<int32>(EDestructTool::Count); ++I) A.Add(MakeOptions(static_cast<EDestructTool>(I)));
        return A;
    }();
    return All[static_cast<int32>(Tool)];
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
        case EDestructTool::WreckingBall: return 2;  // 2.7 t
        case EDestructTool::Molotov: return 1;       // 0.75 L
        case EDestructTool::Flamethrower: return 1;  // backpack
        case EDestructTool::Thermite: return 0;      // 0.75 kg
        default: return INDEX_NONE;
    }
}

FDestructToolSpec DestructToolWith(EDestructTool Tool, int32 Option) {
    FDestructToolSpec S = DestructToolSpec(Tool);
    const TArray<FDestructToolOption>& All = DestructToolOptions(Tool);
    if (!All.IsValidIndex(Option)) return S;
    const FDestructToolOption& O = All[Option];
    for (float& Rate : S.CutRate) Rate = static_cast<float>(Rate * O.RateScale);
    if (O.Impulse > 0) S.Impulse = static_cast<float>(O.Impulse);
    if (O.BlowsPerSecond > 0) S.BlowsPerSecond = static_cast<float>(O.BlowsPerSecond);
    return S;
}

double DiscReach(double DepthM, double WidthM, double SectionDepthM, bool bWall) {
    if (bWall) return FMath::Min(1.0, 2.0 * DepthM / FMath::Max(FMath::Min(WidthM, SectionDepthM), 1e-6));
    const double Core = FMath::Max(0.0, WidthM - 2.0 * DepthM) * FMath::Max(0.0, SectionDepthM - 2.0 * DepthM);
    return 1.0 - Core / FMath::Max(WidthM * SectionDepthM, 1e-9);
}

int32 TipForPlate(double PlateM) {
    const TArray<FDestructToolOption>& Tips = DestructToolOptions(EDestructTool::OxyTorch);
    return Tips.IndexOfByPredicate([PlateM](const FDestructToolOption& T) { return PlateM <= T.TipMaxM + 1e-6; });
}

FVector C4ChargeSize(int32 Blocks) {
    // Blocks of 28 x 5 x 5 cm side by side up the face, four to a layer; the last layer spread over the stack.
    const int32 Rows = FMath::Clamp(Blocks, 1, 4);
    return FVector(5.0 * FMath::Max(Blocks, 1) / Rows, 28.0, 5.0 * Rows);
}

const TArray<int32>& DetonatorDelaysMs() {
    // Dyno Nobel's NONEL MS series, nominal firing times (docs/tools.md): every 25 ms to 525, then every 100 from 600.
    static const TArray<int32> All = [] {
        TArray<int32> A;
        for (int32 Ms = 0; Ms <= 525; Ms += 25) A.Add(Ms);
        for (int32 Ms = 600; Ms <= 1000; Ms += 100) A.Add(Ms);
        return A;
    }();
    return All;
}

double BallRadius(double MassKg) { return kBallM * std::cbrt(MassKg / kBallKg); }
