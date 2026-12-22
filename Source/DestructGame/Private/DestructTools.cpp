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
