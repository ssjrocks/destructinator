// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A building on fire (game physics for Destructinator): compartments laid out from the structural model's floors,
// one per floor panel and storey, joined where bays share an edge (open plan under the downstand beams, or a wall
// where the model has wall members on that line), with windows in the outside walls; the zone model over them; and
// each member heated by the compartments round it, as DynamicFrame::setMemberFire takes it. Steel by EN 1993-1-2
// (lumped, sprayed protection sized for a rating), concrete by EN 1992-1-2 (1D profiles through each exposed face,
// combined at the corners), masonry by the 600 C isotherm, timber by EN 1995-1-2 charring (notional rate, reduced
// cross-section). Timber floors burn through; a floor that has gone (burnt through or fallen) opens a hole in the
// zone model between the storeys.
#pragma once

#include "Core/Api.h"
#include "Fire/MemberHeating.h"
#include "Fire/ZoneFire.h"
#include "Structure/StructuralModel.h"

#include <cstdint>
#include <vector>

namespace dc::structure {
class DynamicFrame;
}

namespace dc::fire {

struct BuildingFireSpec {
    Occupancy use = Occupancy::Office;
    double glazing = 0.5;      // share of each outside wall's length that is window
    double sill = 0.9;         // m: windows' sills above the floor
    double head = 0.3;         // m: their heads below the ceiling
    double downstand = 0.5;    // m: beams under the ceiling between open bays (a smoke reservoir)
    SolidSpec walls;           // the compartments' outside walls and partitions
    bool protectSteel = true;  // sprayed mineral fibre (0.12 W/m K, 300 kg/m^3, 1200 J/kg K), sized for:
    double columnRating = 120, beamRating = 90;  // minutes of standard fire to 550 C
    double cover = 0.045;      // m: concrete members' axis distance to their bars
    double slabCover = 0.025;  // m: and slabs' (EN 1992-1-2 Table 5.8's 20-30 mm)
};
// What a model most likely is by its materials: brick and timber walk-ups are dwellings, steel and concrete frames
// offices, concrete cross-wall blocks flats.
DC_API BuildingFireSpec fireSpecFor(const structure::Model& model);

// Window glass under a blast's side-on overpressure (Clancey 1972, as tabulated in CCPS's guidelines for vapour
// cloud explosions): about 1 kPa (0.15 psi) breaks the weakest panes, and by 6.9 kPa (1 psi) large and small windows
// are nearly all shattered. Each window takes a strength in that range, fixed by its index, so a blast breaks a
// spread of them rather than all at one distance.
constexpr double kGlassBlastLo = 1.0e3, kGlassBlastHi = 6.9e3;  // Pa

class DC_API BuildingFire {
public:
    explicit BuildingFire(const structure::Model& model, const BuildingFireSpec& spec = {});

    ZoneFire& zones() { return zones_; }
    const ZoneFire& zones() const { return zones_; }
    const BuildingFireSpec& spec() const { return spec_; }
    int compartmentAt(const Eigen::Vector3d& p) const;  // the compartment holding p (model coordinates), or -1
    int storeyOf(int c) const { return comps_[c].storey; }
    int storeyCount() const { return static_cast<int>(storeyZ0_.size()); }
    double storeyFloor(int s) const { return storeyZ0_[s]; }   // m, model z
    double storeyCeiling(int s) const { return storeyZ1_[s]; }
    std::size_t memberCount() const { return members_.size(); }
    // Warmed by fire enough to matter (20 K, or any strength lost).
    bool memberHeated(std::uint32_t i) const { return memberTemperature(i) > kAmbient + 20 || members_[i].fire.strength < 0.999; }
    // A fire starting at p (false when p is in no compartment). throughWindow: it came in through the compartment's
    // nearest window (an incendiary thrown in), which is broken. Behind intact glass a fire on a big floor can run
    // out of air before its smoke is hot enough to break a pane, and dies down to a smoulder.
    bool ignite(const Eigen::Vector3d& p, bool throughWindow = false);

    // Heat from fires outside the compartments (fuel's pool fires, jet fires), held for `seconds` of fire time: the
    // members' heating takes its time-weighted mean (incident radiation above the surroundings', the gas temperature
    // weighted by h_c) on top of the rooms' own.
    void addExposure(std::uint32_t member, const Exposure& e, double seconds);
    // A fire outside the building on the outer face of window or door v (ZoneFire::setOutsideFire).
    void setOutsideFire(int v, const Exposure& e) { zones_.setOutsideFire(v, e); }
    // An explosion of kgTnt of TNT at p (model coordinates): the windows whose glass its side-on overpressure breaks
    // are opened. Returns how many.
    int blast(const Eigen::Vector3d& p, double kgTnt);
    bool isTimber(std::uint32_t member) const { return members_[member].kind == Heat::Timber; }
    // The compartment one of the member's faces looks into, the one nearest p (model coordinates), or -1.
    int roomNear(std::uint32_t member, const Eigen::Vector3d& p) const;
    // The outside window whose opening the segment a to b crosses first (model coordinates), or -1; *t (if given)
    // gets where along it, 0 at a to 1 at b. A tool's flame on the glass, a thrown bottle going through it.
    int windowOn(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double* t = nullptr) const;
    bool breakWindow(int v);  // knocks its glass out (false if it was already out)
    // Heat put straight into a steel member (a thermite charge burning on it): joules into massKg of its steel, the
    // length round the charge that takes it up, by EN 1993-1-2's specific heat; no hotter than steel's melting point.
    // That length is a hot spot, one a member: the member is as strong as its hottest section, but only the hot length
    // expands and softens, and the spot cools into the room and along the member. Its temperature after (K); other
    // materials take nothing.
    double addHeat(std::uint32_t member, double joules, double massKg);
    double hotSpotShare(std::uint32_t member) const { return members_[member].spot; }  // of its length; 0: no hot spot
    void setProtection(bool on);  // strip the steel's fire protection (blast, impact) or put it back
    bool protection() const { return protect_; }

    void step(double dt);  // dt seconds of fire time
    // Into the frame: members' heating (setMemberFire), timber burnt through broken out, timber floors burnt through
    // broken; and floors that have gone become holes between the storeys' compartments.
    void apply(structure::DynamicFrame& frame);

    const MemberFire& memberFire(std::uint32_t i) const { return members_[i].fire; }
    // K: steel's (its hot spot's, if it has one), else its hottest face's.
    double memberTemperature(std::uint32_t i) const { return members_[i].spot > 0 ? members_[i].spotT : members_[i].T; }
    int memberCompartment(std::uint32_t i) const;  // the compartment heating it most, or -1
    int panelBelow(std::size_t p) const { return panels_[p].below; }
    int panelAbove(std::size_t p) const { return panels_[p].above; }

private:
    enum class Heat : std::uint8_t { None, Steel, Concrete, Masonry, Timber, Slab };
    struct Comp {
        int storey = 0;
        bool heated = false;  // has had fire or smoke: its members keep being heated (or cooling)
        // Shared by its members' faces: concrete, brick and timber over the height (columns, walls) and at the
        // ceiling (beams, joists).
        ThermalProfile concreteH, concreteC, brickH, timberH, timberC;
    };
    struct MemberHeat {
        Heat kind = Heat::None;
        bool ceiling = false;            // horizontal, under the floor above: heated by the ceiling's exposure
        int face[4] = {-1, -1, -1, -1};  // +y, -y, +z, -z: the compartment each exposed face looks into
        bool covered[4] = {false, false, false, false};  // faces against the slab or the next piece of wall
        Eigen::Vector3d centre = Eigen::Vector3d::Zero();
        double depth = 0, width = 0, share = 0.85;  // share: the concrete's of the squash load
        SteelHeating bare, coated;
        double T = kAmbient, ast = kAmbient;
        // Steel heated at one place (addHeat): the share of its length that is hot (0: none), its own temperature, and
        // how long ago it was last heated there. The rest is at T.
        double length = 0, mass = 0;  // m, kg
        double spot = 0, spotT = kAmbient, spotAst = kAmbient, spotAge = 0;
        MemberFire fire, applied;
        bool broken = false;
        bool accumulating = false, outside = false;
        Exposure outsideMean;  // the heat from outside the rooms, its mean over the members' last step
        double accQ = 0, accHc = 0, accGas = 0;
        std::vector<ThermalProfile> own;  // its own faces, once a fire outside the compartments has heated it
    };
    struct PanelInfo {
        int below = -1, above = -1;
        double area = 0, x = 0, y = 0;
        bool timber = false, hole = false, burnt = false;
    };

    Exposure compartmentExposure(const MemberHeat& m, int c) const;
    const ThermalProfile* sharedProfile(const MemberHeat& m, int c) const;
    void heatMember(MemberHeat& m, double dt);
    static void coolSpot(MemberHeat& m, double dt);  // along the member
    static MemberFire steelMemberFire(const MemberHeat& m);

    BuildingFireSpec spec_;
    double slabT_ = 0.15;
    ZoneFire zones_;
    std::vector<Comp> comps_;
    std::vector<double> storeyZ0_, storeyZ1_;
    std::vector<std::vector<int>> storeyComps_;
    std::vector<MemberHeat> members_;
    std::vector<PanelInfo> panels_;
    std::vector<std::uint32_t> accumulating_;
    double clock_ = 0;
    bool protect_ = true;
};

}  // namespace dc::fire
