// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A rigid hull afloat (docs/water.md): its own six-degree-of-freedom motion under gravity, buoyancy by pressure
// integration over its waterline-clipped mesh, wave-radiation damping, viscous drag on every wetted triangle, and
// contact with the bed and a basin's walls; and its watertight compartments flooding through holes, doors, hatches
// and failed bulkheads by the orifice equation, with the floodwater's surface kept level (so the free-surface
// effect, heel, trim, capsizing and sinking come from where the water is), and air trapped in compartments with no
// vent above the water.
//
// Units and axes as Water/Hydrostatics.h. The hull is rigid; ships' superstructures on the node-beam solver come
// later (docs/water.md, "Coupling to the node-beam solver").
#pragma once

#include "Core/Api.h"
#include "Water/Hydrostatics.h"

#include <limits>
#include <string>
#include <vector>

namespace dc::water {

constexpr int kSea = -1;

// A watertight space: what the hull holds inside planes (bulkheads, decks, a tank top), as a closed mesh. Water
// fills `permeability` of it; the rest is cargo, machinery and structure, whose mass is in the vessel's
// (SOLAS II-1 reg. 7-3: 0.95 accommodation and voids, 0.85 machinery, 0.60-0.70 stores and cargo).
struct DC_API Compartment {
    std::string name;
    TriMesh mesh;
    double permeability = 0.95;
    // An air pipe lets air out as water comes in. Without one, air leaves only through an opening above the water
    // inside and outside, and is otherwise compressed (Boyle) as water comes in.
    bool vented = true;
};

// A way through for water between a compartment and the sea (or another compartment): a hole, door, hatch, vent,
// or a bulkhead once it fails. Flow by the orifice equation, Q = Cd A sqrt(2 g dh), summed over its height in strips
// (so one partly under water, or with water on both sides, is right too).
struct DC_API Opening {
    std::string name;
    int a = 0;               // a compartment
    int b = kSea;            // the other side: a compartment, or kSea
    Vec3 at = Vec3::Zero();  // centre, body frame
    double area = 0;         // m^2 open
    double height = 0;       // vertical extent (m); 0 for one small next to the heads on it
    double cd = 0.6;         // discharge coefficient (a sharp-edged orifice; ~0.6 for a ragged hole too)
    bool open = true;
    // A closed one (a watertight door, a bulkhead) gives way when the head across it passes failHead (m of water),
    // and is open from then on with failArea.
    double failHead = std::numeric_limits<double>::infinity();
    double failArea = 0;
};

struct DC_API VesselSpec {
    std::string name;
    TriMesh hull;                  // closed, outward wound; body frame: x forward, y to port, z up from the keel
    double mass = 0;               // kg: everything but floodwater
    Vec3 cog = Vec3::Zero();       // body frame
    Vec3 gyration = Vec3::Zero();  // radii of gyration about the cog, body axes (m)
    std::vector<Compartment> compartments;
    std::vector<Opening> openings;
    // Hydrodynamics (docs/water.md). Drag: each wetted face moving into or away from the water feels
    // cdFace (1/2 rho v_n^2) per area (a bluff box broadside gets about twice that, front and back: Hoerner's ~1);
    // skin friction from the ITTC-57 line. Wave radiation: linear damping in heave, roll and pitch as a fraction of
    // critical (strip-theory and model-test values for ships: Journee & Massie 2001, ch. 6), present while the hull
    // cuts the surface. Added mass from strip theory with Lewis sections at the floating draught.
    double cdFace = 0.5;
    double zetaHeave = 0.25, zetaRoll = 0.03, zetaPitch = 0.25;
    double rollAddedInertia = 0.15;  // A44 / I44 (Himeno 1981: 10-30 % for ships)
    double bedFriction = 0.5;
    // Body points of rigid parts above the hull (the corners of a deckhouse): they touch the bed and the walls, and
    // give no buoyancy (a deckhouse isn't watertight).
    std::vector<Vec3> contactPoints;
};

// Where it floats: still water at a level, a flat bed under it, and walls round it (a basin), if any.
struct DC_API Basin {
    Water water;
    double bed = -std::numeric_limits<double>::infinity();
    Eigen::AlignedBox2d walls;  // empty: open water
};

// Added mass in body axes about the centre of gravity: surge, sway, heave (kg), roll, pitch, yaw (kg m^2).
using AddedMass = Eigen::Matrix<double, 6, 1>;
// Strip theory with Lewis sections (Lewis 1929; coefficients after Journee & Massie 2001, sect. 6.3): heave at
// infinite frequency, (pi/8) rho b^2 C33 a strip; sway with the surface as a rigid lid, (pi/2) rho t^2 C22; pitch
// and yaw from those times the lever squared; surge after Soding (1982); roll as rollAddedInertia of I44.
DC_API AddedMass stripAddedMass(const TriMesh& hull, const Pose& floating, const Water& w, const Vec3& cog,
                                double rollInertia, double rollAddedInertia);

class DC_API Vessel {
public:
    Vessel(VesselSpec spec, const Basin& basin);

    // Puts it afloat at rest at (x, y), heading yaw (about z), in equilibrium with its present floodwater.
    void place(double x, double y, double yaw);
    // Sets the pose and motion outright (velocities of the body origin, world).
    void setState(const Pose& pose, const Vec3& velocity = Vec3::Zero(), const Vec3& spin = Vec3::Zero());
    // Held where it is (a captive model, for tests and for a ship on the slipway): flooding goes on, motion doesn't.
    void setCaptive(bool c) { captive_ = c; }

    // One step of h seconds (the game steps at 120 Hz).
    void step(double h);

    // A hole in the hull at a world point on it (the compartment behind it is found), or in a given compartment.
    // Returns the opening's index.
    int addHole(const Vec3& worldPoint, double area, double height = -1, const std::string& name = "hole");
    int addOpening(const Opening& o);
    // A new area (m^2) for an opening, and its height (m) if given; otherwise a tall one stays about square.
    void setOpeningArea(int i, double area, double height = -1);
    void setOpen(int i, bool open);
    // A push for the next step: an impulse (N s) or a force held through it (N), at a world point.
    void applyImpulse(const Vec3& worldPoint, const Vec3& impulse);
    void applyForce(const Vec3& worldPoint, const Vec3& force);
    // Water in a compartment (m^3), e.g. ballast or a tank at the start.
    void setWater(int compartment, double volume);

    const VesselSpec& spec() const { return spec_; }
    const Basin& basin() const { return basin_; }
    Pose pose() const;
    Vec3 velocity() const { return v_; }  // of the body origin, world
    Vec3 spin() const { return w_; }      // angular velocity, world
    double time() const { return time_; }

    // Heel and trim (rad, Attitude's sense) and heading from the pose: R = Rz(yaw) Ry(trim) Rx(heel).
    double heel() const;
    double trim() const;
    // The keel's depth under the surface at the bow and stern (x at the hull's ends, y = 0, z = 0), m.
    double draughtFore() const;
    double draughtAft() const;
    double mass() const;             // with floodwater
    Vec3 centreOfGravity() const;    // with floodwater, world
    double floodwater() const;       // m^3 in all compartments
    double water(int c) const { return water_[c]; }
    double level(int c) const { return state_[c].level; }  // world z of the water in it
    double capacity(int c) const;    // m^3 it can hold
    double flow(int opening) const { return flow_[opening]; }  // m^3/s at the last step, + from a to b
    bool vented(int c) const { return state_[c].vented; }
    double airPressure(int c) const { return state_[c].airPressure; }  // Pa absolute
    const AddedMass& addedMass() const { return added_; }
    // At the last step: the hull's immersion (centre of buoyancy, waterplane) and whether it touched the bed.
    const Immersion& immersion() const { return imm_; }
    bool aground() const { return aground_; }
    // Transverse GM at the present position, the floodwater's free surfaces taken off (m).
    double gm() const;
    bool capsized() const;  // turned past 90 degrees
    bool submerged() const; // the whole hull under the surface
    // A line describing its state, for logs.
    std::string describe() const;

private:
    struct CompartmentState {
        double level = 0, area = 0, ixx = 0, volume = 0, height = 0;
        Vec3 centroid = Vec3::Zero();
        double air = 0;  // air in it as a volume at atmospheric pressure (m^3)
        double airPressure = 101325;
        bool vented = true;
    };
    void floodwaterAt(const Pose& p);
    double openingFlow(const Opening& o, const Pose& p, double* equalising) const;

    VesselSpec spec_;
    Basin basin_;
    Eigen::Matrix3d inertia_ = Eigen::Matrix3d::Zero();  // dry, about the cog, body axes
    AddedMass added_ = AddedMass::Zero();
    double length_ = 1;  // waterline length scale for the friction line (m)
    Vec3 x_ = Vec3::Zero();  // body origin, world
    Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
    Vec3 v_ = Vec3::Zero(), w_ = Vec3::Zero();
    std::vector<double> water_, flow_;
    std::vector<CompartmentState> state_;
    Immersion imm_;
    bool captive_ = false, aground_ = false;
    double time_ = 0;
    struct Push {
        Vec3 at, value;
        bool impulse;
    };
    std::vector<Push> pushes_;
};

}  // namespace dc::water
