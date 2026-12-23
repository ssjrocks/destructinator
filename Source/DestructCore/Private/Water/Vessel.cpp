// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Water/Vessel.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dc::water {

namespace {

constexpr double kAtm = 101325.0;

Eigen::Matrix3d skew(const Vec3& r) {
    Eigen::Matrix3d s;
    s << 0, -r.z(), r.y(), r.z(), 0, -r.x(), -r.y(), r.x(), 0;
    return s;
}

// The section of a closed mesh by the body plane x = xs, below the body waterline z = zwl: its beam at the waterline,
// its draught and its area (oriented segments summed by the shoelace formula; a segment along the waterline adds 0).
struct Section {
    double beam = 0, draught = 0, area = 0;
};

Section section(const TriMesh& m, double xs, double zwl) {
    Section s;
    double ymin = 1e300, ymax = -1e300, zmin = 0;
    double area2 = 0;
    for (const Tri& f : m.t) {
        Vec3 pts[2];
        int np = 0;
        for (int k = 0; k < 3 && np < 2; ++k) {
            const Vec3& a = m.v[f[k]];
            const Vec3& b = m.v[f[(k + 1) % 3]];
            const bool ia = a.x() < xs, ib = b.x() < xs;
            if (ia != ib) pts[np++] = a + (xs - a.x()) / (b.x() - a.x()) * (b - a);
        }
        if (np != 2) continue;
        const Vec3 n = (m.v[f[1]] - m.v[f[0]]).cross(m.v[f[2]] - m.v[f[0]]);
        Vec2 p(pts[0].y(), pts[0].z() - zwl), q(pts[1].y(), pts[1].z() - zwl);
        if ((q - p).dot(Vec2(-n.z(), n.y())) < 0) std::swap(p, q);  // along x x n: the same way round for all
        if (p.y() >= 0 && q.y() >= 0) continue;
        if (p.y() > 0 || q.y() > 0) {  // crosses the waterline: keep the part below, note where it crosses
            const Vec2 c = p + (0 - p.y()) / (q.y() - p.y()) * (q - p);
            (p.y() > 0 ? p : q) = Vec2(c.x(), 0);
            ymin = std::min(ymin, c.x());
            ymax = std::max(ymax, c.x());
        }
        zmin = std::min({zmin, p.y(), q.y()});
        area2 += p.x() * q.y() - q.x() * p.y();
    }
    if (ymax > ymin) s.beam = ymax - ymin;
    s.draught = -zmin;
    s.area = std::abs(area2) / 2;
    return s;
}

}  // namespace

AddedMass stripAddedMass(const TriMesh& hull, const Pose& floating, const Water& w, const Vec3& cog,
                         double rollInertia, double rollAddedInertia) {
    AddedMass a = AddedMass::Zero();
    const Eigen::AlignedBox3d bb = hull.bounds();
    const int n = 40;
    const double dx = bb.sizes().x() / n;
    const Eigen::Matrix3d& R = floating.R;
    double xlo = 1e300, xhi = -1e300;
    for (int i = 0; i < n; ++i) {
        const double xs = bb.min().x() + (i + 0.5) * dx;
        // The body waterline at this station for an upright hull: R(2,0) x + R(2,2) z + p.z = level.
        const double zwl = (w.level - floating.p.z() - R(2, 0) * xs) / R(2, 2);
        const Section s = section(hull, xs, zwl);
        if (s.beam < 1e-3 || s.draught < 1e-3) continue;
        xlo = std::min(xlo, xs - dx / 2);
        xhi = std::max(xhi, xs + dx / 2);
        // Lewis's two-parameter conformal map from the beam-draught ratio and the area coefficient.
        const double h0 = s.beam / (2 * s.draught);
        const double sigma = std::clamp(s.area / (s.beam * s.draught), 0.3, 1.0);
        const double r = (h0 - 1) / (h0 + 1);
        const double c1 = (3 + 4 * sigma / M_PI) + (1 - 4 * sigma / M_PI) * r * r;
        const double a3 = (-c1 + 3 + std::sqrt(std::max(0.0, 9 - 2 * c1))) / c1;
        const double a1 = (1 + a3) * r;
        const double c33 = ((1 + a1) * (1 + a1) + 3 * a3 * a3) / ((1 + a1 + a3) * (1 + a1 + a3));
        const double c22 = ((1 - a1) * (1 - a1) + 3 * a3 * a3) / ((1 - a1 + a3) * (1 - a1 + a3));
        const double a33 = w.rho * M_PI / 8 * s.beam * s.beam * c33;
        const double a22 = w.rho * M_PI / 2 * s.draught * s.draught * c22;
        const double lever = xs - cog.x();
        a[1] += a22 * dx;
        a[2] += a33 * dx;
        a[4] += a33 * lever * lever * dx;
        a[5] += a22 * lever * lever * dx;
    }
    // Surge (Soding 1982): m / (pi sqrt(L^3 / V) - 14), for ships between 2 and 15 % of the mass.
    const double vol = immerse(hull, floating, w, Vec3::Zero(), false).volume;
    const double lwl = xhi > xlo ? xhi - xlo : bb.sizes().x();
    if (vol > 0) {
        const double den = M_PI * std::sqrt(lwl * lwl * lwl / vol) - 14;
        a[0] = w.rho * vol * std::clamp(den > 0 ? 1 / den : 0.15, 0.02, 0.15);
    }
    a[3] = rollAddedInertia * rollInertia;
    return a;
}

Vessel::Vessel(VesselSpec spec, const Basin& basin) : spec_(std::move(spec)), basin_(basin) {
    const Vec3& k = spec_.gyration;
    inertia_ = spec_.mass * Vec3(k.x() * k.x(), k.y() * k.y(), k.z() * k.z()).asDiagonal();
    length_ = std::max(spec_.hull.bounds().sizes().x(), 0.1);
    const std::size_t nc = spec_.compartments.size();
    water_.assign(nc, 0);
    state_.resize(nc);
    flow_.assign(spec_.openings.size(), 0);
    for (std::size_t c = 0; c < nc; ++c) {
        state_[c].volume = spec_.compartments[c].mesh.volume();
        state_[c].height = spec_.compartments[c].mesh.bounds().sizes().z();
        state_[c].air = capacity(int(c));
        state_[c].vented = spec_.compartments[c].vented;
    }
    Attitude a;
    if (floatAt(spec_.hull, spec_.mass, spec_.cog, basin_.water, a, false, true))
        added_ = stripAddedMass(spec_.hull, a.pose(), basin_.water, spec_.cog, inertia_(0, 0), spec_.rollAddedInertia);
    place(0, 0, 0);
}

double Vessel::capacity(int c) const { return spec_.compartments[c].permeability * state_[c].volume; }

Pose Vessel::pose() const {
    Pose p;
    p.R = q_.toRotationMatrix();
    p.p = x_;
    return p;
}

void Vessel::setState(const Pose& p, const Vec3& velocity, const Vec3& spin) {
    x_ = p.p;
    q_ = Eigen::Quaterniond(p.R).normalized();
    v_ = velocity;
    w_ = spin;
    floodwaterAt(pose());
    imm_ = immerse(spec_.hull, pose(), basin_.water, centreOfGravity());
}

void Vessel::place(double x, double y, double yaw) {
    const Water& w = basin_.water;
    // The floodwater as it lies at each trial position (its surface level in each compartment).
    ExtraLoads flood = [&](const Pose& p, Vec3& f, Vec3& m) {
        for (std::size_t c = 0; c < water_.size(); ++c) {
            if (water_[c] <= 0) continue;
            Immersion im;
            levelFor(spec_.compartments[c].mesh, p, water_[c] / spec_.compartments[c].permeability, p.p.z(), &im);
            const Vec3 weight(0, 0, -w.rho * w.g * water_[c]);
            f += weight;
            m += im.centroid.cross(weight);
        }
    };
    Attitude a;
    if (!floatAt(spec_.hull, spec_.mass, spec_.cog, w, a, true, true, flood)) {
        a = Attitude();
        a.z = w.level;  // it doesn't float: set it down on the surface and let it sink
    }
    Pose p = a.pose();
    p.R = Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix() * p.R;
    p.p = Vec3(x, y, p.p.z());
    setState(p);
}

double Vessel::heel() const {
    const Eigen::Matrix3d R = q_.toRotationMatrix();
    return std::atan2(R(2, 1), R(2, 2));
}

double Vessel::trim() const {
    const Eigen::Matrix3d R = q_.toRotationMatrix();
    return std::asin(std::clamp(-R(2, 0), -1.0, 1.0));
}

double Vessel::draughtFore() const {
    return basin_.water.level - pose().toWorld(Vec3(spec_.hull.bounds().max().x(), 0, 0)).z();
}

double Vessel::draughtAft() const {
    return basin_.water.level - pose().toWorld(Vec3(spec_.hull.bounds().min().x(), 0, 0)).z();
}

double Vessel::mass() const {
    double m = spec_.mass;
    for (double v : water_) m += basin_.water.rho * v;
    return m;
}

Vec3 Vessel::centreOfGravity() const {
    Vec3 g = spec_.mass * pose().toWorld(spec_.cog);
    for (std::size_t c = 0; c < water_.size(); ++c) g += basin_.water.rho * water_[c] * state_[c].centroid;
    return g / mass();
}

double Vessel::floodwater() const {
    double s = 0;
    for (double v : water_) s += v;
    return s;
}

double Vessel::gm() const {
    if (imm_.volume <= 0) return 0;
    double fs = 0;
    for (std::size_t c = 0; c < water_.size(); ++c)
        if (water_[c] > 0 && water_[c] < capacity(int(c))) fs += state_[c].ixx;
    return imm_.centroid.z() + (imm_.ixx - fs) / imm_.volume - centreOfGravity().z();
}

bool Vessel::capsized() const { return q_.toRotationMatrix()(2, 2) < 0; }

bool Vessel::submerged() const {
    const Pose p = pose();
    for (const Vec3& v : spec_.hull.v)
        if (p.toWorld(v).z() > basin_.water.level) return false;
    return true;
}

int Vessel::addOpening(const Opening& o) {
    spec_.openings.push_back(o);
    flow_.push_back(0);
    return int(spec_.openings.size()) - 1;
}

int Vessel::addHole(const Vec3& worldPoint, double area, double height, const std::string& name) {
    const Pose p = pose();
    const Vec3 b = p.toBody(worldPoint);
    // The compartment just inside the shell: step in toward the centre of gravity, the centreline and up.
    int best = -1;
    const Vec3 dirs[3] = {(spec_.cog - b).normalized(), Vec3(0, b.y() > 0 ? -1 : 1, 0), Vec3::UnitZ()};
    for (double d : {0.02, 0.1, 0.3, 0.8}) {
        for (const Vec3& u : dirs) {
            for (std::size_t c = 0; c < spec_.compartments.size() && best < 0; ++c)
                if (spec_.compartments[c].mesh.contains(b + d * u)) best = int(c);
            if (best >= 0) break;
        }
        if (best >= 0) break;
    }
    if (best < 0) {
        double far = 1e300;
        for (std::size_t c = 0; c < spec_.compartments.size(); ++c) {
            const double d = (spec_.compartments[c].mesh.centroid() - b).squaredNorm();
            if (d < far) {
                far = d;
                best = int(c);
            }
        }
    }
    if (best < 0) return -1;
    Opening o;
    o.name = name;
    o.a = best;
    o.at = b;
    o.area = area;
    o.height = height < 0 ? std::sqrt(std::max(area, 0.0)) : height;
    return addOpening(o);
}

void Vessel::setOpeningArea(int i, double area, double height) {
    spec_.openings[i].area = std::max(area, 0.0);
    if (height >= 0) spec_.openings[i].height = height;
    else if (spec_.openings[i].height > 0) spec_.openings[i].height = std::sqrt(spec_.openings[i].area);
}

void Vessel::setOpen(int i, bool open) { spec_.openings[i].open = open; }

void Vessel::applyImpulse(const Vec3& at, const Vec3& j) { pushes_.push_back({at, j, true}); }
void Vessel::applyForce(const Vec3& at, const Vec3& f) { pushes_.push_back({at, f, false}); }

void Vessel::setWater(int c, double volume) {
    water_[c] = std::clamp(volume, 0.0, capacity(c));
    state_[c].air = capacity(c) - water_[c];
    floodwaterAt(pose());
}

void Vessel::floodwaterAt(const Pose& p) {
    for (std::size_t c = 0; c < water_.size(); ++c) {
        const Compartment& comp = spec_.compartments[c];
        CompartmentState& st = state_[c];
        if (water_[c] <= 0) {
            double lo = 1e300;
            for (const Vec3& v : comp.mesh.v) lo = std::min(lo, p.toWorld(v).z());
            st.level = lo;
            st.area = st.ixx = 0;
            st.centroid = p.toWorld(comp.mesh.centroid());
            continue;
        }
        Immersion im;
        st.level = levelFor(comp.mesh, p, water_[c] / comp.permeability, st.level, &im);
        st.area = comp.permeability * im.planeArea;
        st.ixx = comp.permeability * im.ixx;
        st.centroid = im.volume > 0 ? im.centroid : p.toWorld(comp.mesh.centroid());
    }
    // Air: a compartment is vented by its air pipe, or by an open opening above the water on both sides of it that
    // leads to the open air (directly, or through a vented compartment). Otherwise its air is held and compressed.
    const double level = basin_.water.level;
    for (std::size_t c = 0; c < water_.size(); ++c) state_[c].vented = spec_.compartments[c].vented;
    for (int pass = 0; pass < 3; ++pass)
        for (const Opening& o : spec_.openings) {
            if (!o.open || o.area <= 0) continue;
            const double top = p.toWorld(o.at).z() + o.height / 2;
            if (top <= state_[o.a].level) continue;
            if (o.b == kSea) {
                if (top > level) state_[o.a].vented = true;
            } else if (top > state_[o.b].level) {
                if (state_[o.b].vented) state_[o.a].vented = true;
                if (state_[o.a].vented) state_[o.b].vented = true;
            }
        }
    for (std::size_t c = 0; c < water_.size(); ++c) {
        CompartmentState& st = state_[c];
        const double cap = capacity(int(c));
        const double air = std::max(cap - water_[c], 1e-9 * cap);
        if (st.vented) {
            st.air = air;
            st.airPressure = kAtm;
        } else {
            st.airPressure = kAtm * st.air / air;
        }
    }
}

double Vessel::openingFlow(const Opening& o, const Pose& p, double* veqOut) const {
    *veqOut = 0;
    if (!o.open || o.area <= 0) return 0;
    const Water& w = basin_.water;
    const double rg = w.rho * w.g;
    struct Side {
        double level, air, stiff;  // water level (world z), air's head over atmospheric, head per m^3 added
    };
    auto side = [&](int s) {
        if (s == kSea) return Side{w.level, 0, 0};
        const CompartmentState& st = state_[s];
        const double cap = capacity(s);
        double stiff = 1 / std::max(st.area, 0.05 * cap / std::max(st.height, 0.1));
        if (!st.vented) stiff += st.airPressure / (rg * std::max(cap - water_[s], 1e-9 * cap));
        return Side{st.level, (st.airPressure - kAtm) / rg, stiff};
    };
    const Side a = side(o.a), b = side(o.b);
    const double zc = p.toWorld(o.at).z();
    const int strips = o.height > 0.05 ? 8 : 1;
    const double dz = o.height / strips, da = o.area / strips;
    double q = 0;
    for (int k = 0; k < strips; ++k) {
        const double z = strips == 1 ? zc : zc - o.height / 2 + (k + 0.5) * dz;
        const double ha = std::max(a.level - z, 0.0) + a.air, hb = std::max(b.level - z, 0.0) + b.air;
        const double d = ha - hb;
        if (d > 0 && a.level > z) q += o.cd * da * std::sqrt(2 * w.g * d);
        if (d < 0 && b.level > z) q -= o.cd * da * std::sqrt(-2 * w.g * d);
    }
    // The volume that would bring the two heads level (step() passes no more than half of it a step).
    *veqOut = std::abs(a.level + a.air - b.level - b.air) / std::max(a.stiff + b.stiff, 1e-12);
    return q;
}

void Vessel::step(double h) {
    const Water& wat = basin_.water;
    const double rho = wat.rho, g = wat.g;
    const Pose P = pose();
    const Eigen::Matrix3d R = P.R;
    const Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();
    floodwaterAt(P);
    // Flows at the start of the step, each no more than half of what would bring its two heads level in one step:
    // a big hole equalises over a few steps and never overshoots.
    for (std::size_t i = 0; i < spec_.openings.size(); ++i) {
        double veq = 0;
        const double q = openingFlow(spec_.openings[i], P, &veq);
        const double lim = 0.5 * veq / h;
        flow_[i] = std::clamp(q, -lim, lim);
    }

    // Mass, centre of gravity and inertia with the floodwater (its surface level: point masses at its centroids).
    double m = spec_.mass;
    const Vec3 gDry = P.toWorld(spec_.cog);
    Vec3 G = spec_.mass * gDry;
    for (std::size_t c = 0; c < water_.size(); ++c) {
        m += rho * water_[c];
        G += rho * water_[c] * state_[c].centroid;
    }
    G /= m;
    Eigen::Matrix3d I = R * inertia_ * R.transpose();
    auto pointMass = [&](double mass, const Vec3& at) {
        const Vec3 d = at - G;
        I += mass * (d.squaredNorm() * I3 - d * d.transpose());
    };
    pointMass(spec_.mass, gDry);
    for (std::size_t c = 0; c < water_.size(); ++c) pointMass(rho * water_[c], state_[c].centroid);

    const Vec3 vG = v_ + w_.cross(G - x_);
    Vec3 F(0, 0, -m * g), M = Vec3::Zero();
    Eigen::Matrix3d Dt = Eigen::Matrix3d::Zero(), Dr = Eigen::Matrix3d::Zero();

    // Buoyancy by pressure integration, and on each wetted triangle drag and skin friction (with their
    // derivatives, so the step treats them implicitly and can't overshoot).
    const double cd = spec_.cdFace, L = length_, nu = wat.nu;
    const SubmergedVisitor drag = [&](const Vec3& a, const Vec3& b, const Vec3& c) {
        const Vec3 s = 0.5 * (b - a).cross(c - a);
        const double area = s.norm();
        if (area < 1e-12) return;
        const Vec3 n = s / area, r = (a + b + c) / 3.0 - G;
        const Vec3 vc = vG + w_.cross(r);
        const double vn = vc.dot(n);
        const Vec3 vt = vc - vn * n;
        const double vtn = vt.norm();
        const double lg = std::log10(std::max(vtn * L / nu, 1e5)) - 2;
        const double cf = 0.075 / (lg * lg);  // ITTC-57
        const Vec3 df = -0.5 * rho * area * (cd * std::abs(vn) * vn * n + cf * vtn * vt);
        F += df;
        M += r.cross(df);
        const Eigen::Matrix3d nn = n * n.transpose();
        const Eigen::Matrix3d j = rho * area * (cd * std::abs(vn) * nn + cf * vtn * (I3 - nn));
        const Eigen::Matrix3d sr = skew(r);
        Dt += j;
        Dr += sr.transpose() * j * sr;
    };
    imm_ = immerse(spec_.hull, P, wat, G, true, &drag);
    F += imm_.force;
    M += imm_.moment;

    // Wave radiation: linear damping in heave, roll and pitch, a fraction of critical for the stiffness the
    // waterplane gives at this position. With no waterplane (under water) there are no waves to make.
    if (imm_.planeArea > 0 && imm_.volume > 0) {
        const double c33 = rho * g * imm_.planeArea;
        const double b33 = 2 * spec_.zetaHeave * std::sqrt(c33 * (m + added_[2]));
        F.z() -= b33 * vG.z();
        Dt(2, 2) += b33;
        const double W = m * g;
        const double gmT = imm_.centroid.z() + imm_.ixx / imm_.volume - G.z();
        const double gmL = imm_.centroid.z() + imm_.iyy / imm_.volume - G.z();
        const Eigen::Matrix3d Ib = R.transpose() * I * R;
        const double b44 = 2 * spec_.zetaRoll * std::sqrt(std::max(W * gmT, 0.0) * (Ib(0, 0) + added_[3]));
        const double b55 = 2 * spec_.zetaPitch * std::sqrt(std::max(W * gmL, 0.0) * (Ib(1, 1) + added_[4]));
        const Vec3 wb = R.transpose() * w_;
        M += R * Vec3(-b44 * wb.x(), -b55 * wb.y(), 0);
        Dr += R * Vec3(b44, b55, 0).asDiagonal() * R.transpose();
    }

    // Contact with the bed and the basin's walls at the hull's vertices: a stiff spring (a hull resting on its
    // bottom sinks in a couple of centimetres), critically damped, with Coulomb friction. A share of the weight sets
    // each point's stiffness.
    aground_ = false;
    {
        const double mu = spec_.bedFriction;
        const Eigen::AlignedBox2d& walls = basin_.walls;
        auto contact = [&](const Vec3& vb, double share) {
            const double k = m * g / (0.05 * share), c = 2 * std::sqrt(k * m / share), cfric = 10 * c;
            const Vec3 pw = P.toWorld(vb);
            auto touch = [&](const Vec3& n, double pen, bool bed) {
                if (pen <= 0) return;
                const Vec3 r = pw - G;
                const Vec3 vp = vG + w_.cross(r);
                const double vn = vp.dot(n);
                const double fn = k * pen - c * vn;
                if (fn <= 0) return;
                Vec3 f = fn * n;
                const Vec3 vt = vp - vn * n;
                const double vtn = vt.norm();
                const double ft = std::min(mu * fn, cfric * vtn);
                if (vtn > 1e-9) f -= ft * vt / vtn;
                F += f;
                M += r.cross(f);
                const Eigen::Matrix3d nn = n * n.transpose();
                const Eigen::Matrix3d j = c * nn + (vtn > 1e-9 ? ft / vtn : cfric) * (I3 - nn);
                const Eigen::Matrix3d sr = skew(r);
                Dt += j;
                Dr += sr.transpose() * j * sr;
                if (bed) aground_ = true;
            };
            touch(Vec3::UnitZ(), basin_.bed - pw.z(), true);
            if (!walls.isEmpty()) {
                touch(Vec3::UnitX(), walls.min().x() - pw.x(), true);
                touch(-Vec3::UnitX(), pw.x() - walls.max().x(), true);
                touch(Vec3::UnitY(), walls.min().y() - pw.y(), true);
                touch(-Vec3::UnitY(), pw.y() - walls.max().y(), true);
            }
        };
        const double share = std::max(8.0, double(spec_.hull.v.size()) / 8.0);
        for (const Vec3& vb : spec_.hull.v) contact(vb, share);
        // The corners of rigid parts above the deck: few points, each as stiff as a quarter of the weight needs.
        for (const Vec3& vb : spec_.contactPoints) contact(vb, 4.0);
    }
    for (const Push& p : pushes_) {
        const Vec3 f = p.impulse ? Vec3(p.value / h) : p.value;
        F += f;
        M += (p.at - G).cross(f);
    }
    pushes_.clear();

    if (!captive_) {
        // Linearly implicit Euler: (M + h D) dv = h F, for translation (world) and rotation (world, about G), the
        // added mass in body axes turned into the world.
        const Eigen::Matrix3d Mt = m * I3 + R * added_.head<3>().asDiagonal() * R.transpose();
        const Eigen::Matrix3d Mr = I + R * added_.tail<3>().asDiagonal() * R.transpose();
        const Vec3 gyro = -w_.cross(Mr * w_);
        const Vec3 dv = (Mt + h * Dt).ldlt().solve(h * F);
        const Vec3 dw = (Mr + h * Dr).ldlt().solve(h * (M + gyro));
        const Vec3 vGn = vG + dv, wn = w_ + dw;
        const Vec3 gb = R.transpose() * (G - x_);  // the centre of gravity in the body: kept through the step
        const Vec3 Gn = G + h * vGn;
        const double ang = wn.norm() * h;
        if (ang > 1e-15) q_ = (Eigen::Quaterniond(Eigen::AngleAxisd(ang, wn / wn.norm())) * q_).normalized();
        const Eigen::Matrix3d Rn = q_.toRotationMatrix();
        x_ = Gn - Rn * gb;
        v_ = vGn - wn.cross(Rn * gb);
        w_ = wn;
    } else {
        v_.setZero();
        w_.setZero();
    }

    // Floodwater through the openings, at the flows of the start of the step; then bulkheads and doors that give.
    for (std::size_t i = 0; i < spec_.openings.size(); ++i) {
        const Opening& o = spec_.openings[i];
        const double dv = flow_[i] * h;
        water_[o.a] -= dv;
        if (o.b != kSea) water_[o.b] += dv;
    }
    for (std::size_t c = 0; c < water_.size(); ++c) water_[c] = std::clamp(water_[c], 0.0, capacity(int(c)));
    for (Opening& o : spec_.openings) {
        if (o.open || !std::isfinite(o.failHead)) continue;
        const double z = P.toWorld(o.at).z() - o.height / 2;  // the bottom of the bulkhead or door: the most head
        auto head = [&](int s) {
            if (s == kSea) return std::max(wat.level - z, 0.0);
            return std::max(state_[s].level - z, 0.0) + (state_[s].airPressure - kAtm) / (rho * g);
        };
        if (std::abs(head(o.a) - head(o.b)) > o.failHead) {
            o.open = true;
            o.area = o.failArea;
        }
    }
    time_ += h;
}

std::string Vessel::describe() const {
    char buf[320];
    std::snprintf(buf, sizeof buf,
                  "t %.2f s, z %.3f m, heel %.2f deg, trim %.2f deg, draught fore %.3f aft %.3f m, floodwater %.1f m3, "
                  "GM %.3f m%s%s%s",
                  time_, x_.z(), heel() * 180 / M_PI, trim() * 180 / M_PI, draughtFore(), draughtAft(), floodwater(),
                  gm(), capsized() ? ", capsized" : "", submerged() ? ", under water" : "", aground_ ? ", aground" : "");
    return buf;
}

}  // namespace dc::water
