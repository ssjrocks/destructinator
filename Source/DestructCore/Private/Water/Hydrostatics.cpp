// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Water/Hydrostatics.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>

namespace dc::water {

Immersion immerse(const TriMesh& m, const Pose& pose, const Water& w, const Vec3& momentAbout, bool pressure,
                  const SubmergedVisitor* visit) {
    Immersion r;
    const double rg = w.rho * w.g;
    // Positions relative to a point on the surface over the body, for well-conditioned sums: q.z = depth below 0.
    const Vec3 o(pose.p.x(), pose.p.y(), w.level);
    std::vector<Vec3> q(m.v.size());
    for (std::size_t i = 0; i < m.v.size(); ++i) q[i] = pose.R * m.v[i] + pose.p - o;
    const Vec3 ref = momentAbout - o;
    double vol = 0;
    Vec3 first = Vec3::Zero();
    double area = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
    Vec3 force = Vec3::Zero(), moment = Vec3::Zero();

    // One triangle below the surface. Volume integrals by the divergence theorem with fields that vanish on the
    // surface (so the waterplane needs no cap): V = sum S_z mean(z), first moments from the exact integral of a
    // product of two linear functions over a triangle, A/12 (sum f_i g_i + sum f_i sum g_i).
    auto below = [&](const Vec3& a, const Vec3& b, const Vec3& c) {
        const Vec3 s = 0.5 * (b - a).cross(c - a);
        const double ga = a.z(), gb = b.z(), gc = c.z(), sg = ga + gb + gc;
        vol += s.z() * sg / 3.0;
        first.x() += s.z() / 12.0 * (a.x() * ga + b.x() * gb + c.x() * gc + (a.x() + b.x() + c.x()) * sg);
        first.y() += s.z() / 12.0 * (a.y() * ga + b.y() * gb + c.y() * gc + (a.y() + b.y() + c.y()) * sg);
        first.z() += s.z() / 24.0 * (ga * ga + gb * gb + gc * gc + sg * sg);
        r.wetted += s.norm();
        if (visit) (*visit)(a + o, b + o, c + o);
        if (pressure) {
            // p = rho g depth, linear over the triangle: F = -mean(p) S; M = -(integral of p r) x n.
            const double pa = -rg * ga, pb = -rg * gb, pc = -rg * gc, sp = pa + pb + pc;
            force -= (sp / 3.0) * s;
            const Vec3 ra = a - ref, rb = b - ref, rc = c - ref;
            const Vec3 pr = (pa * ra + pb * rb + pc * rc + sp * (ra + rb + rc)) / 12.0;
            moment -= pr.cross(s);
        }
    };
    // An edge of the waterplane, anticlockwise seen from above: area and moments by Green's theorem.
    auto planeEdge = [&](const Vec3& p0, const Vec3& p1) {
        const double c = p0.x() * p1.y() - p1.x() * p0.y();
        area += c / 2.0;
        sx += (p0.x() + p1.x()) * c / 6.0;
        sy += (p0.y() + p1.y()) * c / 6.0;
        syy += (p0.y() * p0.y() + p0.y() * p1.y() + p1.y() * p1.y()) * c / 12.0;
        sxx += (p0.x() * p0.x() + p0.x() * p1.x() + p1.x() * p1.x()) * c / 12.0;
        sxy += (p0.x() * p1.y() + 2.0 * p0.x() * p0.y() + 2.0 * p1.x() * p1.y() + p1.x() * p0.y()) * c / 24.0;
    };
    for (const Tri& f : m.t) {
        const Vec3* vs[3] = {&q[f[0]], &q[f[1]], &q[f[2]]};
        const bool under[3] = {vs[0]->z() < 0, vs[1]->z() < 0, vs[2]->z() < 0};
        const int n = under[0] + under[1] + under[2];
        if (n == 0) continue;
        if (n == 3) {
            below(*vs[0], *vs[1], *vs[2]);
            continue;
        }
        Vec3 poly[4], out = Vec3::Zero(), in = Vec3::Zero();
        int np = 0;
        for (int k = 0; k < 3; ++k) {
            const Vec3& cur = *vs[k];
            const Vec3& nxt = *vs[(k + 1) % 3];
            if (under[k]) poly[np++] = cur;
            if (under[k] != under[(k + 1) % 3]) {
                Vec3 x = cur + (cur.z() / (cur.z() - nxt.z())) * (nxt - cur);
                x.z() = 0;
                poly[np++] = x;
                (under[k] ? out : in) = x;
            }
        }
        below(poly[0], poly[1], poly[2]);
        if (np == 4) below(poly[0], poly[2], poly[3]);
        // The wetted surface leaves the plane at `out` and comes back at `in`; the waterplane runs the other way.
        planeEdge(in, out);
    }
    r.volume = vol;
    r.centroid = vol > 1e-15 ? Vec3(o + first / vol) : o;
    r.force = force;
    r.moment = moment;
    r.planeArea = area;
    if (area > 1e-15) {
        const double cx = sx / area, cy = sy / area;
        r.planeCentroid = Vec2(o.x() + cx, o.y() + cy);
        r.ixx = syy - area * cy * cy;
        r.iyy = sxx - area * cx * cx;
        r.ixy = sxy - area * cx * cy;
    } else {
        r.planeCentroid = Vec2(o.x(), o.y());
    }
    return r;
}

double levelFor(const TriMesh& m, const Pose& pose, double volume, double guess, Immersion* out) {
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (const Vec3& v : m.v) {
        const double z = (pose.R * v + pose.p).z();
        lo = std::min(lo, z);
        hi = std::max(hi, z);
    }
    Water w;
    const double total = m.volume();
    double level;
    if (m.v.empty() || volume <= 0) {
        level = m.v.empty() ? 0 : lo;
    } else if (volume >= total) {
        level = hi;
    } else {
        level = std::clamp(guess, lo, hi);
        const double tol = 1e-11 * total;
        Immersion imm;
        for (int it = 0; it < 80; ++it) {
            w.level = level;
            imm = immerse(m, pose, w, Vec3::Zero(), false);
            const double f = imm.volume - volume;
            if (std::abs(f) <= tol) break;
            (f > 0 ? hi : lo) = level;
            if (hi - lo < 1e-13 * (1.0 + std::abs(hi))) break;
            double next = imm.planeArea > 1e-12 ? level - f / imm.planeArea : 0.5 * (lo + hi);
            if (!(next > lo && next < hi)) next = 0.5 * (lo + hi);
            level = next;
        }
        if (out) *out = imm;
        return level;
    }
    if (out) {
        w.level = level;
        *out = immerse(m, pose, w, Vec3::Zero(), false);
    }
    return level;
}

Pose Attitude::pose() const {
    Pose p;
    p.R = (Eigen::AngleAxisd(trim, Vec3::UnitY()) * Eigen::AngleAxisd(heel, Vec3::UnitX())).toRotationMatrix();
    p.p = Vec3(0, 0, z);
    return p;
}

namespace {

// Net vertical force (over the weight), and moments about x and y (over weight x length), at an attitude.
Vec3 balance(const TriMesh& hull, double mass, const Vec3& cog, const Water& w, const Attitude& a, double length,
             const ExtraLoads& extra, Vec3* momentOut = nullptr) {
    const double weight = mass * w.g;
    const Pose p = a.pose();
    const Immersion im = immerse(hull, p, w, Vec3::Zero());
    Vec3 f = im.force, m = im.moment;
    const Vec3 g = p.toWorld(cog);
    f.z() -= weight;
    m += g.cross(Vec3(0, 0, -weight));
    if (extra) extra(p, f, m);
    if (momentOut) *momentOut = m;
    return Vec3(f.z() / weight, m.x() / (weight * length), m.y() / (weight * length));
}

double& part(Attitude& a, int k) { return k == 0 ? a.z : k == 1 ? a.heel : a.trim; }

}  // namespace

bool floatAt(const TriMesh& hull, double mass, const Vec3& cog, const Water& w, Attitude& a, bool freeHeel,
             bool freeTrim, const ExtraLoads& extra) {
    const double total = hull.volume();
    if (!(mass > 0) || mass >= w.rho * total) return false;
    const Eigen::AlignedBox3d bb = hull.bounds();
    const double length = std::max(bb.sizes().maxCoeff(), 1e-3), depth = std::max(bb.sizes().z(), 1e-3);
    // Start from the height that displaces the hull's own mass at the angles given.
    {
        Attitude at0 = a;
        at0.z = 0;
        const double level = levelFor(hull, at0.pose(), mass / w.rho, w.level - a.z);
        a.z = w.level - level;
    }
    std::vector<int> idx{0};
    if (freeHeel) idx.push_back(1);
    if (freeTrim) idx.push_back(2);
    const int n = int(idx.size());
    auto norm = [&](const Vec3& r) {
        double s = 0;
        for (int k : idx) s += r[k] * r[k];
        return std::sqrt(s);
    };
    Vec3 r = balance(hull, mass, cog, w, a, length, extra);
    for (int it = 0; it < 100; ++it) {
        const double nr = norm(r);
        if (nr < 1e-12) return true;
        Eigen::MatrixXd jac(n, n);
        Eigen::VectorXd rv(n);
        for (int i = 0; i < n; ++i) rv(i) = r[idx[i]];
        for (int j = 0; j < n; ++j) {
            const double h = idx[j] == 0 ? 1e-6 * length : 1e-6;
            Attitude ap = a, am = a;
            part(ap, idx[j]) += h;
            part(am, idx[j]) -= h;
            const Vec3 rp = balance(hull, mass, cog, w, ap, length, extra);
            const Vec3 rm = balance(hull, mass, cog, w, am, length, extra);
            for (int i = 0; i < n; ++i) jac(i, j) = (rp[idx[i]] - rm[idx[i]]) / (2 * h);
        }
        Eigen::VectorXd du = jac.fullPivLu().solve(-rv);
        if (!du.allFinite()) return false;
        // Steps no longer than a tenth of the depth or 0.15 rad, then halved until the residual drops.
        double scale = 1;
        for (int j = 0; j < n; ++j) {
            const double lim = idx[j] == 0 ? 0.1 * depth : 0.15;
            if (std::abs(du(j)) * scale > lim) scale = lim / std::abs(du(j));
        }
        double step = scale;
        bool moved = false;
        for (int ls = 0; ls < 40; ++ls) {
            Attitude t = a;
            for (int j = 0; j < n; ++j) part(t, idx[j]) += step * du(j);
            const Vec3 rt = balance(hull, mass, cog, w, t, length, extra);
            if (norm(rt) < nr || ls == 39) {
                a = t;
                r = rt;
                moved = true;
                break;
            }
            step *= 0.5;
        }
        if (!moved) break;
    }
    return norm(r) < 1e-9;
}

double righting(const TriMesh& hull, double mass, const Vec3& cog, const Water& w, double heel, Attitude& a,
                bool freeTrim, const ExtraLoads& extra) {
    a.heel = heel;
    if (!floatAt(hull, mass, cog, w, a, false, freeTrim, extra)) return std::numeric_limits<double>::quiet_NaN();
    const Eigen::AlignedBox3d bb = hull.bounds();
    Vec3 m;
    balance(hull, mass, cog, w, a, std::max(bb.sizes().maxCoeff(), 1e-3), extra, &m);
    return -m.x() / (mass * w.g);
}

Metacentre metacentre(const TriMesh& hull, const Vec3& cog, const Water& w, const Pose& pose) {
    Metacentre r;
    const Immersion im = immerse(hull, pose, w, Vec3::Zero(), false);
    r.volume = im.volume;
    r.centreOfBuoyancy = im.centroid;
    if (im.volume <= 0) return r;
    r.bmT = im.ixx / im.volume;
    r.bmL = im.iyy / im.volume;
    const double gz = pose.toWorld(cog).z();
    r.gmT = im.centroid.z() + r.bmT - gz;
    r.gmL = im.centroid.z() + r.bmL - gz;
    return r;
}

}  // namespace dc::water
