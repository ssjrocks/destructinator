// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "SoftBody/NodeBeam.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace dc::softbody {

namespace {

// A point against a box: the signed distance from its surface (negative inside) and the outward normal there.
double boxDistance(const ObstacleBox& b, const Vec3& p, Vec3& normal, Vec3& surface) {
    const Vec3 l = b.worldRot.conjugate() * (p - b.centre);
    const Vec3 q = l.cwiseMax(-b.half).cwiseMin(b.half);  // nearest point of the box
    const Vec3 d = l - q;
    const double out = d.norm();
    if (out > 1e-12) {
        normal = b.worldRot * (d / out);
        surface = b.centre + b.worldRot * q;
        return out;
    }
    // Inside: out through the nearest face.
    const Vec3 gap = b.half - l.cwiseAbs();
    int axis = 0;
    if (gap.y() < gap[axis]) axis = 1;
    if (gap.z() < gap[axis]) axis = 2;
    Vec3 n = Vec3::Zero();
    n[axis] = l[axis] >= 0 ? 1.0 : -1.0;
    normal = b.worldRot * n;
    Vec3 s = l;
    s[axis] = n[axis] * b.half[axis];
    surface = b.centre + b.worldRot * s;
    return -gap[axis];
}

}  // namespace

void Obstacles::place() {
    for (ObstacleBox& b : boxes) {
        const ObstacleBody& o = bodies[std::size_t(b.body)];
        b.centre = o.com + o.rot * b.offset;
        b.worldRot = o.rot * b.rot;
        b.reach = b.half.norm();
    }
}

void Obstacles::advance(double dt) {
    for (ObstacleBody& o : bodies) {
        if (o.v.squaredNorm() == 0 && o.w.squaredNorm() == 0) continue;
        o.com += dt * o.v;
        const double a = o.w.norm() * dt;
        if (a > 1e-12) o.rot = (Eigen::Quaterniond(Eigen::AngleAxisd(a, o.w.normalized())) * o.rot).normalized();
    }
    place();
}

bool Obstacles::ray(const Vec3& p, const Vec3& dir, double maxT, double& t, Vec3& normal, int& body) const {
    bool hit = false;
    t = maxT;
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        const ObstacleBox& b = boxes[i];
        // Quick reject: the ray's segment against the box's sphere.
        const Vec3 rel = b.centre - p;
        const double along = std::clamp(rel.dot(dir), 0.0, maxT);
        if ((rel - along * dir).squaredNorm() > b.reach * b.reach) continue;
        const Vec3 o = b.worldRot.conjugate() * (p - b.centre), d = b.worldRot.conjugate() * dir;
        double t0 = -std::numeric_limits<double>::infinity(), t1 = std::numeric_limits<double>::infinity();
        int axis = -1;
        double sign = 0;
        bool miss = false;
        for (int k = 0; k < 3 && !miss; ++k) {
            if (std::abs(d[k]) < 1e-12) {
                if (std::abs(o[k]) > b.half[k]) miss = true;
                continue;
            }
            double ta = (-b.half[k] - o[k]) / d[k], tb = (b.half[k] - o[k]) / d[k];
            double s = -1;
            if (ta > tb) std::swap(ta, tb), s = 1;
            if (ta > t0) t0 = ta, axis = k, sign = s;
            t1 = std::min(t1, tb);
            if (t0 > t1) miss = true;
        }
        // Starting inside a box doesn't count as a hit on it (t0 < 0): the wheel is already in it.
        if (miss || axis < 0 || t0 < 0 || t0 >= t) continue;
        t = t0;
        Vec3 n = Vec3::Zero();
        n[axis] = sign;
        normal = b.worldRot * n;
        body = b.body;
        hit = true;
    }
    for (const ObstacleFace& f : faces) {
        const double into = -dir.dot(f.n);
        if (into < 1e-9) continue;  // from behind, or along it
        const double tf = (p - f.a).dot(f.n) / into;
        if (tf < 0 || tf >= t || !f.covers(p + tf * dir)) continue;
        t = tf;
        normal = f.n;
        body = f.body;
        hit = true;
    }
    return hit;
}

Vec3 Obstacles::velocityAt(int body, const Vec3& p) const {
    const ObstacleBody& o = bodies[std::size_t(body)];
    return o.v + o.w.cross(p - o.com);
}

void Obstacles::push(int body, const Vec3& j, const Vec3& at, bool strike) {
    ObstacleBody& o = bodies[std::size_t(body)];
    const Vec3 r = at - o.com;
    o.impulse += j;
    o.angular += r.cross(j);
    if (strike) {
        const double wgt = j.norm();
        o.struck += j;
        o.pointSum += wgt * at;
        o.pointWeight += wgt;
    }
    o.touched = true;
    if (o.invMass > 0) {
        o.v += o.invMass * j;
        o.w += o.invInertia * r.cross(j);
    }
}

int NodeBeam::addNode(const Vec3& x, double mass, double radius, bool collides) {
    x_.push_back(x);
    v_.push_back(Vec3::Zero());
    f_.push_back(Vec3::Zero());
    m_.push_back(std::max(mass, 1e-6));
    crossM_.push_back(0.0);
    crossAxis_.push_back(Vec3::UnitZ());
    r_.push_back(radius);
    collides_.push_back(collides ? 1 : 0);
    return nodeCount() - 1;
}

int NodeBeam::addBeam(int a, int b, const BeamSpec& s) {
    const double L = (x(b) - x(a)).norm();
    a_.push_back(a);
    b_.push_back(b);
    L0_.push_back(L);
    Lb_.push_back(L);
    k_.push_back(s.k);
    const double me = mass(a) * mass(b) / (mass(a) + mass(b));
    c_.push_back(s.damping >= 0 ? s.damping : 2.0 * s.dampingRatio * std::sqrt(s.k * me));
    yc_.push_back(s.yieldCompression);
    yt_.push_back(s.yieldTension);
    minL_.push_back(s.minLength * L);
    kd_.push_back(s.denseStiffness * s.k);
    breakP_.push_back(s.breakStrain);
    plast_.push_back(0.0);
    F_.push_back(0.0);
    dead_.push_back(0);
    tag_.push_back(s.tag);
    return beamCount() - 1;
}

void NodeBeam::setMass(int i, double kg) { m_[std::size_t(i)] = std::max(kg, 1e-6); }

void NodeBeam::setCrossMass(int i, double kg, const Vec3& axis) {
    crossM_[std::size_t(i)] = std::max(kg, 0.0);
    crossAxis_[std::size_t(i)] = axis.normalized();
}

void NodeBeam::addCrossMass(int i, double kg, const Vec3& axis) {
    crossM_[std::size_t(i)] += kg;
    crossAxis_[std::size_t(i)] = axis.normalized();
}

void NodeBeam::breakBeam(int b) {
    if (dead_[std::size_t(b)]) return;
    dead_[std::size_t(b)] = 1;
    F_[std::size_t(b)] = 0;
    ++brokenCount_;
}

double NodeBeam::totalMass() const {
    double m = 0;
    for (const double v : m_) m += v;
    return m;
}

Vec3 NodeBeam::centreOfMass() const {
    Vec3 s = Vec3::Zero();
    for (std::size_t i = 0; i < x_.size(); ++i) s += m_[i] * x_[i];
    return s / totalMass();
}

Vec3 NodeBeam::momentum() const {
    Vec3 s = Vec3::Zero();
    for (std::size_t i = 0; i < x_.size(); ++i) s += m_[i] * v_[i];
    return s;
}

void NodeBeam::computeForces(const Vec3& gravity) {
    const std::size_t n = x_.size();
    for (std::size_t i = 0; i < n; ++i) f_[i] = m_[i] * gravity;
    const std::size_t nb = a_.size();
    for (std::size_t e = 0; e < nb; ++e) {
        if (dead_[e]) continue;
        const std::size_t ia = std::size_t(a_[e]), ib = std::size_t(b_[e]);
        const Vec3 d = x_[ib] - x_[ia];
        const double L = d.norm();
        if (L < 1e-9) continue;
        const Vec3 u = d / L;
        double F = k_[e] * (L - L0_[e]);
        if (F > yt_[e]) {
            // Stretching plastically: the rest length follows, the force stays at yield.
            const double to = L - yt_[e] / k_[e];
            plasticWork_ += yt_[e] * (to - L0_[e]);
            plast_[e] += (to - L0_[e]) / Lb_[e];
            L0_[e] = to;
            F = yt_[e];
            if (plast_[e] > breakP_[e]) {
                breakBeam(int(e));
                continue;
            }
        } else if (F < -yc_[e]) {
            const double to = L + yc_[e] / k_[e];
            plasticWork_ += yc_[e] * (L0_[e] - to);
            L0_[e] = to;
            F = -yc_[e];
        }
        if (L < minL_[e]) F -= kd_[e] * (minL_[e] - L);  // crushed solid
        F_[e] = F;
        F += c_[e] * (v_[ib] - v_[ia]).dot(u);
        const Vec3 fu = F * u;
        f_[ia] += fu;
        f_[ib] -= fu;
    }
}

void NodeBeam::integrate(double dt, Obstacles* o) {
    const std::size_t n = x_.size();
    for (std::size_t i = 0; i < n; ++i) v_[i] += dt * kick(i, f_[i]);
    contacts_ = 0;
    if (o && !(o->boxes.empty() && o->faces.empty())) contacts(dt, *o);
    for (std::size_t i = 0; i < n; ++i) x_[i] += dt * v_[i];
}

void NodeBeam::step(double dt, const Vec3& gravity, Obstacles* o) {
    // Forces added before the step are kept: computeForces would clear them, so take them aside.
    std::vector<Vec3> extra = f_;
    computeForces(gravity);
    for (std::size_t i = 0; i < f_.size(); ++i) f_[i] += extra[i];
    integrate(dt, o);
    for (Vec3& f : f_) f.setZero();
}

int NodeBeam::addSkinPoint(const std::array<int, 4>& nodes, const std::array<double, 4>& weights, double radius) {
    Skin k;
    k.n = nodes;
    k.w = weights;
    k.r = radius;
    k.span2 = 2.25 * (x_[std::size_t(nodes[0])] - x_[std::size_t(nodes[1])]).squaredNorm();
    skin_.push_back(k);
    return int(skin_.size()) - 1;
}

void NodeBeam::contacts(double dt, Obstacles& o) {
    // The boxes near the body: whose bounds, grown by their motion this step, meet the body's grown by its own.
    const std::size_t n = x_.size();
    Vec3 lo = Vec3::Constant(1e30), hi = Vec3::Constant(-1e30);
    double v2 = 0, rmax = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (!collides_[i]) continue;
        lo = lo.cwiseMin(x_[i]);
        hi = hi.cwiseMax(x_[i]);
        v2 = std::max(v2, v_[i].squaredNorm());
        rmax = std::max(rmax, r_[i]);
    }
    const double grow = rmax + std::sqrt(v2) * dt + 0.05;
    lo.array() -= grow;
    hi.array() += grow;
    near_.clear();
    for (std::size_t k = 0; k < o.boxes.size(); ++k) {
        const ObstacleBox& b = o.boxes[k];
        const ObstacleBody& ob = o.bodies[std::size_t(b.body)];
        const Vec3 e = b.worldRot.toRotationMatrix().cwiseAbs() * b.half +
                       Vec3::Constant((ob.v.norm() + ob.w.norm() * b.reach) * dt);
        if (((b.centre + e).array() >= lo.array()).all() && ((b.centre - e).array() <= hi.array()).all())
            near_.push_back(int(k));
    }
    nearFace_.clear();
    for (std::size_t k = 0; k < o.faces.size(); ++k) {
        const ObstacleFace& f = o.faces[k];
        if ((f.a.cwiseMax(f.b).cwiseMax(f.c).array() >= lo.array()).all() && (f.a.cwiseMin(f.b).cwiseMin(f.c).array() <= hi.array()).all())
            nearFace_.push_back(int(k));
    }
    if (near_.empty() && nearFace_.empty()) return;

    // One sphere against them, given how to read its velocity and how an impulse on it moves the nodes.
    auto touch = [&](const Vec3& p, double r, double invM, const auto& velocity, const auto& apply) {
        // Its surface `gap` from a body's (negative: inside), at `at` with the normal there.
        const auto meet = [&](int body, double gap, const Vec3& nrm, const Vec3& at) {
            ObstacleBody& ob = o.bodies[std::size_t(body)];
            const Vec3 vr = velocity() - (ob.v + ob.w.cross(at - ob.com));
            const double vn = vr.dot(nrm);
            // Speculative: a gap this step would close is allowed to close, no more. A penetration goes out at a
            // capped speed.
            double want;
            if (gap > 0) {
                if (gap + vn * dt > 0) return;  // not reached within this step
                want = -gap / dt;
            } else {
                want = std::min(pushShare * -gap / dt, pushSpeed);
            }
            if (vn >= want) return;
            const Vec3 rb = at - ob.com;
            const Vec3 rn = rb.cross(nrm);
            const double inv = invM + ob.invMass + (ob.invMass > 0 ? rn.dot(ob.invInertia * rn) : 0.0);
            const double jn = (want - vn) / inv;
            Vec3 J = jn * nrm;
            // Friction: stop the sliding, up to mu times the normal impulse.
            const Vec3 vt = vr - vn * nrm;
            const double st = vt.norm();
            if (st > 1e-9) {
                const Vec3 tdir = vt / st;
                const Vec3 rt = rb.cross(tdir);
                const double invt = invM + ob.invMass + (ob.invMass > 0 ? rt.dot(ob.invInertia * rt) : 0.0);
                J -= std::min(st / invt, ob.friction * jn) * tdir;
            }
            apply(J);
            o.push(body, -J, at);
            ++contacts_;
        };
        for (const int k : near_) {
            const ObstacleBox& b = o.boxes[std::size_t(k)];
            const double reach = b.reach + r + 0.05;
            if ((p - b.centre).squaredNorm() > reach * reach) continue;
            Vec3 nrm, surf;
            const double gap = boxDistance(b, p, nrm, surf) - r;
            meet(b.body, gap, nrm, surf);
        }
        // A triangle holds what is in front of it, over it. A centre that got behind some (at most half a metre: beyond
        // that it is on the far side of a wall) goes back out through the nearest of them only.
        const ObstacleFace* out = nullptr;
        double behind = -0.5;
        for (const int k : nearFace_) {
            const ObstacleFace& f = o.faces[std::size_t(k)];
            const double h = (p - f.a).dot(f.n);
            if (h <= behind || h > r + 0.5 || !f.covers(p)) continue;
            if (h >= 0) meet(f.body, h - r, f.n, p - h * f.n);
            else behind = h, out = &f;
        }
        if (out) meet(out->body, behind - r, out->n, p - behind * out->n);
    };
    for (std::size_t i = 0; i < n; ++i) {
        if (!collides_[i]) continue;
        touch(x_[i], r_[i], 1.0 / m_[i], [&] { return v_[i]; }, [&](const Vec3& J) { v_[i] += kick(i, J); });
    }
    for (const Skin& k : skin_) {
        if ((x_[std::size_t(k.n[0])] - x_[std::size_t(k.n[1])]).squaredNorm() > k.span2) continue;
        Vec3 p = Vec3::Zero();
        double invM = 0;
        for (int j = 0; j < 4; ++j)
            if (k.w[std::size_t(j)] != 0) {
                const std::size_t i = std::size_t(k.n[std::size_t(j)]);
                p += k.w[std::size_t(j)] * x_[i];
                invM += k.w[std::size_t(j)] * k.w[std::size_t(j)] / m_[i];
            }
        touch(
            p, k.r, invM,
            [&] {
                Vec3 v = Vec3::Zero();
                for (int j = 0; j < 4; ++j) v += k.w[std::size_t(j)] * v_[std::size_t(k.n[std::size_t(j)])];
                return v;
            },
            [&](const Vec3& J) {
                for (int j = 0; j < 4; ++j) {
                    const std::size_t i = std::size_t(k.n[std::size_t(j)]);
                    v_[i] += kick(i, k.w[std::size_t(j)] * J);
                }
            });
    }
}

double NodeBeam::stableStep() const {
    std::vector<double> sum(x_.size(), 0.0);
    for (std::size_t e = 0; e < a_.size(); ++e) {
        if (dead_[e]) continue;
        sum[std::size_t(a_[e])] += k_[e];
        sum[std::size_t(b_[e])] += k_[e];
    }
    double worst = 0;
    for (std::size_t i = 0; i < x_.size(); ++i) worst = std::max(worst, 2.0 * sum[i] / m_[i]);
    return worst > 0 ? 2.0 / std::sqrt(worst) : 1e30;
}

double NodeBeam::kineticEnergy() const {
    double e = 0;
    for (std::size_t i = 0; i < x_.size(); ++i) {
        e += 0.5 * m_[i] * v_[i].squaredNorm();
        if (crossM_[i] > 0) e += 0.5 * crossM_[i] * (v_[i] - v_[i].dot(crossAxis_[i]) * crossAxis_[i]).squaredNorm();
    }
    return e;
}

double NodeBeam::elasticEnergy() const {
    double e = 0;
    for (std::size_t k = 0; k < a_.size(); ++k) {
        if (dead_[k]) continue;
        const double s = (x_[std::size_t(b_[k])] - x_[std::size_t(a_[k])]).norm() - L0_[k];
        e += 0.5 * k_[k] * s * s;
    }
    return e;
}

}  // namespace dc::softbody
