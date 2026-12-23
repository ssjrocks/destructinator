// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Water/Mesh.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <numeric>
#include <unordered_map>
#include <unordered_set>

namespace dc::water {

namespace {

std::uint64_t edgeKey(int a, int b) {
    return (std::uint64_t(std::uint32_t(a)) << 32) | std::uint32_t(b);
}

double cross2(const Vec2& a, const Vec2& b) { return a.x() * b.y() - a.y() * b.x(); }

// Two unit vectors e1, e2 with e1 x e2 = n.
void basis(const Vec3& n, Vec3& e1, Vec3& e2) {
    const Vec3 helper = std::abs(n.x()) < 0.9 ? Vec3::UnitX() : Vec3::UnitY();
    e1 = helper.cross(n).normalized();
    e2 = n.cross(e1);
}

// Removes consecutive repeats (cyclically) and spikes (a, b, a) from a polygon given by vertex indices: what a
// section closing to a line leaves after welding. Such parts need no cap: the surface already closes there.
void tidyLoop(std::vector<int>& loop) {
    bool changed = true;
    while (changed && loop.size() >= 3) {
        changed = false;
        for (std::size_t i = 0; i < loop.size() && loop.size() >= 2; ++i) {
            const std::size_t n = loop.size(), j = (i + 1) % n;
            if (loop[i] == loop[j]) {
                loop.erase(loop.begin() + j);
                changed = true;
                break;
            }
        }
        if (changed || loop.size() < 3) continue;
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const std::size_t n = loop.size(), p = (i + n - 1) % n, q = (i + 1) % n;
            if (loop[p] == loop[q]) {  // a spike p -> i -> p: drop i and one copy of p
                const std::size_t hi = std::max(i, q), lo = std::min(i, q);
                loop.erase(loop.begin() + hi);
                loop.erase(loop.begin() + lo);
                changed = true;
                break;
            }
        }
    }
    if (loop.size() < 3) loop.clear();
}

// Triangulates a loop of mesh vertices lying in a plane of normal n, adding triangles that face along n.
void capLoop(TriMesh& m, const std::vector<int>& loop, const Vec3& n) {
    if (loop.size() < 3) return;
    Vec3 e1, e2;
    basis(n, e1, e2);
    std::vector<Vec2> p(loop.size());
    for (std::size_t i = 0; i < loop.size(); ++i) p[i] = Vec2(m.v[loop[i]].dot(e1), m.v[loop[i]].dot(e2));
    double area2 = 0;
    for (std::size_t i = 0; i < p.size(); ++i) area2 += cross2(p[i], p[(i + 1) % p.size()]);
    // A loop running the other way round would be a hole in a cap, which hull cuts don't make; a loop of no area
    // needs no cap.
    double scale = 0;
    for (const Vec2& q : p) scale = std::max(scale, q.squaredNorm());
    if (area2 <= 1e-12 * std::max(scale, 1e-12)) return;
    for (const Tri& t : triangulate(p)) m.t.push_back({loop[t[0]], loop[t[1]], loop[t[2]]});
}

}  // namespace

double TriMesh::volume() const {
    double s = 0;
    for (const Tri& f : t) s += v[f[0]].dot(v[f[1]].cross(v[f[2]]));
    return s / 6.0;
}

Vec3 TriMesh::centroid() const {
    Vec3 c = Vec3::Zero();
    double s = 0;
    for (const Tri& f : t) {
        const double d = v[f[0]].dot(v[f[1]].cross(v[f[2]]));
        c += d * (v[f[0]] + v[f[1]] + v[f[2]]);
        s += d;
    }
    return s != 0 ? Vec3(c / (4.0 * s)) : Vec3::Zero();
}

double TriMesh::area() const {
    double a = 0;
    for (const Tri& f : t) a += 0.5 * (v[f[1]] - v[f[0]]).cross(v[f[2]] - v[f[0]]).norm();
    return a;
}

Eigen::AlignedBox3d TriMesh::bounds() const {
    Eigen::AlignedBox3d b;
    for (const Tri& f : t)
        for (int k : f) b.extend(v[k]);
    return b;
}

bool TriMesh::closed() const {
    std::unordered_map<std::uint64_t, int> edges;
    edges.reserve(t.size() * 3);
    for (const Tri& f : t)
        for (int k = 0; k < 3; ++k) ++edges[edgeKey(f[k], f[(k + 1) % 3])];
    for (const auto& [key, count] : edges) {
        if (count != 1) return false;
        const int a = int(key >> 32), b = int(key & 0xffffffffu);
        const auto r = edges.find(edgeKey(b, a));
        if (r == edges.end() || r->second != 1) return false;
    }
    return !t.empty();
}

bool TriMesh::contains(const Vec3& p) const {
    // Van Oosterom & Strackee: the solid angle of each triangle seen from p.
    double w = 0;
    for (const Tri& f : t) {
        const Vec3 a = v[f[0]] - p, b = v[f[1]] - p, c = v[f[2]] - p;
        const double la = a.norm(), lb = b.norm(), lc = c.norm();
        const double num = a.dot(b.cross(c));
        const double den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
        w += 2.0 * std::atan2(num, den);
    }
    return w / (4.0 * M_PI) > 0.5;
}

void TriMesh::weld(double tol, std::vector<int>* remapOut) {
    std::map<std::array<long long, 3>, int> cell;
    std::vector<int> remap(v.size());
    std::vector<Vec3> nv;
    for (std::size_t i = 0; i < v.size(); ++i) {
        // Cells of size tol: our generators make duplicates that agree to far better (+0 and -0 across y = 0).
        const std::array<long long, 3> key{std::llround(v[i].x() / tol), std::llround(v[i].y() / tol),
                                           std::llround(v[i].z() / tol)};
        const auto [it, fresh] = cell.emplace(key, int(nv.size()));
        if (fresh) nv.push_back(v[i]);
        remap[i] = it->second;
    }
    std::vector<Tri> nt;
    nt.reserve(t.size());
    for (const Tri& f : t) {
        const Tri g{remap[f[0]], remap[f[1]], remap[f[2]]};
        if (g[0] != g[1] && g[1] != g[2] && g[2] != g[0]) nt.push_back(g);
    }
    // A pair of triangles on the same three vertices facing opposite ways is a fin of no thickness (where two
    // sides of a hull meet in its centreline plane, at a stem): both go.
    std::map<std::array<int, 3>, std::vector<std::size_t>> same;
    for (std::size_t i = 0; i < nt.size(); ++i) {
        std::array<int, 3> k = nt[i];
        std::sort(k.begin(), k.end());
        same[k].push_back(i);
    }
    std::vector<bool> drop(nt.size(), false);
    auto even = [](const Tri& f) {  // the same cyclic order as its sorted vertices
        const int lo = int(std::min_element(f.begin(), f.end()) - f.begin());
        return f[(lo + 1) % 3] < f[(lo + 2) % 3];
    };
    for (auto& [k, list] : same) {
        std::vector<std::size_t> up, down;
        for (std::size_t i : list) (even(nt[i]) ? up : down).push_back(i);
        for (std::size_t j = 0; j < std::min(up.size(), down.size()); ++j) drop[up[j]] = drop[down[j]] = true;
    }
    std::vector<Tri> kept;
    for (std::size_t i = 0; i < nt.size(); ++i)
        if (!drop[i]) kept.push_back(nt[i]);
    v = std::move(nv);
    t = std::move(kept);
    std::vector<int> after;
    compact(&after);
    if (remapOut) {
        remapOut->resize(remap.size());
        for (std::size_t i = 0; i < remap.size(); ++i) (*remapOut)[i] = after[remap[i]];
    }
}

void TriMesh::compact(std::vector<int>* remapOut) {
    std::vector<int> remap(v.size(), -1);
    std::vector<Vec3> nv;
    for (Tri& f : t)
        for (int& k : f) {
            if (remap[k] < 0) {
                remap[k] = int(nv.size());
                nv.push_back(v[k]);
            }
            k = remap[k];
        }
    v = std::move(nv);
    if (remapOut) *remapOut = std::move(remap);
}

std::vector<Tri> triangulate(const std::vector<Vec2>& p) {
    std::vector<Tri> out;
    const int n = int(p.size());
    if (n < 3) return out;
    double area2 = 0, scale = 0;
    for (int i = 0; i < n; ++i) {
        area2 += cross2(p[i], p[(i + 1) % n]);
        scale = std::max(scale, (p[i] - p[0]).squaredNorm());
    }
    std::vector<int> idx(n);
    std::iota(idx.begin(), idx.end(), 0);
    if (area2 < 0) std::reverse(idx.begin(), idx.end());
    const double eps = 1e-14 * std::max(scale, 1e-30);
    auto turn = [&](int a, int b, int c) { return cross2(p[b] - p[a], p[c] - p[a]); };
    auto strictlyInside = [&](int a, int b, int c, int q) {
        return turn(a, b, q) > eps && turn(b, c, q) > eps && turn(c, a, q) > eps;
    };
    int guard = 0;
    while (idx.size() > 3 && guard++ < 4 * n * n) {
        const int m = int(idx.size());
        int pick = -1;
        for (int i = 0; i < m && pick < 0; ++i) {
            const int a = idx[(i + m - 1) % m], b = idx[i], c = idx[(i + 1) % m];
            if (turn(a, b, c) < -eps) continue;  // reflex
            bool ear = true;
            for (int q : idx)
                if (q != a && q != b && q != c && p[q] != p[a] && p[q] != p[b] && p[q] != p[c] &&
                    strictlyInside(a, b, c, q)) {
                    ear = false;
                    break;
                }
            if (ear) pick = i;
        }
        if (pick < 0) pick = 0;  // a degenerate polygon: clip anyway rather than loop
        out.push_back({idx[(pick + m - 1) % m], idx[pick], idx[(pick + 1) % m]});
        idx.erase(idx.begin() + pick);
    }
    if (idx.size() == 3) out.push_back({idx[0], idx[1], idx[2]});
    return out;
}

TriMesh clip(const TriMesh& m, const Vec3& n, double d) {
    TriMesh out;
    out.v = m.v;
    std::vector<double> s(m.v.size());
    for (std::size_t i = 0; i < m.v.size(); ++i) s[i] = n.dot(m.v[i]) - d;
    std::unordered_map<std::uint64_t, int> cut;
    auto cutVertex = [&](int a, int b) {
        const int lo = std::min(a, b), hi = std::max(a, b);
        const auto [it, fresh] = cut.emplace(edgeKey(lo, hi), int(out.v.size()));
        if (fresh) {
            const double f = s[lo] / (s[lo] - s[hi]);
            out.v.push_back(m.v[lo] + f * (m.v[hi] - m.v[lo]));
        }
        return it->second;
    };
    for (const Tri& f : m.t) {
        const int in = (s[f[0]] <= 0) + (s[f[1]] <= 0) + (s[f[2]] <= 0);
        if (in == 3) {
            out.t.push_back(f);
            continue;
        }
        if (in == 0) continue;
        int poly[4], np = 0;
        for (int k = 0; k < 3; ++k) {
            const int cur = f[k], nxt = f[(k + 1) % 3];
            if (s[cur] <= 0) poly[np++] = cur;
            if ((s[cur] < 0 && s[nxt] > 0) || (s[cur] > 0 && s[nxt] < 0)) poly[np++] = cutVertex(cur, nxt);
        }
        if (np >= 3) out.t.push_back({poly[0], poly[1], poly[2]});
        if (np == 4) out.t.push_back({poly[0], poly[2], poly[3]});
    }
    // The cap: the clipped surface's open edges, each taken the other way round, in loops on the plane.
    std::unordered_set<std::uint64_t> edges;
    for (const Tri& f : out.t)
        for (int k = 0; k < 3; ++k) edges.insert(edgeKey(f[k], f[(k + 1) % 3]));
    std::unordered_multimap<int, int> next;  // cap edges: from -> to
    for (const Tri& f : out.t)
        for (int k = 0; k < 3; ++k) {
            const int a = f[k], b = f[(k + 1) % 3];
            if (!edges.count(edgeKey(b, a))) next.emplace(b, a);
        }
    while (!next.empty()) {
        std::vector<int> loop;
        auto it = next.begin();
        const int start = it->first;
        int at = start;
        while (true) {
            loop.push_back(at);
            const auto e = next.find(at);
            if (e == next.end()) break;
            const int to = e->second;
            next.erase(e);
            if (to == start) break;
            at = to;
            if (loop.size() > out.v.size()) break;
        }
        tidyLoop(loop);
        capLoop(out, loop, n);
    }
    out.compact();
    return out;
}

TriMesh clipBox(const TriMesh& m, const Eigen::AlignedBox3d& box) {
    TriMesh r = m;
    for (int a = 0; a < 3; ++a) {
        r = clip(r, Vec3::Unit(a), box.max()[a]);
        r = clip(r, -Vec3::Unit(a), -box.min()[a]);
    }
    return r;
}

TriMesh boxMesh(const Vec3& lo, const Vec3& hi) {
    TriMesh m;
    for (int i = 0; i < 8; ++i)
        m.v.emplace_back(i & 1 ? hi.x() : lo.x(), i & 2 ? hi.y() : lo.y(), i & 4 ? hi.z() : lo.z());
    m.t = {{0, 4, 6}, {0, 6, 2}, {1, 3, 7}, {1, 7, 5}, {0, 1, 5}, {0, 5, 4},
           {2, 6, 7}, {2, 7, 3}, {0, 2, 3}, {0, 3, 1}, {4, 5, 7}, {4, 7, 6}};
    return m;
}

TriMesh HullForm::mesh() const {
    TriMesh m;
    const int S = int(x.size()), K = int(z.size()), N = 2 * K;
    if (S < 2 || K < 2) return m;
    // Each section anticlockwise about +x in (y, z): up the +y side, across the deck, down the -y side.
    for (int i = 0; i < S; ++i)
        for (int j = 0; j < N; ++j) {
            const int k = j < K ? j : N - 1 - j;
            const double hb = y[i][k];
            m.v.emplace_back(x[i], j < K ? hb : -hb, z[k]);
        }
    auto at = [&](int i, int j) { return i * N + (j % N); };
    for (int i = 0; i + 1 < S; ++i)
        for (int j = 0; j < N; ++j) {
            const int a = at(i, j), b = at(i, j + 1), c = at(i + 1, j + 1), d = at(i + 1, j);
            // A twisted quad splits along its shorter diagonal, which keeps the facets closest to a curved surface
            // and is the same on a quad's mirror image, so a symmetric hull stays symmetric (port and starboard,
            // and fore and aft). A tie (a flat quad, where the split changes nothing) goes the mirrored way.
            const double ac = (m.v[a] - m.v[c]).norm(), bd = (m.v[b] - m.v[d]).norm();
            const double tie = 1e-12 * (ac + bd);
            if (ac < bd - tie || (std::abs(ac - bd) <= tie && j < K)) {
                m.t.push_back({a, b, c});
                m.t.push_back({a, c, d});
            } else {
                m.t.push_back({a, b, d});
                m.t.push_back({b, c, d});
            }
        }
    std::vector<int> aft(N), fore(N);
    for (int j = 0; j < N; ++j) {
        aft[j] = at(0, j);
        fore[j] = at(S - 1, j);
    }
    // Weld first (the keel line and a stem close up there), following where the end sections' vertices went.
    std::vector<int> remap;
    m.weld(1e-9, &remap);
    for (int& k : aft) k = remap[k];
    for (int& k : fore) k = remap[k];
    std::reverse(aft.begin(), aft.end());  // the stern's cap faces aft
    tidyLoop(aft);
    tidyLoop(fore);
    capLoop(m, aft, -Vec3::UnitX());
    capLoop(m, fore, Vec3::UnitX());
    return m;
}

}  // namespace dc::water
