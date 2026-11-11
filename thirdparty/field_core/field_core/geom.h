// geom.h: points, lines and arcs, paths made of them, and exact distances between shapes (a shape is a set of
// lines and arcs, or a simple polygon, grown by a radius: a track, a via, a hole, a pad, a keepout).
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "detmath.h"

namespace fp {

struct V {
    double x = 0, y = 0;
    V() {}
    V(double x_, double y_) : x(x_), y(y_) {}
    V operator+(V o) const { return {x + o.x, y + o.y}; }
    V operator-(V o) const { return {x - o.x, y - o.y}; }
    V operator*(double s) const { return {x * s, y * s}; }
    V operator-() const { return {-x, -y}; }
    bool operator==(V o) const { return x == o.x && y == o.y; }
    bool operator!=(V o) const { return !(*this == o); }
};
inline double dot(V a, V b) { return a.x * b.x + a.y * b.y; }
inline double cross(V a, V b) { return a.x * b.y - a.y * b.x; }
inline double norm(V a) { return std::sqrt(a.x * a.x + a.y * a.y); }
inline double dist(V a, V b) { return norm(a - b); }
inline double dist2(V a, V b) { V d = a - b; return d.x * d.x + d.y * d.y; }
inline V unit(V a) { double l = norm(a); return l > 0 ? a * (1.0 / l) : V(1, 0); }
inline V perp(V a) { return {-a.y, a.x}; }
inline V polar(double ang) { return {dm::cos(ang), dm::sin(ang)}; }

struct Box {
    double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
    void add(V p) { x0 = std::min(x0, p.x); y0 = std::min(y0, p.y); x1 = std::max(x1, p.x); y1 = std::max(y1, p.y); }
    void add(const Box &b) { x0 = std::min(x0, b.x0); y0 = std::min(y0, b.y0); x1 = std::max(x1, b.x1); y1 = std::max(y1, b.y1); }
    Box grown(double m) const { Box b = *this; b.x0 -= m; b.y0 -= m; b.x1 += m; b.y1 += m; return b; }
    bool meets(const Box &o) const { return !(o.x0 > x1 || o.x1 < x0 || o.y0 > y1 || o.y1 < y0); }
    bool empty() const { return x0 > x1; }
};

// angle a seen from an arc starting at a0 and sweeping sw (signed): inside the sweep?
inline bool in_sweep(double a, double a0, double sw) {
    double d = sw >= 0 ? dm::pymod(a - a0, dm::TWO_PI) : dm::pymod(a0 - a, dm::TWO_PI);
    double s = std::fabs(sw);
    return d <= s + 1e-12 || d >= dm::TWO_PI - 1e-12;
}

// a line (arc=false) from a to b, or an arc round c of radius r from angle a0 sweeping sw (signed), a and b its
// ends (kept exactly as given, so pieces of a path meet bit for bit)
struct Prim {
    bool arc = false;
    V a, b, c;
    double r = 0, a0 = 0, sw = 0;
    V us, ue;   // arc: unit directions from the centre to its start and end
    // a direction from the centre inside the sweep?  (no angles: crosses with the end directions)
    bool has_dir(V d) const {
        double s = std::fabs(sw);
        if (s >= dm::TWO_PI - 1e-12) return true;
        V p = sw >= 0 ? us : ue, q = sw >= 0 ? ue : us;   // ccw from p to q
        double eps = 1e-12 * (std::fabs(d.x) + std::fabs(d.y));
        if (s <= dm::PI) return cross(p, d) >= -eps && cross(d, q) >= -eps;
        return !(cross(q, d) > eps && cross(d, p) > eps);
    }
    static Prim line(V a, V b) { Prim p; p.a = a; p.b = b; return p; }
    // arc round c from point s to point e, turning ccw (sw > 0) or cw; full turns not allowed
    static Prim arc_cse(V c, V s, V e, bool ccw) {
        Prim p; p.arc = true; p.c = c; p.a = s; p.b = e; p.r = dist(c, s);
        p.a0 = dm::atan2(s.y - c.y, s.x - c.x);
        double a1 = dm::atan2(e.y - c.y, e.x - c.x);
        p.sw = ccw ? dm::pymod(a1 - p.a0, dm::TWO_PI) : -dm::pymod(p.a0 - a1, dm::TWO_PI);
        p.us = (s - c) * (1.0 / p.r); p.ue = (e - c) * (1.0 / p.r);
        return p;
    }
    // arc round c of radius r from angle a0 sweeping sw; ends computed
    static Prim arc_ang(V c, double r, double a0, double sw) {
        Prim p; p.arc = true; p.c = c; p.r = r; p.a0 = a0; p.sw = sw;
        p.us = polar(a0); p.ue = polar(a0 + sw);
        p.a = c + p.us * r; p.b = c + p.ue * r;
        return p;
    }
    double length() const { return arc ? r * std::fabs(sw) : dist(a, b); }
    V at(double t) const {   // t in [0, 1]
        if (t <= 0) return a;
        if (t >= 1) return b;
        if (!arc) return a + (b - a) * t;
        return c + polar(a0 + sw * t) * r;
    }
    V tangent(double t) const {
        if (!arc) return unit(b - a);
        V d = polar(a0 + sw * t);
        return sw >= 0 ? perp(d) : -perp(d);
    }
    Prim reversed() const {
        Prim p = *this; std::swap(p.a, p.b);
        if (arc) { p.a0 = a0 + sw; p.sw = -sw; std::swap(p.us, p.ue); }
        return p;
    }
    Box box() const {
        Box bb; bb.add(a); bb.add(b);
        if (arc) {
            for (int k = 0; k < 4; ++k) {
                V dir(k == 0 ? 1 : k == 2 ? -1 : 0, k == 1 ? 1 : k == 3 ? -1 : 0);
                if (has_dir(dir)) bb.add(c + V(k == 0 ? r : k == 2 ? -r : 0, k == 1 ? r : k == 3 ? -r : 0));
            }
        }
        return bb;
    }
};

// ---- distances between the cores

inline double d_pt_seg(V p, V a, V b) {
    V ab = b - a; double L2 = dot(ab, ab);
    if (L2 <= 0) return dist(p, a);
    double t = dot(p - a, ab) / L2;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    return dist(p, a + ab * t);
}
inline double d_pt_arc(V p, const Prim &q) {
    V d = p - q.c; double rr = norm(d);
    if (rr > 0 && q.has_dir(d)) return std::fabs(rr - q.r);
    return std::min(dist(p, q.a), dist(p, q.b));
}
inline double d_pt_prim(V p, const Prim &q) { return q.arc ? d_pt_arc(p, q) : d_pt_seg(p, q.a, q.b); }

inline int orient(V a, V b, V c) {
    double v = cross(b - a, c - a);
    return v > 0 ? 1 : v < 0 ? -1 : 0;
}
inline bool seg_cross(V a, V b, V c, V d) {
    int o1 = orient(a, b, c), o2 = orient(a, b, d), o3 = orient(c, d, a), o4 = orient(c, d, b);
    if (o1 != o2 && o3 != o4 && o1 * o2 <= 0 && o3 * o4 <= 0) return true;
    return false;
}
inline double d_seg_seg(V a, V b, V c, V d) {
    if (seg_cross(a, b, c, d)) return 0.0;
    return std::min(std::min(d_pt_seg(a, c, d), d_pt_seg(b, c, d)), std::min(d_pt_seg(c, a, b), d_pt_seg(d, a, b)));
}
inline double d_seg_arc(V a, V b, const Prim &q) {
    double best = std::min(d_pt_arc(a, q), d_pt_arc(b, q));
    best = std::min(best, std::min(d_pt_seg(q.a, a, b), d_pt_seg(q.b, a, b)));
    if (best == 0) return 0;
    V ab = b - a; double L2 = dot(ab, ab);
    if (L2 <= 0) return best;
    // the line meets the circle inside the sweep and inside the segment: 0
    V f = a - q.c;
    double B = dot(f, ab), C = dot(f, f) - q.r * q.r, disc = B * B - L2 * C;
    if (disc >= 0) {
        double sq = std::sqrt(disc);
        for (double t : {(-B - sq) / L2, (-B + sq) / L2}) {
            if (t < 0 || t > 1) continue;
            V p = a + ab * t; V d = p - q.c;
            if (q.has_dir(d)) return 0.0;
        }
    }
    // the foot of the centre on the segment, and the arc point toward it
    double t = -B / L2;
    if (t > 0 && t < 1) {
        V foot = a + ab * t; V d = foot - q.c; double l = norm(d);
        if (l > 0 && q.has_dir(d)) best = std::min(best, std::fabs(l - q.r));
    }
    return best;
}
inline double d_arc_arc(const Prim &p, const Prim &q) {
    double best = std::min(std::min(d_pt_arc(p.a, q), d_pt_arc(p.b, q)), std::min(d_pt_arc(q.a, p), d_pt_arc(q.b, p)));
    if (best == 0) return 0;
    V dc = q.c - p.c; double D = norm(dc);
    if (D < 1e-12) {   // concentric: the radii apart where the sweeps overlap
        if (q.has_dir(p.a - q.c) || q.has_dir(p.b - q.c) || p.has_dir(q.a - p.c) || p.has_dir(q.b - p.c))
            best = std::min(best, std::fabs(p.r - q.r));
        return best;
    }
    // the circles cross inside both sweeps: 0
    if (D <= p.r + q.r && D >= std::fabs(p.r - q.r)) {
        double a = (p.r * p.r - q.r * q.r + D * D) / (2 * D);
        double h2 = p.r * p.r - a * a; double h = h2 > 0 ? std::sqrt(h2) : 0;
        V u = dc * (1.0 / D); V m = p.c + u * a;
        for (double s : {1.0, -1.0}) {
            V x = m + perp(u) * (h * s);
            if (p.has_dir(x - p.c) && q.has_dir(x - q.c)) return 0.0;
        }
    }
    // the points of each arc on the line of centres
    V u = dc * (1.0 / D);
    V cp[2] = {p.c + u * p.r, p.c - u * p.r}, cq[2] = {q.c - u * q.r, q.c + u * q.r};
    for (int i = 0; i < 2; ++i) {
        if (!p.has_dir(cp[i] - p.c)) continue;
        best = std::min(best, d_pt_arc(cp[i], q));
    }
    for (int i = 0; i < 2; ++i) {
        if (!q.has_dir(cq[i] - q.c)) continue;
        best = std::min(best, d_pt_arc(cq[i], p));
    }
    return best;
}
inline double d_prim(const Prim &p, const Prim &q) {
    if (!p.arc && !q.arc) return d_seg_seg(p.a, p.b, q.a, q.b);
    if (!p.arc) return d_seg_arc(p.a, p.b, q);
    if (!q.arc) return d_seg_arc(q.a, q.b, p);
    return d_arc_arc(p, q);
}

// ---- paths

struct Path {
    std::vector<Prim> p;
    bool empty() const { return p.empty(); }
    V start() const { return p.front().a; }
    V end() const { return p.back().b; }
    double length() const { double s = 0; for (auto &q : p) s += q.length(); return s; }
    void line(V a, V b) { if (dist(a, b) > 0) p.push_back(Prim::line(a, b)); }
    void line_to(V b) { line(p.back().b, b); }
    void add(const Prim &q) { if (q.length() > 0 || p.empty()) p.push_back(q); }
    void append(const Path &o) { for (auto &q : o.p) p.push_back(q); }
    Path reversed() const { Path r; for (size_t i = p.size(); i-- > 0;) r.p.push_back(p[i].reversed()); return r; }
    Box box() const { Box b; for (auto &q : p) b.add(q.box()); return b; }
    V at_len(double s) const {   // the point s along the path
        for (auto &q : p) {
            double L = q.length();
            if (s <= L) return q.at(L > 0 ? s / L : 0);
            s -= L;
        }
        return end();
    }
    static Path seg(V a, V b) { Path r; r.p.push_back(Prim::line(a, b)); return r; }
};

// start replaced by s (and end by e): a short line joins s to the old start when they differ
inline void pin_start(Path &P, V s) {
    if (P.p.empty()) { P.p.push_back(Prim::line(s, s)); return; }
    V a = P.start();
    if (a == s) return;
    Prim &f = P.p.front();
    if (!f.arc) { f.a = s; return; }   // a line: its first point replaced (as the prototype's polylines)
    P.p.insert(P.p.begin(), Prim::line(s, a));
}
inline void pin_end(Path &P, V e) {
    if (P.p.empty()) { P.p.push_back(Prim::line(e, e)); return; }
    V b = P.end();
    if (b == e) return;
    Prim &l = P.p.back();
    if (!l.arc) { l.b = e; return; }
    P.p.push_back(Prim::line(b, e));
}

// ---- shapes: a set of lines and arcs (a track, a via as a point, a capsule) or a simple polygon, grown by rad

struct Shape {
    std::vector<Prim> prims;   // the core (points are zero-length lines)
    std::vector<Box> pb;       // each prim's box
    std::vector<V> poly;       // or a simple polygon (filled)
    double rad = 0;
    Box bb;
    void finish() {
        Box b; pb.clear();
        for (auto &q : prims) { pb.push_back(q.box()); b.add(pb.back()); }
        for (auto &v : poly) b.add(v);
        bb = b.grown(rad);
    }
    static Shape disk(V c, double r) { Shape s; s.prims.push_back(Prim::line(c, c)); s.rad = r; s.finish(); return s; }
    static Shape capsule(V a, V b, double r) { Shape s; s.prims.push_back(Prim::line(a, b)); s.rad = r; s.finish(); return s; }
    static Shape track(const Path &P, double halfw) {
        Shape s; s.prims = P.p; if (s.prims.empty()) s.prims.push_back(Prim::line(V(), V()));
        s.rad = halfw; s.finish(); return s;
    }
    static Shape polygon(const std::vector<V> &pts, double r = 0) { Shape s; s.poly = pts; s.rad = r; s.finish(); return s; }
};

inline bool pt_in_poly(V p, const std::vector<V> &poly) {
    bool in = false; size_t n = poly.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        V a = poly[i], b = poly[j];
        if ((a.y > p.y) != (b.y > p.y)) {
            double x = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if (p.x < x) in = !in;
        }
    }
    return in;
}
inline double d_poly_prim(const std::vector<V> &poly, const Prim &q) {
    if (pt_in_poly(q.a, poly)) return 0.0;
    double best = 1e300; size_t n = poly.size();
    for (size_t i = 0; i < n; ++i) {
        Prim e = Prim::line(poly[i], poly[(i + 1) % n]);
        best = std::min(best, d_prim(e, q));
        if (best == 0) return 0;
    }
    return best;
}
inline double d_poly_poly(const std::vector<V> &A, const std::vector<V> &B) {
    if (pt_in_poly(A[0], B) || pt_in_poly(B[0], A)) return 0.0;
    double best = 1e300;
    for (size_t i = 0; i < A.size(); ++i) {
        Prim e = Prim::line(A[i], A[(i + 1) % A.size()]);
        best = std::min(best, d_poly_prim(B, e));
        if (best == 0) return 0;
    }
    return best;
}
// closer than gap (rads taken off)?  Pieces far from the other shape's box are skipped.
inline bool closer_core(const Shape &s, const Shape &t, double gap) {
    double lim = gap + s.rad + t.rad;
    if (!s.poly.empty() || !t.poly.empty()) {
        const Shape &P = !s.poly.empty() ? s : t, &Q = !s.poly.empty() ? t : s;
        if (!Q.poly.empty()) return d_poly_poly(P.poly, Q.poly) < lim;
        Box pbx = P.bb.grown(lim);   // P.bb includes its rad; generous
        for (size_t i = 0; i < Q.prims.size(); ++i) {
            if (!Q.pb[i].meets(pbx)) continue;
            if (d_poly_prim(P.poly, Q.prims[i]) < lim) return true;
        }
        return false;
    }
    Box tb = t.bb.grown(gap + s.rad), sb = s.bb.grown(gap + t.rad);
    for (size_t i = 0; i < s.prims.size(); ++i) {
        if (!s.pb[i].meets(tb)) continue;
        Box bi = s.pb[i].grown(lim);
        for (size_t j = 0; j < t.prims.size(); ++j) {
            if (!t.pb[j].meets(bi) || !t.pb[j].meets(sb)) continue;
            if (d_prim(s.prims[i], t.prims[j]) < lim) return true;
        }
    }
    return false;
}
// distance between the cores (rad not taken off)
inline double d_core(const Shape &s, const Shape &t) {
    double best = 1e300;
    if (!s.poly.empty() && !t.poly.empty()) return d_poly_poly(s.poly, t.poly);
    if (!s.poly.empty()) { for (auto &q : t.prims) { best = std::min(best, d_poly_prim(s.poly, q)); if (best == 0) break; } return best; }
    if (!t.poly.empty()) { for (auto &q : s.prims) { best = std::min(best, d_poly_prim(t.poly, q)); if (best == 0) break; } return best; }
    for (auto &p : s.prims) for (auto &q : t.prims) { best = std::min(best, d_prim(p, q)); if (best == 0) return 0; }
    return best;
}
inline double d_shape(const Shape &s, const Shape &t) { return std::max(0.0, d_core(s, t) - s.rad - t.rad); }
// closer than gap?  (the cheap test first)
inline bool closer(const Shape &s, const Shape &t, double gap) {
    if (!s.bb.grown(gap).meets(t.bb)) return false;
    return closer_core(s, t, gap);
}
inline double d_pt_shape(V p, const Shape &s) {
    double best = 1e300;
    if (!s.poly.empty()) {
        if (pt_in_poly(p, s.poly)) return 0.0;
        for (size_t i = 0; i < s.poly.size(); ++i) best = std::min(best, d_pt_seg(p, s.poly[i], s.poly[(i + 1) % s.poly.size()]));
    }
    for (auto &q : s.prims) best = std::min(best, d_pt_prim(p, q));
    return std::max(0.0, best - s.rad);
}

}  // namespace fp
