// grid.cpp: a field of several shapes, answering the planner's grid contract (grid.h).
//
// The lane at level v is built from the shapes' elements (points, lines, arcs, and the rays past a stroke's open
// ends).  Each element's offset at v is a generator (a circle, two lines, one or two concentric arcs), oriented with
// the level rising on its left.  Generators are split where the lane can change hands:
//   - where another generator of the same shape crosses them at v (a fold),
//   - where another shape's generator crosses them at v + blend (a seam, or the edge of a blend zone),
//   - at the feet of the fillet arcs: each corner of the raw offset at v + f (f the least radius) is the centre of
//     one arc of radius f that turns the lane over the corner (the lane is the boundary of the f-closing of the
//     region within v of the shapes, as in the design study's fl.py),
//   - on the board's box, and on a saddle's cut circle.
// A piece is kept where it is really on the lane (no shape nearer; inside a blend zone the traced curve takes over;
// the closing ball fits).  Inside blend zones the level curve of the smooth minimum is traced from where it leaves
// one shape's offset to where it joins the other's and fitted with biarcs (3 um), G1 at both ends.  The kept pieces
// are chained by their ends into components (closed or open).
#include "grid.h"
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <climits>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace fp {

namespace {
const double EPS = 1e-7;      // on-the-lane tolerance, mm
const double FIT_TOL = 3e-3;  // traced curves fitted to 3 um
const double COLK = 1e5;      // col = component * COLK + arclength
double nowsec() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

// ---- prims: parameter of a point, a piece between two parameters, intersections

double prim_param(const Prim &q, V x) {
    if (!q.arc) { V ab = q.b - q.a; double L2 = dot(ab, ab); return L2 > 0 ? dot(x - q.a, ab) / L2 : 0; }
    double ang = dm::atan2(x.y - q.c.y, x.x - q.c.x);
    double d = q.sw >= 0 ? dm::pymod(ang - q.a0, dm::TWO_PI) : dm::pymod(q.a0 - ang, dm::TWO_PI);
    double s = std::fabs(q.sw);
    if (s >= dm::TWO_PI - 1e-12) return d / s;
    if (d > s) return d - s < dm::TWO_PI - d ? 1.0 + (d - s) / s : -(dm::TWO_PI - d) / s;
    return d / s;
}
bool full_circle(const Prim &q) { return q.arc && std::fabs(q.sw) >= dm::TWO_PI - 1e-12; }
// the piece of q between parameters t0 < t1, its ends given exactly
Prim prim_sub(const Prim &q, double t0, double t1, V a, V b) {
    if (!q.arc) return Prim::line(a, b);
    static const bool dbg = getenv("FIELD_DEBUG") != nullptr;
    if (dbg && (dist(q.c + polar(q.a0 + q.sw * t0) * q.r, a) > 1e-6 || dist(q.c + polar(q.a0 + q.sw * t1) * q.r, b) > 1e-6)) fprintf(stderr, "prim_sub: t %g..%g ends off by %g %g (r %g sw %g)\n", t0, t1, dist(q.c + polar(q.a0 + q.sw * t0) * q.r, a), dist(q.c + polar(q.a0 + q.sw * t1) * q.r, b), q.r, q.sw);
    Prim o = Prim::arc_ang(q.c, q.r, q.a0 + q.sw * t0, q.sw * (t1 - t0));
    o.a = a; o.b = b; return o;
}
V prim_at(const Prim &q, double t) {
    if (!q.arc) return q.a + (q.b - q.a) * t;
    return q.c + polar(q.a0 + q.sw * t) * q.r;
}

void x_line_line(const Prim &p, const Prim &q, std::vector<V> &out) {
    V r = p.b - p.a, s = q.b - q.a; double den = cross(r, s);
    if (std::fabs(den) < 1e-14 * (norm(r) * norm(s) + 1e-30)) return;
    V w = q.a - p.a; double t = cross(w, s) / den, u = cross(w, r) / den;
    if (t < -1e-9 || t > 1 + 1e-9 || u < -1e-9 || u > 1 + 1e-9) return;
    out.push_back(p.a + r * t);
}
void x_line_arc(const Prim &p, const Prim &q, std::vector<V> &out) {
    V d = p.b - p.a; double L2 = dot(d, d); if (L2 <= 0) return;
    V f = p.a - q.c; double B = dot(f, d), C = dot(f, f) - q.r * q.r, disc = B * B - L2 * C;
    if (disc < -1e-12 * L2 * q.r * q.r) return;
    double sq = disc > 0 ? std::sqrt(disc) : 0;
    double ts[2] = {(-B - sq) / L2, (-B + sq) / L2}; int n = sq > 0 ? 2 : 1;
    for (int i = 0; i < n; ++i) {
        double t = ts[i]; if (t < -1e-9 || t > 1 + 1e-9) continue;
        V x = p.a + d * t; if (q.has_dir(x - q.c)) out.push_back(x);
    }
}
void x_arc_arc(const Prim &p, const Prim &q, std::vector<V> &out) {
    V dc = q.c - p.c; double D = norm(dc);
    if (D < 1e-12) return;
    if (D > p.r + q.r + 1e-12 || D < std::fabs(p.r - q.r) - 1e-12) return;
    double a = (p.r * p.r - q.r * q.r + D * D) / (2 * D);
    double h2 = p.r * p.r - a * a; double h = h2 > 0 ? std::sqrt(h2) : 0;
    V u = dc * (1.0 / D); V m = p.c + u * a;
    int n = h > 0 ? 2 : 1;
    for (int i = 0; i < n; ++i) {
        V x = m + perp(u) * (i == 0 ? h : -h);
        if (p.has_dir(x - p.c) && q.has_dir(x - q.c)) out.push_back(x);
    }
}
void intersect(const Prim &p, const Prim &q, std::vector<V> &out) {
    if (!p.arc && !q.arc) x_line_line(p, q, out);
    else if (!p.arc) x_line_arc(p, q, out);
    else if (!q.arc) x_line_arc(q, p, out);
    else x_arc_arc(p, q, out);
}
Box pbox(const Prim &q) { return full_circle(q) ? Box{q.c.x - q.r, q.c.y - q.r, q.c.x + q.r, q.c.y + q.r} : q.box(); }

double smin2(double a, double b, double k, double &wa, double &wb) {   // smooth minimum and its weights
    if (k <= 0 || std::fabs(a - b) >= k) { if (a <= b) { wa = 1; wb = 0; return a; } wa = 0; wb = 1; return b; }
    double h = (k - std::fabs(a - b)) / k;
    if (a <= b) { wa = 1 - h / 2; wb = h / 2; return a - h * h * k / 4; }
    wa = h / 2; wb = 1 - h / 2; return b - h * h * k / 4;
}
}  // namespace

// ============================================================================================ shapes and elements

struct FieldGrid::FShape {
    int kind = 0;                 // 0 hub, 1 stroke
    std::string id;
    V hub; double R0 = 10;
    Chart ch;                     // stroke: its curve and candidate grid (identity placement)
    bool round0 = false, round1 = false;
    double inner = 0.3, E = 100, Rc = 5;
    double s = 1, r = 1;          // strength, and the rate the level climbs at in its region (strongest s / s)
    double innerL() const { return inner * r; }   // the inner zone's edge as a level
    double base = 0, P = 0; bool periodic = false;
    double s_lo = 0, s_hi = 0, Lp = 0, Ce = 0, Cs = 0;
    const Curve &cv() const { return ch.cv; }
    // a stroke open at both ends splits the board: its level is signed (negative on its right) and its normals run
    // straight through it, as the stroke chart's did
    bool sided() const { return kind == 1 && !round0 && !round1; }
    int side(double ul) const { return ul <= Lp + Ce / 2 ? 1 : -1; }
    double mirror(double ul) const { double s = side(ul) > 0 ? ul + s_lo : s_hi - (ul - Lp - Ce); return side(ul) > 0 ? Lp + Ce + (s_hi - s) : s - s_lo; }
    // nearest point: distance and local u
    void near(V q, double &d, double &ul) const {
        if (kind == 0) { V e = q - hub; d = norm(e); ul = (dm::atan2(e.y, e.x) + dm::PI) * R0; return; }
        const Curve &C = cv(); int n = (int)C.pc.size();
        const std::vector<int> *cand = ch.cands(q);
        double best = 1e300, bs = 0;
        auto take = [&](int i) {
            if ((i < 0 && round0) || (i >= n && round1)) return;
            double dd, ss; near_piece(C, i, q, dd, ss); if (dd < best) { best = dd; bs = ss; }
        };
        if (cand) for (int i : *cand) take(i); else for (int i = -1; i <= n; ++i) take(i);
        if (best == 1e300) for (int i = -1; i <= n; ++i) take(i);
        d = best;
        if (round0 && bs <= 0 && dot(q - C.p0, C.t0) < -1e-12) {
            V nn = unit(q - C.p0); double th = dm::atan2(dot(nn, -C.t0), dot(nn, -perp(C.t0)));
            ul = 2 * Lp + Ce + Rc * std::max(0.0, std::min(dm::PI, th)); return;
        }
        if (round1 && bs >= C.S && dot(q - C.p1, C.t1) > 1e-12) {
            V nn = unit(q - C.p1); double th = dm::atan2(dot(nn, C.t1), dot(nn, perp(C.t1)));
            ul = Lp + Rc * std::max(0.0, std::min(dm::PI, th)); return;
        }
        V p, t; C.frame(bs, p, t); double o = dot(q - p, perp(t));
        ul = o >= 0 ? bs - s_lo : Lp + Ce + (s_hi - bs);
    }
    // hop at local u: foot and direction
    bool ray(double ul, V &F, V &n) const {
        if (periodic) ul = dm::pymod(ul, P);
        if (kind == 0) { F = hub; n = polar(ul / R0 - dm::PI); return ul >= 0 && ul <= P; }
        const Curve &C = cv(); V p, t;
        if (ul < 0 || ul > P) return false;
        if (ul <= Lp) { C.frame(ul + s_lo, p, t); F = p; n = perp(t); return true; }
        if (ul < Lp + Ce) {
            if (!round1) return false;
            double th = (ul - Lp) / Rc; F = C.p1; n = perp(C.t1) * dm::cos(th) + C.t1 * dm::sin(th); return true;
        }
        if (ul <= 2 * Lp + Ce) { C.frame(s_hi - (ul - Lp - Ce), p, t); F = p; n = -perp(t); return true; }
        if (!round0) return false;
        double th = (ul - 2 * Lp - Ce) / Rc; F = C.p0; n = -perp(C.t0) * dm::cos(th) - C.t0 * dm::sin(th); return true;
    }
};

struct El { int shape; int kind; V a, b; Prim q; };   // kind 0 point, 1 segment, 2 arc

struct FieldGrid::Impl {
    std::vector<El> els;
    std::vector<double> r;        // per shape: the rate (distances are scaled by it wherever they meet a level)
    // candidate elements per cell (lazy): those that can be within the blend of the nearest, with a lower bound on
    // their distance anywhere in the cell, nearest first (a scan stops once the bound passes the nearest + blend);
    // distances scaled by their shape's rate
    Box gb; double cell = 0.5; int nx = 0, ny = 0;
    mutable std::vector<std::vector<std::pair<double, int>>> cand; mutable std::vector<char> done;
    std::vector<std::pair<double, int>> all;
    const std::vector<std::pair<double, int>> &cands(V q, double slack) const {
        int ix = (int)std::floor((q.x - gb.x0) / cell), iy = (int)std::floor((q.y - gb.y0) / cell);
        if (ix < 0 || iy < 0 || ix >= nx || iy >= ny) return all;
        size_t k = (size_t)iy * nx + ix;
        if (!done[k]) {
            V c(gb.x0 + (ix + 0.5) * cell, gb.y0 + (iy + 0.5) * cell); double hd = cell * 0.70710678118654757 + 1e-9;
            std::vector<double> dd(els.size()); double mub = 1e300;
            for (size_t i = 0; i < els.size(); ++i) { V g; dd[i] = el_dist(els[i], c, g); mub = std::min(mub, (dd[i] + hd) * r[els[i].shape]); }
            for (size_t i = 0; i < els.size(); ++i) { double lb = (dd[i] - hd) * r[els[i].shape]; if (lb <= mub + slack + 1e-9) cand[k].push_back({lb, (int)i}); }
            std::sort(cand[k].begin(), cand[k].end());
            done[k] = 1;
        }
        return cand[k];
    }
    static double el_dist(const El &e, V q, V &g) {
        V foot;
        if (e.kind == 0) foot = e.a;
        else if (e.kind == 1) { V ab = e.b - e.a; double L2 = dot(ab, ab); double t = L2 > 0 ? dot(q - e.a, ab) / L2 : 0; t = t < 0 ? 0 : t > 1 ? 1 : t; foot = e.a + ab * t; }
        else {
            V d = q - e.q.c; double rr = norm(d);
            if (rr > 0 && e.q.has_dir(d)) foot = e.q.c + d * (e.q.r / rr);
            else foot = dist(q, e.q.a) <= dist(q, e.q.b) ? e.q.a : e.q.b;
        }
        V w = q - foot; double l = norm(w); g = l > 0 ? w * (1.0 / l) : V(1, 0); return l;
    }
};

// per shape: the distance at q, unscaled (shapes that cannot be within the blend: 1e300)
void FieldGrid::dists(V q, double *d, int *) const {
    for (size_t k = 0; k < sh.size(); ++k) d[k] = 1e300;
    double mn = 1e300;   // (scaled: the level's units)
    for (auto &[lb, i] : m->cands(q, K)) {
        if (lb > mn + K + 1e-9) break;
        const El &e = m->els[i]; double r = m->r[e.shape];
        if (lb >= d[e.shape] * r) continue;
        V g; double x = Impl::el_dist(e, q, g);
        if (x < d[e.shape]) d[e.shape] = x;
        if (x * r < mn) mn = x * r;
    }
}

namespace {
struct Eval { double phi; V g; int own; double d[16]; V gs[16]; };
}

// ============================================================================================ build

FieldGrid::FieldGrid(const FieldSpec &spec, const Box &board, double pitch_) : m(new Impl) {
    K = std::max(0.0, spec.blend); F = std::max(0.0, spec.least_radius); pitch = pitch_;
    box = board.grown(1.0);
    if (spec.shapes.size() > 16) throw std::runtime_error("a field has at most 16 shapes");
    double diag = dm::hypot(board.x1 - board.x0, board.y1 - board.y0) + 10;
    double base = 0; vlow = 1e300;
    for (auto &s : spec.shapes) {
        std::unique_ptr<FShape> f(new FShape); f->id = s.id;
        if (s.type == "hub") {
            f->kind = 0; f->hub = s.at; f->R0 = s.R0 > 0 ? s.R0 : 10; f->inner = s.inner >= 0 ? s.inner : 0.6;
            f->P = 2 * dm::PI * f->R0; f->periodic = true;
        } else if (s.type == "stroke") {
            ChartSpec cs; cs.type = "stroke"; cs.points = s.points; cs.tol = s.tol; cs.polyline = s.polyline; cs.radius = s.radius; cs.pieces = s.pieces;
            f->kind = 1; f->ch = make_chart(cs, board); f->round0 = s.round0; f->round1 = s.round1; f->inner = s.inner >= 0 ? s.inner : 0.3;
            f->E = diag; const Curve &C = f->cv();
            f->s_lo = f->round0 ? 0 : -f->E; f->s_hi = f->round1 ? C.S : C.S + f->E; f->Lp = f->s_hi - f->s_lo;
            f->Ce = f->round1 ? dm::PI * f->Rc : 2.0; f->Cs = f->round0 ? dm::PI * f->Rc : 2.0;
            f->P = 2 * f->Lp + f->Ce + f->Cs; f->periodic = f->round0 && f->round1;
        } else throw std::runtime_error("unknown shape type " + s.type);
        f->base = base; base += f->P + 10;
        f->s = s.strength > 0 ? s.strength : 1;
        sh.push_back(std::move(f));
    }
    if (sh.empty()) throw std::runtime_error("a field needs a shape");
    // strength: the strongest shape's level is its distance; a shape s times as strong climbs 1/s as fast (at most 20)
    double smax = 0; for (auto &f : sh) smax = std::max(smax, f->s);
    for (auto &f : sh) { f->s = std::max(f->s, smax / 20); f->r = f->s == smax ? 1.0 : smax / f->s; m->r.push_back(f->r); }
    for (auto &f : sh) vlow = std::min(vlow, f->innerL());
    vlow = std::max(vlow, 0.05);
    // elements
    for (size_t k = 0; k < sh.size(); ++k) {
        const FShape &f = *sh[k];
        if (f.kind == 0) { m->els.push_back({(int)k, 0, f.hub, f.hub, Prim()}); continue; }
        const Curve &C = f.cv();
        for (auto &q : C.pc) { if (q.arc) m->els.push_back({(int)k, 2, q.a, q.b, q}); else m->els.push_back({(int)k, 1, q.a, q.b, q}); }
        // a round end on a hub's centre (a stroke drawn from a hub) adds nothing: the hub's own circles are its cap
        // (two equal point elements would give every lane behind the hub twice, and cut it)
        auto on_hub = [&](V p) { for (auto &h : sh) if (h->kind == 0 && dist(h->hub, p) < 1e-6) return true; return false; };
        if (!f.round0) m->els.push_back({(int)k, 1, C.p0 - C.t0 * f.E, C.p0, Prim::line(C.p0 - C.t0 * f.E, C.p0)});
        else if (!on_hub(C.p0)) m->els.push_back({(int)k, 0, C.p0, C.p0, Prim()});
        if (!f.round1) m->els.push_back({(int)k, 1, C.p1, C.p1 + C.t1 * f.E, Prim::line(C.p1, C.p1 + C.t1 * f.E)});
        else if (!on_hub(C.p1)) m->els.push_back({(int)k, 0, C.p1, C.p1, Prim()});
    }
    for (size_t i = 0; i < m->els.size(); ++i) m->all.push_back({-1e300, (int)i});
    m->gb = board.grown(6.0); m->cell = 0.5;
    m->nx = (int)std::ceil((m->gb.x1 - m->gb.x0) / m->cell); m->ny = (int)std::ceil((m->gb.y1 - m->gb.y0) / m->cell);
    m->cand.assign((size_t)m->nx * m->ny, {}); m->done.assign((size_t)m->nx * m->ny, 0);
    // saddles: the closest pair of points between each two shapes; the level on the seam there
    auto closest = [&](int a, int b, V &pa, V &pb) {
        double best = 1e300;
        auto sample = [&](int k, std::vector<V> &pts) {
            const FShape &f = *sh[k];
            if (f.kind == 0) { pts.push_back(f.hub); return; }
            const Curve &C = f.cv(); double s0 = f.round0 ? 0 : -f.E, s1 = f.round1 ? C.S : C.S + f.E;
            int n = (int)std::ceil((s1 - s0) / 0.25);
            for (int i = 0; i <= n; ++i) { V p, t; C.frame(s0 + (s1 - s0) * i / n, p, t); pts.push_back(p); }
        };
        std::vector<V> A, B; sample(a, A); sample(b, B);
        for (V p : A) for (V q : B) { double d = dist2(p, q); if (d < best) { best = d; pa = p; pb = q; } }
        // refine: alternate nearest points
        for (int it = 0; it < 30; ++it) {
            V na = pa, nb = pb; double bd = 1e300;
            for (auto &e : m->els) if (e.shape == b) { V g; double d = Impl::el_dist(e, pa, g); if (d < bd) { bd = d; nb = pa - g * d; } }
            bd = 1e300;
            for (auto &e : m->els) if (e.shape == a) { V g; double d = Impl::el_dist(e, nb, g); if (d < bd) { bd = d; na = nb - g * d; } }
            if (dist(na, pa) < 1e-12 && dist(nb, pb) < 1e-12) break;
            pa = na; pb = nb;
        }
    };
    for (size_t a = 0; a < sh.size(); ++a) for (size_t b = a + 1; b < sh.size(); ++b) {
        V pa, pb; closest((int)a, (int)b, pa, pb);
        double ra = sh[a]->r, rb = sh[b]->r;
        if (ra == rb) { double half = dist(pa, pb) / 2; sad.push_back({(int)a, (int)b, (pa + pb) * 0.5, half * ra - K / 4}); continue; }
        // unequal strengths: the seam is where the scaled distances agree, nearer the weaker shape
        double f = rb / (ra + rb);
        sad.push_back({(int)a, (int)b, pa + (pb - pa) * f, dist(pa, pb) * f * ra - K / 4});
    }
}
FieldGrid::~FieldGrid() {}

double FieldGrid::rate(int k) const { return sh[k]->r; }
double FieldGrid::rate_at(V q) const {
    bool any = false; for (double r : m->r) if (r != 1) any = true;
    return any ? sh[owner(q)]->r : 1.0;
}
void FieldGrid::shape_range(int k, double &u0, double &u1) const { u0 = sh[k]->base; u1 = sh[k]->base + sh[k]->P; }

int FieldGrid::shape_of_u(double u, double &ul) const {
    for (size_t k = 0; k < sh.size(); ++k) {
        const FShape &f = *sh[k];
        double lo = f.base, hi = f.base + f.P + 10;
        if (u >= lo - (k == 0 ? 1e300 : 0) && u < hi) {
            ul = u - f.base;
            if (ul > f.P) { if (f.periodic) ul -= f.P; else return -1; }
            if (ul < 0) { if (f.periodic) ul += f.P; else return -1; }
            return (int)k;
        }
    }
    return -1;
}

// level and its gradient (smooth minimum over the shapes' scaled distances, nearest first)
static void eval_phi(const FieldGrid::Impl &M, int nsh, double K, V q, Eval &e) {
    for (int k = 0; k < nsh; ++k) e.d[k] = 1e300;
    double mn = 1e300;
    for (auto &[lb, i] : M.cands(q, K)) {
        if (lb > mn + K + 1e-9) break;
        const El &el = M.els[i]; double r = M.r[el.shape];
        if (lb >= e.d[el.shape]) continue;   // (a lower bound past this shape's nearest so far: it cannot be nearer)
        V g; double x = FieldGrid::Impl::el_dist(el, q, g) * r;   // (scaled by the shape's rate, as its gradient)
        if (x < e.d[el.shape]) { e.d[el.shape] = x; e.gs[el.shape] = g * r; }
        if (x < mn) mn = x;
    }
    int ord[16]; for (int k = 0; k < nsh; ++k) ord[k] = k;
    std::sort(ord, ord + nsh, [&](int a, int b) { return e.d[a] < e.d[b] || (e.d[a] == e.d[b] && a < b); });
    e.own = ord[0]; e.phi = e.d[ord[0]]; e.g = e.gs[ord[0]];
    for (int j = 1; j < nsh; ++j) {
        double dj = e.d[ord[j]]; if (dj >= e.phi + K) break;
        double wa, wb; double p = smin2(e.phi, dj, K, wa, wb);
        e.g = e.g * wa + e.gs[ord[j]] * wb; e.phi = p;
    }
}

double FieldGrid::level(V q) const { Eval e; eval_phi(*m, (int)sh.size(), K, q, e); return e.phi; }
int FieldGrid::owner(V q) const { Eval e; eval_phi(*m, (int)sh.size(), K, q, e); return e.own; }

void FieldGrid::fwd(V q, double &u, double &v) const {
    Eval e; eval_phi(*m, (int)sh.size(), K, q, e);
    double d, ul; sh[e.own]->near(q, d, ul);
    u = sh[e.own]->base + ul; v = e.phi;
    if (sh[e.own]->sided() && sh[e.own]->side(ul) < 0) { v = -v; u = sh[e.own]->base + sh[e.own]->mirror(ul); }   // one hop coordinate for the whole normal line
}

bool FieldGrid::hop_ray(double u, V &foot, V &dir, int &shape) const {
    double ul; shape = shape_of_u(u, ul); if (shape < 0) return false;
    return sh[shape]->ray(ul, foot, dir);
}

double FieldGrid::hop_end(double u) const {
    V Fo, n; int k; if (!hop_ray(u, Fo, n, k)) return 0;
    // the ray stays in its shape's cell while that shape is the nearest and its foot is still Fo
    auto in = [&](double t) { V x = Fo + n * t; double d[16]; dists(x, d); double dk = d[k];
        for (size_t j = 0; j < sh.size(); ++j) if ((int)j != k && d[j] * sh[j]->r < dk * sh[k]->r - 1e-9) return false;
        return dk >= t - 1e-7; };
    double lo = 0, hi = 0.25;
    while (hi < 200 && in(hi)) { lo = hi; hi *= 1.6; }
    if (hi >= 200) return 200;
    for (int it = 0; it < 50; ++it) { double mid = (lo + hi) / 2; if (in(mid)) lo = mid; else hi = mid; }
    return lo;
}

// ---- generators: element offsets at level w, oriented with the level rising on the left
namespace {
struct Gen { Prim q; int el; int shape; int side; };
// (ws: the offset distance per shape: a level over the shape's rate)
void gens_at(const std::vector<El> &els, const std::vector<double> &ws, std::vector<Gen> &out, const Box &bb) {
    out.clear();
    for (size_t i = 0; i < els.size(); ++i) {
        const El &e = els[i]; const double w = ws[e.shape];
        if (e.kind == 0) { out.push_back({Prim::arc_ang(e.a, w, 0, -dm::TWO_PI), (int)i, e.shape, 0}); continue; }
        if (e.kind == 1) {
            V d = unit(e.b - e.a), n = perp(d);
            out.push_back({Prim::line(e.a + n * w, e.b + n * w), (int)i, e.shape, 0});
            out.push_back({Prim::line(e.b - n * w, e.a - n * w), (int)i, e.shape, 1});
            continue;
        }
        const Prim &q = e.q;
        if (q.sw > 0) out.push_back({Prim::arc_ang(q.c, q.r + w, q.a0 + q.sw, -q.sw), (int)i, e.shape, 0});
        else out.push_back({Prim::arc_ang(q.c, q.r + w, q.a0, q.sw), (int)i, e.shape, 0});
        if (q.r - w > 1e-9) {
            if (q.sw > 0) out.push_back({Prim::arc_ang(q.c, q.r - w, q.a0, q.sw), (int)i, e.shape, 1});
            else out.push_back({Prim::arc_ang(q.c, q.r - w, q.a0 + q.sw, -q.sw), (int)i, e.shape, 1});
        }
    }
    // generators far off the board are dropped
    std::vector<Gen> keep;
    for (auto &g : out) if (pbox(g.q).meets(bb)) keep.push_back(g);
    out.swap(keep);
}
V gen_normal(const Prim &q, V x) { return perp(q.tangent(std::max(0.0, std::min(1.0, prim_param(q, x))))); }
}  // namespace

void LaneSet::index() {
    // each piece is walked in short steps; every cell the box of a step (grown by its sagitta) touches gets it
    idx.clear(); cell = 1.0;
    for (size_t ci = 0; ci < comps.size(); ++ci) for (size_t pi = 0; pi < comps[ci].p.size(); ++pi) {
        const Prim &q = comps[ci].p[pi]; double L = q.length();
        double step = q.arc ? std::min(0.5, std::max(0.05, q.r * 0.5)) : 0.5;
        int n = std::max(1, (int)std::ceil(L / step)); double sag = q.arc ? (L / n) * (L / n) / (8 * q.r) + 1e-6 : 1e-6;
        V prev = q.a; long long last = LLONG_MIN;
        for (int k = 1; k <= n; ++k) {
            V cur = q.at((double)k / n);
            long long x0 = (long long)std::floor((std::min(prev.x, cur.x) - sag) / cell), x1 = (long long)std::floor((std::max(prev.x, cur.x) + sag) / cell);
            long long y0 = (long long)std::floor((std::min(prev.y, cur.y) - sag) / cell), y1 = (long long)std::floor((std::max(prev.y, cur.y) + sag) / cell);
            for (long long y = y0; y <= y1; ++y) for (long long x = x0; x <= x1; ++x) {
                long long kk = (y + (1LL << 20)) * (1LL << 21) + (x + (1LL << 20));
                if (kk != last) { idx.push_back(std::make_tuple(kk, (int)ci, (int)pi)); last = kk; }
            }
            prev = cur;
        }
    }
    std::sort(idx.begin(), idx.end()); idx.erase(std::unique(idx.begin(), idx.end()), idx.end());
}

bool LaneSet::locate(V p, double tol, int &comp, double &s) const {
    double best = tol; bool got = false;
    near_cell(p, [&](int ci, int pi) {
        const Prim &q = comps[ci].p[pi];
        double d = d_pt_prim(p, q);
        if (d <= best) {
            double t = std::max(0.0, std::min(1.0, prim_param(q, p)));
            best = d; comp = ci; s = comps[ci].s0[pi] + t * q.length(); got = true;
        }
    });
    return got;
}

namespace {
// a traced level curve fitted with biarcs: samples and tangents in, G1 pieces out (each within tol of the curve)
template <class Phi>
void fit_biarcs(const std::vector<V> &P, const std::vector<V> &T, Phi phi_err, std::vector<Prim> &out) {
    size_t n = P.size(); size_t i = 0;
    while (i + 1 < n) {
        size_t best_j = i + 1; std::vector<Prim> best;
        if (!biarc(P[i], T[i], P[i + 1], T[i + 1], best)) best = {Prim::line(P[i], P[i + 1])};
        for (size_t j = i + 2; j < n && j <= i + 24; ++j) {
            std::vector<Prim> got;
            if (!biarc(P[i], T[i], P[j], T[j], got)) break;
            bool ok = true;
            for (size_t k = i + 1; k < j && ok; ++k) { double d = 1e300; for (auto &q : got) d = std::min(d, d_pt_prim(P[k], q)); if (d > FIT_TOL) ok = false; }
            for (auto &q : got) if (ok && phi_err(q.at(0.5)) > FIT_TOL) ok = false;
            if (!ok) break;
            best = got; best_j = j;
        }
        for (auto &q : best) {   // an arc flatter than 0.1 um over its chord is a line
            if (q.arc) { double ch = dist(q.a, q.b); if (ch * ch / (8 * q.r) < 1e-4) { out.push_back(Prim::line(q.a, q.b)); continue; } }
            out.push_back(q);
        }
        i = best_j;
    }
    for (size_t k = 1; k < out.size(); ++k) out[k].a = out[k - 1].b;
}
}  // namespace

LaneSet *FieldGrid::build(double v) const {
    double t0 = nowsec();
    std::unique_ptr<LaneSet> L(new LaneSet); L->v = v;
    LaneSet *raw = L.get();
    if (!(v >= vlow)) { L->index(); cache[v] = std::move(L); build_t += nowsec() - t0; return raw; }
    const auto &els = m->els; int nsh = (int)sh.size();
    std::vector<Gen> G, GK, GF;
    Box bb = box.grown(F + K + 1);
    std::vector<double> ws(nsh);
    auto R = [&](int k) { return sh[k]->r; };
    for (int k = 0; k < nsh; ++k) ws[k] = v / R(k);
    gens_at(els, ws, G, bb);
    if (K > 0) { for (int k = 0; k < nsh; ++k) ws[k] = (v + K) / R(k); gens_at(els, ws, GK, bb); }
    if (F > 0 && K == 0) { for (int k = 0; k < nsh; ++k) ws[k] = v / R(k) + F; gens_at(els, ws, GF, bb); }
    const std::vector<Gen> &GX = K > 0 ? GK : G;   // other shapes' generators: at v + blend
    size_t ng = G.size();
    std::vector<std::vector<V>> splits(ng);
    std::vector<Box> gbx(ng); for (size_t i = 0; i < ng; ++i) gbx[i] = pbox(G[i].q);
    std::vector<Box> xbx(GX.size()); for (size_t i = 0; i < GX.size(); ++i) xbx[i] = pbox(GX[i].q);
    std::vector<V> tmp;
    Eval ev;
    auto dmin = [&](V q) { double d[16]; dists(q, d); double x = 1e300; for (int k = 0; k < nsh; ++k) x = std::min(x, d[k]); return x; };
    // (1) same-shape generators at v (folds); at blend 0 every other generator (seams)
    for (size_t i = 0; i < ng; ++i) for (size_t j = i + 1; j < ng; ++j) {
        if (G[i].el == G[j].el) continue;
        if (K > 0 && G[i].shape != G[j].shape) continue;
        if (!gbx[i].meets(gbx[j])) continue;
        tmp.clear(); intersect(G[i].q, G[j].q, tmp);
        for (V x : tmp) { splits[i].push_back(x); splits[j].push_back(x); }
    }
    // (2) blend zones: other shapes' generators at v + blend; their crossings are where a traced piece starts or ends
    struct BX { V x; int gi; int shapeB; };
    std::vector<BX> bxs;
    if (K > 0) for (size_t i = 0; i < ng; ++i) for (size_t j = 0; j < GX.size(); ++j) {
        if (GX[j].shape == G[i].shape || !gbx[i].meets(xbx[j])) continue;
        tmp.clear(); intersect(G[i].q, GX[j].q, tmp);
        for (V x : tmp) { splits[i].push_back(x); bxs.push_back({x, (int)i, GX[j].shape}); }
    }
    // (3) corners at v + f: one fillet arc each; its feet split the generators
    struct Fil { V c, f1, f2; int s1, s2; };
    std::vector<Fil> fils;
    if (F > 0 && K == 0) {   // (at blend the corner pass below rounds folds: the same circles)
        std::vector<Box> fbx(GF.size()); for (size_t i = 0; i < GF.size(); ++i) fbx[i] = pbox(GF[i].q);
        // GF[i] and G[i] are the same element and side when both exist; map by (el, side)
        std::map<std::pair<int, int>, int> gi_of; for (size_t i = 0; i < ng; ++i) gi_of[{G[i].el, G[i].side}] = (int)i;
        std::set<std::pair<long long, long long>> seen;
        for (size_t i = 0; i < GF.size(); ++i) for (size_t j = i + 1; j < GF.size(); ++j) {
            if (GF[i].el == GF[j].el) continue;
            if (K > 0 && GF[i].shape != GF[j].shape) continue;
            if (!fbx[i].meets(fbx[j])) continue;
            tmp.clear(); intersect(GF[i].q, GF[j].q, tmp);
            for (V c : tmp) {
                V g1 = gen_normal(GF[i].q, c), g2 = gen_normal(GF[j].q, c);
                if (std::fabs(cross(g1, g2)) < 1e-3 && dot(g1, g2) > 0) continue;   // tangent (a G1 joint): no corner
                // a corner of the region within v + f: nothing nearer
                double d[16]; dists(c, d);
                bool near = false; for (int k = 0; k < nsh; ++k) if ((K == 0 || k == GF[i].shape) && d[k] < v / R(k) + F - 1e-6) near = true;   // (at blend, a fold's own; its feet are checked against the blend zone below)
                if (near) continue;
                auto key = std::make_pair((long long)std::llround(c.x * 1e6), (long long)std::llround(c.y * 1e6));
                if (seen.count(key)) continue;
                V f1 = c - g1 * F, f2 = c - g2 * F;
                double d1[16], d2[16]; dists(f1, d1); dists(f2, d2);
                bool ok = true;
                for (int k = 0; k < nsh && ok; ++k) {
                    double need = (K > 0 && k != GF[i].shape) ? v + K : v;
                    if (d1[k] * R(k) < need - 1e-6 || d2[k] * R(k) < need - 1e-6) ok = false;
                }
                if (!ok || v < sh[GF[i].shape]->innerL() || v < sh[GF[j].shape]->innerL()) continue;
                seen.insert(key);
                auto a = gi_of.find({GF[i].el, GF[i].side}), b = gi_of.find({GF[j].el, GF[j].side});
                if (a != gi_of.end()) splits[a->second].push_back(f1);
                if (b != gi_of.end()) splits[b->second].push_back(f2);
                fils.push_back({c, f1, f2, GF[i].shape, GF[j].shape});
            }
        }
    }
    // (4) the board's box
    Prim sides[4] = {Prim::line(V(box.x0, box.y0), V(box.x1, box.y0)), Prim::line(V(box.x1, box.y0), V(box.x1, box.y1)),
                     Prim::line(V(box.x1, box.y1), V(box.x0, box.y1)), Prim::line(V(box.x0, box.y1), V(box.x0, box.y0))};
    for (size_t i = 0; i < ng; ++i) for (auto &sd : sides) { tmp.clear(); intersect(G[i].q, sd, tmp); for (V x : tmp) splits[i].push_back(x); }
    auto in_box = [&](V p) { return p.x >= box.x0 && p.x <= box.x1 && p.y >= box.y0 && p.y <= box.y1; };
    // keep test for a point of generator i (level rising along g)
    auto keep_pt = [&](int gi, V p, V g) {
        int A = G[gi].shape;
        if (v < sh[A]->innerL() || !in_box(p)) return false;
        double d[16]; dists(p, d);
        if (d[A] * R(A) < v - EPS) return false;
        for (int k = 0; k < nsh; ++k) if (k != A && d[k] * R(k) < v + K - EPS) return false;
        if (F > 0 && K == 0) {
            V c = p + g * F; double dc[16]; dists(c, dc);
            if (dc[A] < v / R(A) + F - EPS) return false;
            if (K == 0) for (int k = 0; k < nsh; ++k) if (dc[k] < v / R(k) + F - EPS) return false;
        }
        return true;
    };
    // pieces
    struct Piece { Prim q; int own; };
    std::vector<Piece> pcs;
    for (size_t i = 0; i < ng; ++i) {
        const Prim &q = G[i].q; bool fc = full_circle(q);
        std::vector<std::pair<double, V>> ts;
        for (V x : splits[i]) { double t = prim_param(q, x); if (fc) t = dm::pymod(t, 1.0); if (t > -1e-9 && t < 1 + 1e-9) ts.push_back({std::max(0.0, std::min(1.0, t)), x}); }
        std::sort(ts.begin(), ts.end(), [](const std::pair<double, V> &a, const std::pair<double, V> &b) { return a.first < b.first; });
        std::vector<std::pair<double, V>> cuts;
        if (fc) {
            for (auto &t : ts) if (cuts.empty() || t.first - cuts.back().first > 1e-12) cuts.push_back(t);
            if (cuts.size() > 1 && 1.0 - cuts.back().first + cuts.front().first < 1e-12) cuts.pop_back();
            if (cuts.empty()) {
                V mid = prim_at(q, 0.5); if (keep_pt((int)i, mid, gen_normal(q, mid))) pcs.push_back({q, G[i].shape});
                continue;
            }
            for (size_t k = 0; k < cuts.size(); ++k) {
                double a = cuts[k].first, b = k + 1 < cuts.size() ? cuts[k + 1].first : cuts[0].first + 1.0;
                if (b - a < 1e-12) continue;
                V mid = prim_at(q, (a + b) / 2);
                if (!keep_pt((int)i, mid, gen_normal(q, mid))) continue;
                Prim s = Prim::arc_ang(q.c, q.r, q.a0 + q.sw * a, q.sw * (b - a)); s.a = cuts[k].second; s.b = k + 1 < cuts.size() ? cuts[k + 1].second : cuts[0].second;
                pcs.push_back({s, G[i].shape});
            }
            continue;
        }
        cuts.push_back({0.0, q.a});
        for (auto &t : ts) if (t.first > cuts.back().first + 1e-12 && t.first < 1 - 1e-12) cuts.push_back(t);
        cuts.push_back({1.0, q.b});
        for (size_t k = 0; k + 1 < cuts.size(); ++k) {
            double a = cuts[k].first, b = cuts[k + 1].first;
            if ((b - a) * q.length() < 1e-9) continue;
            V mid = prim_at(q, (a + b) / 2);
            if (!keep_pt((int)i, mid, gen_normal(q, mid))) continue;
            pcs.push_back({prim_sub(q, a, b, cuts[k].second, cuts[k + 1].second), G[i].shape});
        }
    }
    // fillet arcs: round c from one foot to the other, counterclockwise (the level rises toward c), the short way
    for (auto &f : fils) {
        double a1 = dm::atan2(f.f1.y - f.c.y, f.f1.x - f.c.x), a2 = dm::atan2(f.f2.y - f.c.y, f.f2.x - f.c.x);
        double ccw = dm::pymod(a2 - a1, dm::TWO_PI);
        Prim arc = ccw < dm::PI ? Prim::arc_cse(f.c, f.f1, f.f2, true) : Prim::arc_cse(f.c, f.f2, f.f1, true);
        if (arc.length() < 1e-9 || !in_box(arc.at(0.5))) continue;
        pcs.push_back({arc, f.s1}); L->fillets += 1;
    }
    // traced blend pieces: from where a generator enters a blend zone to where the other shape's generator leaves it
    if (K > 0) {
        std::vector<BX> entries, exits;
        for (auto &b : bxs) {
            int A = G[b.gi].shape; double d[16]; dists(b.x, d);
            // (in a blend zone the level is below either shape's distance: the inner zones are of the distances,
            // "lanes nearer a shape than this are not used", not of the level)
            double dBx = d[b.shapeB];
            if (d[A] * R(A) < v - 1e-6 || d[A] < sh[A]->inner - 1e-6 || dBx < sh[b.shapeB]->inner - 1e-6 || !in_box(b.x)) continue;
            bool ok = true; for (int k = 0; k < nsh; ++k) if (k != A && d[k] * R(k) < v + K - 1e-6) ok = false;
            if (!ok) continue;
            V t = G[b.gi].q.tangent(std::max(0.0, std::min(1.0, prim_param(G[b.gi].q, b.x))));
            V gB; double dB = 1e300; for (auto &ci : m->cands(b.x, K)) if (int i = ci.second; els[i].shape == b.shapeB) { V g; double x = Impl::el_dist(els[i], b.x, g); if (x < dB) { dB = x; gB = g; } }
            (dot(gB, t) < 0 ? entries : exits).push_back(b);
        }
        auto phi_at = [&](V q, V &g) { eval_phi(*m, nsh, K, q, ev); g = ev.g; return ev.phi; };
        auto in_blend = [&](V q) { eval_phi(*m, nsh, K, q, ev); double a = 1e300, b = 1e300; for (int k = 0; k < nsh; ++k) { double x = ev.d[k]; if (x < a) { b = a; a = x; } else if (x < b) b = x; } return b - a < K; };
        std::vector<char> used(exits.size(), 0);
        // seeds: where a generator enters a blend zone, and where a blend zone's level curve comes in over the box
        struct Seed { V x, t; int shape; };
        std::vector<Seed> seeds;
        for (auto &en : entries) seeds.push_back({en.x, G[en.gi].q.tangent(std::max(0.0, std::min(1.0, prim_param(G[en.gi].q, en.x)))), en.shapeB});
        // (the box's edge is sampled once per field: the level there, and whether it is in a blend zone)
        if (edge_s.empty()) {
            for (auto &sd : sides) {
                double Ls = sd.length(); int ns = std::max(2, (int)std::ceil(Ls / 0.4));
                V dir = (sd.b - sd.a) * (1.0 / Ls), g;
                for (int i = 0; i <= ns; ++i) { V x = sd.a + dir * (Ls * i / ns); EdgeS e; e.x = x; e.phi = phi_at(x, g); e.blend = in_blend(x); e.dir = dir; e.first = i == 0; edge_s.push_back(e); }
            }
        }
        for (size_t i = 1; i < edge_s.size(); ++i) {
            const EdgeS &A = edge_s[i - 1], &B = edge_s[i];
            if (B.first || (!A.blend && !B.blend) || ((A.phi - v < 0) == (B.phi - v < 0))) continue;
            V dir = B.dir, inward = perp(dir), g; double Ls = dist(A.x, B.x), lo = 0, hi = Ls, flo = A.phi - v;
            for (int it = 0; it < 48; ++it) { double mid = (lo + hi) / 2; double fm = phi_at(A.x + dir * mid, g) - v; if ((fm < 0) == (flo < 0)) { lo = mid; flo = fm; } else hi = mid; }
            V x = A.x + dir * ((lo + hi) / 2);
            if (in_blend(x)) {
                phi_at(x, g); double gl = norm(g);
                if (gl > 0.25) { V t(g.y / gl, -g.x / gl); if (dot(t, inward) > 0) seeds.push_back({x, t, ev.own}); }
            }
        }
        for (auto &en : seeds) {
            std::vector<V> P, T; V x = en.x, g; phi_at(x, g);
            V t = en.t;
            P.push_back(x); T.push_back(t);
            std::vector<std::pair<std::vector<V>, std::vector<V>>> runs;   // split at folds (sharp corners of the level set)
            double h = 0.1; int steps = 0; int hit = -1; bool dead = false;
            while (steps++ < 20000) {
                V y = x + t * h; double ph = 0;
                for (int it = 0; it < 6; ++it) { ph = phi_at(y, g); double gg = dot(g, g); if (gg < 1e-12) break; y = y - g * ((ph - v) / gg); if (std::fabs(ph - v) < 1e-12) break; }
                ph = phi_at(y, g); double gl = norm(g);
                if (gl < 0.25) { dead = true; L->cut_at.push_back(y); break; }   // a saddle: the lane is cut here
                V t2(g.y / gl, -g.x / gl);
                double turn = std::fabs(dm::atan2(cross(t, t2), dot(t, t2)));
                if ((turn > 0.12 || dist(y, x) > 1.5 * h) && h > 0.004) { h /= 2; continue; }
                if (turn > 0.12) {   // a fold: the corner where the tangent lines meet ends this run; the next starts there
                    double den = cross(t, t2);
                    if (std::fabs(den) > 1e-9) {
                        double a = cross(y - x, t2) / den; V X = x + t * a;
                        if (a > -0.01 && a < 0.05 && dist(X, y) < 0.05) {
                            P.push_back(X); T.push_back(t); runs.push_back({P, T});
                            P.assign(1, X); T.assign(1, t2); P.push_back(y); T.push_back(t2); x = y; t = t2; h = 0.05; continue;
                        }
                    }
                    runs.push_back({P, T});   // no clean corner: split at x anyway (the arc pass joins them)
                    P.assign(1, x); T.assign(1, t2); P.push_back(y); T.push_back(t2); x = y; t = t2; h = 0.05; continue;
                }
                if (!in_box(y)) { dead = true; break; }
                if (!in_blend(y)) {
                    // left the zone between x and y: snap to the nearest exit there
                    double bd = 1e300; int bi = -1;
                    for (size_t k = 0; k < exits.size(); ++k) { double d = dist(exits[k].x, y) + dist(exits[k].x, x); if (d < bd && d < dist(x, y) * 1.5 + 0.05) { bd = d; bi = (int)k; } }
                    if (bi < 0) { dead = true; break; }
                    hit = bi; break;
                }
                P.push_back(y); T.push_back(t2); x = y; t = t2;
                if (turn < 0.04) h = std::min(h * 1.5, 0.6);
            }
            if (hit < 0 && !dead) continue;
            if (hit >= 0) {
                const BX &ex = exits[hit]; used[hit] = 1;
                V te = G[ex.gi].q.tangent(std::max(0.0, std::min(1.0, prim_param(G[ex.gi].q, ex.x))));
                if (P.size() > 1 && dist(P.back(), ex.x) < 0.02) { P.pop_back(); T.pop_back(); }
                if (P.empty() || dist(P.back(), ex.x) < 1e-9) { if (P.empty()) continue; }
                P.push_back(ex.x); T.push_back(te);
            } else if (!L->cut_at.empty() && dist(L->cut_at.back(), P.back()) < 1.0) L->cuts += 1;
            if (P.size() >= 2) runs.push_back({P, T});
            for (auto &[RP, RT] : runs) {
                if (RP.size() < 2) continue;
                std::vector<Prim> fit;
                fit_biarcs(RP, RT, [&](V q) { V gg; double ph = phi_at(q, gg); double gl = norm(gg); return gl > 1e-9 ? std::fabs(ph - v) / gl : 1e300; }, fit);
                if (fit.empty()) continue;
                fit.front().a = RP.front(); fit.back().b = RP.back();
                for (auto &q : fit) pcs.push_back({q, en.shape});
            }
            L->traced += 1;
        }
    }
    // a saddle's lane: where a lane's own pieces pass within a pitch of each other across it, it is cut there
    for (auto &s : sad) {
        if (std::fabs(v - s.level) > 3 * pitch + F + K) continue;
        V pa = s.at; double reach = 3 * pitch + 2 * F + K;
        // the axis through the saddle (between the shapes) and the seam through it
        double d[16]; dists(pa, d);
        V gA, gB; double dA = 1e300, dB = 1e300;
        for (auto &e : els) { V g; double x = Impl::el_dist(e, pa, g); if (e.shape == s.a && x < dA) { dA = x; gA = g; } if (e.shape == s.b && x < dB) { dB = x; gB = g; } }
        V ax = unit(gA - gB); if (norm(gA - gB) < 1e-9) ax = gA;
        double worst = -1;
        for (int line = 0; line < 2; ++line) {
            V dir = line == 0 ? ax : perp(ax);
            Prim seg = Prim::line(pa - dir * reach, pa + dir * reach);
            std::vector<double> ts;
            for (auto &pc : pcs) { tmp.clear(); intersect(pc.q, seg, tmp); for (V x : tmp) ts.push_back(dot(x - pa, dir)); }
            std::sort(ts.begin(), ts.end());
            for (size_t k = 0; k + 1 < ts.size(); ++k)
                if (ts[k + 1] - ts[k] < pitch - 1e-9 && ts[k + 1] - ts[k] > 1e-6) worst = std::max(worst, std::max(std::fabs(ts[k]), std::fabs(ts[k + 1])));
        }
        if (worst < 0) continue;
        double rc = worst + pitch / 2;
        Prim circ = Prim::arc_ang(pa, rc, 0, -dm::TWO_PI);
        std::vector<Piece> out;
        for (auto &pc : pcs) {
            tmp.clear(); intersect(pc.q, circ, tmp);
            std::vector<std::pair<double, V>> ts; for (V x : tmp) ts.push_back({std::max(0.0, std::min(1.0, prim_param(pc.q, x))), x});
            std::sort(ts.begin(), ts.end(), [](const std::pair<double, V> &a, const std::pair<double, V> &b) { return a.first < b.first; });
            std::vector<std::pair<double, V>> cuts = {{0.0, pc.q.a}};
            for (auto &t : ts) if (t.first > cuts.back().first + 1e-12 && t.first < 1 - 1e-12) cuts.push_back(t);
            cuts.push_back({1.0, pc.q.b});
            for (size_t k = 0; k + 1 < cuts.size(); ++k) {
                double a = cuts[k].first, b = cuts[k + 1].first;
                V mid = prim_at(pc.q, (a + b) / 2);
                if (dist(mid, pa) < rc) continue;
                if (a == 0 && b == 1) out.push_back(pc); else out.push_back({prim_sub(pc.q, a, b, cuts[k].second, cuts[k + 1].second), pc.own});
            }
        }
        pcs.swap(out); L->cuts += 1; L->cut_at.push_back(pa);
    }
    // chain the pieces by their ends (any piece a degenerate construction left unfinite is dropped)
    pcs.erase(std::remove_if(pcs.begin(), pcs.end(), [](const auto &pc) { const Prim &q = pc.q; return !(std::isfinite(q.a.x) && std::isfinite(q.a.y) && std::isfinite(q.b.x) && std::isfinite(q.b.y) && (!q.arc || (std::isfinite(q.r) && std::isfinite(q.sw) && std::isfinite(q.c.x)))); }), pcs.end());
    size_t np = pcs.size();
    std::map<std::pair<double, double>, std::vector<int>> starts;
    for (size_t i = 0; i < np; ++i) starts[{pcs[i].q.a.x, pcs[i].q.a.y}].push_back((int)i);
    std::vector<int> nxt(np, -1), prv(np, -1);
    for (size_t i = 0; i < np; ++i) {
        V e = pcs[i].q.b; int got = -1;
        auto it = starts.find({e.x, e.y});
        if (it != starts.end()) for (int j : it->second) if (prv[j] < 0) { got = j; break; }
        if (got < 0) {   // nearest start within a micron
            double bd = 1e-5;
            for (size_t j = 0; j < np; ++j) if (prv[j] < 0) { double d = dist(pcs[j].q.a, e); if (d < bd) { bd = d; got = (int)j; } }
        }
        if (got >= 0) { nxt[i] = got; prv[got] = (int)i; }
    }
    std::vector<char> seen(np, 0);
    auto walk = [&](int s0, bool closed) {
        LaneSet::Comp c; c.closed = closed; int i = s0;
        while (i >= 0 && !seen[i]) {
            seen[i] = 1; Prim q = pcs[i].q; if (!c.p.empty()) q.a = c.p.back().b;
            c.s0.push_back(c.L); c.L += q.length(); c.p.push_back(q); c.own.push_back(pcs[i].own); i = nxt[i];
        }
        if (closed && !c.p.empty()) c.p.back().b = c.p.front().a;
        if (c.L > 1e-6) L->comps.push_back(std::move(c));
    };
    for (size_t i = 0; i < np; ++i) if (prv[i] < 0 && !seen[i]) walk((int)i, false);
    for (size_t i = 0; i < np; ++i) if (!seen[i]) walk((int)i, true);
    // any corner left (a fold inside a blend zone) turns on one arc of the least radius, as the closing does elsewhere
    if (F > 0) for (auto &c : L->comps) {
        size_t n = c.p.size(); if (n < 2) continue;
        std::vector<Prim> P = c.p;
        auto off = [&](const Prim &q) { if (!q.arc) { V d = unit(q.b - q.a), nn = perp(d) * F; return Prim::line(q.a + nn - d * 50.0, q.b + nn + d * 50.0); }
            double r = q.sw > 0 ? q.r - F : q.r + F; return Prim::arc_ang(q.c, std::max(r, 1e-9), 0, dm::TWO_PI); };
        for (size_t i = 0; i + 1 < P.size(); ++i) {
            V ta = P[i].tangent(1), tb = P[i + 1].tangent(0); double turn = dm::atan2(cross(ta, tb), dot(ta, tb));
            if (turn < 2e-3) continue;
            // the arc's feet may lie a few short pieces back or on: try the pieces within reach
            bool done = false; V corner = P[i].b;
            for (size_t ia = i + 1; ia-- > 0 && !done && i - ia < 12;) {
                if (ia < i && dist(P[ia].b, corner) > 4 * F) break;
                for (size_t ib = i + 1; ib < P.size() && !done && ib - i < 13; ++ib) {
                    if (ib > i + 1 && dist(P[ib].a, corner) > 4 * F) break;
                    const Prim &A = P[ia], &B = P[ib];
                    if ((A.arc && A.sw > 0 && A.r <= F) || (B.arc && B.sw > 0 && B.r <= F)) continue;
                    std::vector<V> xs; intersect(off(A), off(B), xs);
                    double bd = 1e300; V C;
                    for (V x : xs) if (dist(x, corner) < bd) { bd = dist(x, corner); C = x; }
                    if (bd > 4 * F) continue;
                    auto foot = [&](const Prim &q) { if (!q.arc) { V ab = q.b - q.a; double t = dot(C - q.a, ab) / dot(ab, ab); return std::make_pair(t, q.a + ab * t); }
                        V f = q.c + unit(C - q.c) * q.r; return std::make_pair(prim_param(q, f), f); };
                    auto fa = foot(A), fb = foot(B);
                    if (fa.first < -1e-9 || fa.first > 1 + 1e-9 || fb.first < -1e-9 || fb.first > 1 + 1e-9) continue;
                    if (dist(fa.second, C) < F - 1e-6 || dist(fb.second, C) < F - 1e-6) continue;
                    Prim fil = Prim::arc_cse(C, fa.second, fb.second, true);
                    if (fil.length() < 1e-9) continue;
                    Prim na = prim_sub(A, 0, std::min(1.0, std::max(0.0, fa.first)), A.a, fa.second), nb = prim_sub(B, std::min(1.0, std::max(0.0, fb.first)), 1, fb.second, B.b);
                    auto fin = [](const Prim &q) { return std::isfinite(q.a.x) && std::isfinite(q.a.y) && std::isfinite(q.b.x) && std::isfinite(q.b.y) && std::isfinite(q.r) && std::isfinite(q.sw) && std::isfinite(q.c.x) && std::isfinite(q.c.y); };
                    if (!fin(na) || !fin(nb) || !fin(fil)) continue;
                    std::vector<Prim> rep = {na, fil, nb};
                    P.erase(P.begin() + ia, P.begin() + ib + 1); P.insert(P.begin() + ia, rep.begin(), rep.end());
                    i = ia + 1; done = true; L->fillets += 1;
                }
            }
        }
        c.p.clear(); c.s0.clear(); c.L = 0;
        for (auto &q : P) { if (q.length() < 1e-9 && !c.p.empty()) continue; c.s0.push_back(c.L); c.L += q.length(); c.p.push_back(q); }
        c.own.resize(c.p.size(), c.own.empty() ? 0 : c.own.back());
    }
    L->index();
    // the cache is bounded (a lane is a pure function of its level: a dropped one is rebuilt the same)
    size_t mem = 0; for (auto &c : L->comps) mem += c.p.size() * sizeof(Prim) + c.s0.size() * 16; mem += L->idx.size() * 16;
    cache_bytes += mem;
    if (cache_bytes > (size_t)300 << 20) { cache.clear(); cache_bytes = mem; }
    if (hits.size() > 2000000) hits.clear();
    cache[v] = std::move(L);
    build_t += nowsec() - t0;
    return raw;
}

const LaneSet &FieldGrid::lanes(double v) const {
    auto it = cache.find(v);
    if (it != cache.end()) return *it->second;
    return *build(v);
}

// ---- the planner's calls

// hop u meets lane v: most hops meet it on an exact offset, at distance v from their foot, and that is decided
// from distances alone (no lane needed); the rest (a fillet arc, a traced piece, near a saddle's cut) by crossing
// the built lane.  Lane coordinates are found only when asked for (col).
// a signed level picks the side of a sided stroke: the hop is moved to that side's half of its normal line
bool FieldGrid::resolve(double &u, double &v) const {
    if (v >= 0 && sh.size() == 1 && !sh[0]->sided()) return true;
    double ul; int k = shape_of_u(u, ul); if (k < 0) return false;
    const FShape &f = *sh[k];
    if (!f.sided()) { if (v < 0) return false; return true; }
    int want = v < 0 ? -1 : 1;
    if (f.side(ul) != want) u = f.base + f.mirror(ul);
    v = std::fabs(v); return true;
}

bool FieldGrid::inv(double u, double v, V &p) const {
    if (!resolve(u, v)) return false;
    V Fo, n; int k;
    if (!(v >= vlow) || !hop_ray(u, Fo, n, k)) return false;
    // tv: how far along the hop level v lies where its shape alone rules (the level over the shape's rate)
    const double rk = sh[k]->r, tv = v / rk;
    if ((v + K / 4) / rk + 2 * F < sh[k]->inner) return false;
    // (with no blend the level is the distance: a level inside the inner zone has no lane past it, and the slow way
    // below would build the lane to find so; it cost a field's drag step a third more)
    if (K <= 0 && tv < sh[k]->inner) return false;
    V P0 = Fo + n * tv;
    bool below_inner = tv < sh[k]->inner;   // (a blend zone's lane at this level may still lie past the inner zone)
    bool near_saddle = false;   // a lane there may be cut: within its circle the lane decides
    for (auto &s : sad) if (std::fabs(v - s.level) <= 3 * pitch + F + K && dist(P0, s.at) < 3 * pitch + 2 * F + K + pitch) near_saddle = true;
    // how far hop u runs clear: of its own shape's folds (a) and of the other shapes' seams or blend zones (b);
    // both limits are monotone along the ray, so one search per hop answers every level
    auto reach_of = [&]() -> const Reach & {
        auto it = reach.find(u);
        if (it == reach.end()) {
            int nsh = (int)sh.size();
            auto own_ok = [&](double t) { double d[16]; dists(Fo + n * t, d); return d[k] >= t - EPS; };
            auto oth_ok = [&](double t) { double d[16]; dists(Fo + n * t, d); for (int j = 0; j < nsh; ++j) if (j != k && d[j] * sh[j]->r < t * rk + K - EPS) return false; return true; };
            auto limit = [&](auto ok) {
                double lo = 0, hi = 0.5;
                while (hi < 400 && ok(hi)) { lo = hi; hi *= 2; }
                if (hi >= 400) return 1e300;
                for (int i = 0; i < 26; ++i) { double mid = (lo + hi) / 2; if (ok(mid)) lo = mid; else hi = mid; }
                return lo;
            };
            Reach r; r.a = limit(own_ok); r.b = nsh > 1 ? limit(oth_ok) : 1e300;
            it = reach.emplace(u, r).first;
        }
        return it->second;
    };
    // past its own fold the hop is not in its shape's cell any more: no crossing there (the slow way below would
    // build the whole lane to find none)
    if (tv > reach_of().a + 1e-3) return false;
    if (!near_saddle && !below_inner && P0.x >= box.x0 && P0.x <= box.x1 && P0.y >= box.y0 && P0.y <= box.y1) {
        const Reach &r = reach_of(); double m = 1e-5;   // (the searches' resolution, kept on the safe side)
        bool ok = tv <= r.a - m && tv <= r.b - m;
        if (ok && F > 0) ok = tv + F <= r.a - m && (K > 0 || tv + F <= r.b - m);
        if (ok) { p = P0; return true; }
    }
    // the slow way is kept
    HitKey key{v, u};
    auto h = hits.find(key);
    if (h != hits.end()) { p = h->second.p; return h->second.ok; }
    Hit &H = hits[key];
    // otherwise the first crossing of the ray with the built lane that is still in the shape's cell
    const LaneSet &L = lanes(v);
    if (L.comps.empty()) return false;
    if (!below_inner) { int ci; double s0; if (L.locate(P0, EPS * 10, ci, s0)) { H.ok = true; H.p = P0; H.col = ci * COLK + s0; H.has_col = true; p = P0; return true; } }
    double tlo = std::max(0.0, tv - 1e-6), thi = (v + K / 4) / rk + 2 * F + 1e-6;
    Prim ray = Prim::line(Fo + n * tlo, Fo + n * thi);
    double best = 1e300; V bp; int bci = -1; double bs = 0;
    std::vector<V> tmp;
    {
        std::set<std::pair<int, int>> tried; double len = thi - tlo; int ns = std::max(1, (int)std::ceil(len / (L.cell * 0.5)));
        for (int kk = 0; kk <= ns; ++kk) L.near_cell(Fo + n * (tlo + len * kk / ns), [&](int c2, int p2) {
            if (!tried.insert({c2, p2}).second) return;
            const Prim &q = L.comps[c2].p[p2]; tmp.clear(); intersect(ray, q, tmp);
            for (V X : tmp) {
                double t = dot(X - Fo, n); if (t >= best) continue;
                double d[16]; dists(X, d); double dk = d[k]; bool in = dk >= dist(X, Fo) - 1e-7;
                for (size_t j = 0; j < sh.size() && in; ++j) if ((int)j != k && d[j] * sh[j]->r < dk * rk - 1e-9) in = false;
                if (!in) continue;
                best = t; bp = X; bci = c2; bs = L.comps[c2].s0[p2] + std::max(0.0, std::min(1.0, prim_param(q, X))) * q.length();
            }
        });
    }
    if (bci < 0) return false;
    if (best < sh[k]->inner - 1e-6) { H.ok = false; return false; }   // nearer the shape than its inner zone
    H.ok = true; H.p = bp; H.col = bci * COLK + bs; H.has_col = true; p = bp; return true;
}

double FieldGrid::col(double u, double v) const {
    double nan = std::numeric_limits<double>::quiet_NaN();
    // (inv resolves the side itself: resolving here first and passing |v| on made inv resolve again, onto the
    // + side, so a lane on a sided stroke's - side was looked up on its mirror image across the stroke)
    V p; if (!inv(u, v, p)) return nan;
    if (!resolve(u, v)) return nan;
    Hit &H = hits[HitKey{v, u}];
    if (!H.has_col) { H.ok = true; H.p = p;
        const LaneSet &L = lanes(v); int ci; double s0;
        H.has_col = true; H.col = L.locate(p, EPS * 10, ci, s0) ? ci * COLK + s0 : nan;
    }
    return H.col;
}

namespace {
// the piece of a component between arclengths s0 < s1 (no wrap)
void extract(const LaneSet::Comp &c, double s0, double s1, Path &out) {
    for (size_t i = 0; i < c.p.size(); ++i) {
        double a = c.s0[i], L = c.p[i].length(), b = a + L;
        if (b <= s0 || a >= s1 || L <= 0) continue;
        double t0 = std::max(0.0, (s0 - a) / L), t1 = std::min(1.0, (s1 - a) / L);
        const Prim &q = c.p[i];
        if (t0 <= 0 && t1 >= 1) { out.p.push_back(q); continue; }
        V pa = t0 <= 0 ? q.a : prim_at(q, t0), pb = t1 >= 1 ? q.b : prim_at(q, t1);
        out.p.push_back(prim_sub(q, t0, t1, pa, pb));
    }
    for (size_t k = 1; k < out.p.size(); ++k) out.p[k].a = out.p[k - 1].b;
}
}  // namespace

bool FieldGrid::lane(double c0, double c1, double v, Path &out) const {
    out.p.clear(); v = std::fabs(v);
    if (!(c0 == c0) || !(c1 == c1)) return false;
    int k0 = (int)std::floor(c0 / COLK), k1 = (int)std::floor(c1 / COLK);
    if (k0 != k1) return false;
    const LaneSet &L = lanes(v);
    if (k0 < 0 || k0 >= (int)L.comps.size()) return false;
    const LaneSet::Comp &c = L.comps[k0];
    double s0 = c0 - k0 * COLK, s1 = c1 - k1 * COLK;
    bool rev = s1 < s0; if (rev) std::swap(s0, s1);
    if (c.closed) {
        // s in [0, 2L): split at L
        double Lc = c.L;
        if (s0 >= Lc) { s0 -= Lc; s1 -= Lc; }
        if (s1 <= Lc) extract(c, s0, s1, out);
        else { Path a, b; extract(c, s0, Lc, a); extract(c, 0, s1 - Lc, b); out = a; for (auto &q : b.p) { if (!out.p.empty()) q.a = out.p.back().b; out.p.push_back(q); } }
    } else {
        s0 = std::max(0.0, s0); s1 = std::min(c.L, s1);
        extract(c, s0, s1, out);
    }
    if (out.p.empty()) return false;
    if (rev) out = out.reversed();
    return true;
}

bool FieldGrid::lane_short(double c0, double c1, double v, Path &out) const {
    v = std::fabs(v);
    if (!(c0 == c0) || !(c1 == c1)) return false;
    int k0 = (int)std::floor(c0 / COLK), k1 = (int)std::floor(c1 / COLK);
    if (k0 != k1) return false;
    const LaneSet &L = lanes(v);
    if (k0 < 0 || k0 >= (int)L.comps.size()) return false;
    const LaneSet::Comp &c = L.comps[k0];
    if (c.closed) {
        double s0 = c0 - k0 * COLK, s1 = c1 - k1 * COLK;
        if (s1 - s0 > c.L / 2) s0 += c.L; else if (s0 - s1 > c.L / 2) s1 += c.L;
        return lane(k0 * COLK + s0, k0 * COLK + s1, v, out);
    }
    return lane(c0, c1, v, out);
}

bool FieldGrid::jog(double u, double u2, double v, Path &out) const {
    double c0 = col(u, v), c1 = col(u2, v);
    return lane_short(c0, c1, v, out);
}

void FieldGrid::unwrap(std::vector<double> &cols, double v) const {
    v = std::fabs(v);
    const LaneSet &L = lanes(v);
    std::map<int, std::vector<size_t>> by;
    for (size_t i = 0; i < cols.size(); ++i) if (cols[i] == cols[i]) by[(int)std::floor(cols[i] / COLK)].push_back(i);
    for (auto &[k, idx] : by) {
        if (k < 0 || k >= (int)L.comps.size() || !L.comps[k].closed || idx.size() < 2) continue;
        double Lc = L.comps[k].L;
        std::vector<double> s; for (size_t i : idx) s.push_back(dm::pymod(cols[i] - k * COLK, Lc));
        std::vector<double> ss = s; std::sort(ss.begin(), ss.end());
        size_t n = ss.size(), bi = 0; double bg = -1;
        for (size_t i = 0; i < n; ++i) { double gp = dm::pymod(ss[(i + 1) % n] - ss[i], Lc); if (gp == 0) gp = Lc; if (gp > bg) { bg = gp; bi = i; } }
        double ref = ss[bi] + bg / 2;
        for (size_t j = 0; j < idx.size(); ++j) cols[idx[j]] = k * COLK + ref + dm::pymod(s[j] - ref, Lc);
    }
}

// ---- problems: what a person drawing the field should know
std::vector<Problem> FieldGrid::problems(const std::vector<V> &pads) const {
    std::vector<Problem> out;
    // the lanes over the pads' levels, one pitch apart (built here if planning did not)
    double lo = 1e300, hi = -1e300;
    for (V p : pads) { double v = level(p); lo = std::min(lo, v); hi = std::max(hi, v); }
    lo = std::max(lo, vlow); if (!(hi > lo)) hi = lo + 10;
    int fil = 0, dead = 0; std::map<std::pair<long long, long long>, std::pair<V, std::vector<double>>> cuts;
    std::vector<std::pair<V, double>> deads;
    auto edge = [&](V q) { return q.x < box.x0 + 0.01 || q.x > box.x1 - 0.01 || q.y < box.y0 + 0.01 || q.y > box.y1 - 0.01; };
    for (double v = lo; v <= hi + 1e-9; v += pitch) {
        const LaneSet &L = lanes(v);
        fil += L.fillets;
        for (V c : L.cut_at) { auto &e = cuts[{std::llround(c.x), std::llround(c.y)}]; e.first = c; e.second.push_back(v); }
        for (auto &c : L.comps) {
            if (c.closed) continue;
            for (V e : {c.p.front().a, c.p.back().b}) if (!edge(e)) {
                bool at_cut = false; for (V q : L.cut_at) if (dist(q, e) < 3 * pitch + 2 * F + K + pitch) at_cut = true;
                if (!at_cut) { ++dead; if (deads.size() < 12) deads.push_back({e, v}); }
            }
        }
    }
    for (auto &s : sad) {
        Problem p; p.kind = "saddle"; p.at = s.at; p.level = s.level;
        char b[200]; snprintf(b, sizeof b, "shapes %s and %s meet here at level %.2f", sh[s.a]->id.c_str(), sh[s.b]->id.c_str(), s.level);
        p.what = b; out.push_back(p);
    }
    for (auto &[k, e] : cuts) {
        Problem p; p.kind = "lanes cut"; p.at = e.first; p.level = e.second.front(); p.count = (int)e.second.size();
        char b[200]; snprintf(b, sizeof b, "%d lane(s) cut here (levels %.2f to %.2f): their two sides come within a pitch", p.count, e.second.front(), e.second.back());
        p.what = b; out.push_back(p);
    }
    if (fil) { Problem p; p.kind = "fold arcs"; p.count = fil; char b[160]; snprintf(b, sizeof b, "%d fold or corner seams turned on one arc of radius %.2f (lanes over the pads' levels)", fil, F); p.what = b; out.push_back(p); }
    for (auto &[e, v] : deads) { Problem p; p.kind = "dead end"; p.at = e; p.level = v; p.what = "a lane ends inside the board (a wall: a fold, an inner zone, a keepout)"; out.push_back(p); }
    if (dead > (int)deads.size()) { Problem p; p.kind = "dead ends"; p.count = dead; p.what = "lane ends inside the board in all"; out.push_back(p); }
    for (size_t i = 0; i < pads.size(); ++i) {
        double d[16]; dists(pads[i], d); bool inz = false;
        for (size_t k = 0; k < sh.size(); ++k) if (d[k] < sh[k]->inner) {
            Problem p; p.kind = "pad in inner zone"; p.at = pads[i]; p.level = d[k]; p.what = "inside the inner zone of " + sh[k]->id; out.push_back(p); inz = true; break;
        }
        if (inz) continue;
        // a pad whose own hop ends within a pitch: it sits on a seam and can only leave along a lane
        double u, v; fwd(pads[i], u, v); V F0, n; int k;
        if (hop_ray(u, F0, n, k) && hop_end(u) - dist(pads[i], F0) < pitch) {
            Problem p; p.kind = "pad on a seam"; p.at = pads[i]; p.level = v; p.what = "its hop ends within a pitch (it leaves along its lane or by a dogleg)"; out.push_back(p);
        }
    }
    return out;
}

// ---- JSON

FieldSpec field_spec_from_json(const js::Value &j) {
    FieldSpec f;
    f.blend = j["blend"].num(0); f.least_radius = j["least_radius"].num(0.5);
    auto pts = [&](const js::Value &a) { std::vector<V> o; for (auto &p : a.a) o.push_back(V(p[0].num(), p[1].num())); return o; };
    int n = 0;
    for (auto &s : j["shapes"].a) {
        ShapeSpec x; x.type = s["type"].str(); x.id = s.has("id") ? s["id"].str() : x.type + std::to_string(n); ++n;
        if (s.has("at")) x.at = V(s["at"][0].num(), s["at"][1].num());
        x.R0 = s["R0"].num(10);
        if (s.has("points")) x.points = pts(s["points"]);
        if (s.has("polyline")) x.polyline = pts(s["polyline"]);
        x.radius = s["radius"].num(2.0); x.tol = s["tol"].num(1e-3);
        ChartSpec tmp = chart_spec_from_json(s); x.pieces = tmp.pieces;
        if (s.has("ends")) { x.round0 = s["ends"][0].str() == "round"; x.round1 = s["ends"][1].str() == "round"; }
        x.inner = s["inner"].num(-1);
        x.strength = s["strength"].num(1);
        if (s.has("band")) {
            const js::Value &b = s["band"]; x.band.on = true;
            if (b["lanes"].k == js::Value::STR) x.band.fit = true; else x.band.lanes = (int)b["lanes"].num(0);
            if (!b.has("lanes")) x.band.fit = true;
            x.band.pitch = b["pitch"].num(0);
            for (auto &n : b["nets"].a) x.band.nets.push_back(n.str());
        }
        f.shapes.push_back(x);
    }
    for (auto &g : j["gathers"].a) {
        GatherSpec x; x.id = g["id"].str(); x.from = g["from"].str(); x.to = g["to"].str();
        x.blend = g["blend"].num(-1); x.ring_pitch = g["ring_pitch"].num(0); x.first_ring = g["first_ring"].num(-1); x.approach = g["approach"].num(1.0);
        x.peel = g.has("peel") ? g["peel"].b : false;
        if (g.has("nets")) for (auto &n : g["nets"].a) x.nets.push_back(n.str());
        f.gathers.push_back(x);
    }
    return f;
}

}  // namespace fp
