#include "chart.h"
#include <stdexcept>

namespace fp {

// ---- the curve

void near_piece(const Curve &C, int i, V q, double &d, double &s) {
    int n = (int)C.pc.size();
    if (i < 0) { double t = std::min(0.0, dot(q - C.p0, C.t0)); V p = C.p0 + C.t0 * t; d = dist(q, p); s = t; return; }
    if (i >= n) { double t = std::max(0.0, dot(q - C.p1, C.t1)); V p = C.p1 + C.t1 * t; d = dist(q, p); s = C.S + t; return; }
    const Prim &P = C.pc[i]; double L = P.length();
    if (!P.arc) {
        V ab = P.b - P.a; double L2 = dot(ab, ab); double t = L2 > 0 ? dot(q - P.a, ab) / L2 : 0;
        t = t < 0 ? 0 : t > 1 ? 1 : t;
        d = dist(q, P.a + ab * t); s = C.s0[i] + t * L; return;
    }
    V dq = q - P.c; double rr = norm(dq);
    if (rr > 0) {
        double ang = dm::atan2(dq.y, dq.x);
        if (in_sweep(ang, P.a0, P.sw)) {
            double dd = P.sw >= 0 ? dm::pymod(ang - P.a0, dm::TWO_PI) : dm::pymod(P.a0 - ang, dm::TWO_PI);
            double f = dd / std::fabs(P.sw); if (f > 1) f = f > 1.5 ? 0 : 1;
            d = std::fabs(rr - P.r); s = C.s0[i] + f * L; return;
        }
    }
    double da = dist(q, P.a), db = dist(q, P.b);
    if (da <= db) { d = da; s = C.s0[i]; } else { d = db; s = C.s0[i] + L; }
}

void Curve::fwd(V q, double &s_out, double &o_out, const std::vector<int> *cand) const {
    double best = 1e300, bs = 0;
    auto take = [&](int i) { double d, s; near_piece(*this, i, q, d, s); if (d < best) { best = d; bs = s; } };
    if (cand) for (int i : *cand) take(i);
    else for (int i = -1; i <= (int)pc.size(); ++i) take(i);
    V p, t; frame(bs, p, t);
    s_out = bs; o_out = dot(q - p, perp(t));
}

Path Curve::offset(double sa, double sb, double o) const {
    if (sa > sb) return offset(sb, sa, o).reversed();
    Path P;
    if (sa < 0) P.p.push_back(Prim::line(inv(sa, o), inv(std::min(sb, 0.0), o)));
    double lo0 = std::max(sa, 0.0), hi0 = std::min(sb, S);
    if (hi0 > lo0) {
        for (int i = piece(lo0); i < (int)pc.size(); ++i) {
            double a = s0[i], L = pc[i].length(), b = a + L;
            if (a >= hi0) break;
            double lo = std::max(lo0, a), hi = std::min(hi0, b);
            if (hi <= lo) continue;
            const Prim &q = pc[i];
            if (!q.arc) {
                V n = perp(q.tangent(0)) * o;
                P.p.push_back(Prim::line(q.at((lo - a) / L) + n, q.at((hi - a) / L) + n));
            } else {
                double rho = q.sw >= 0 ? q.r - o : q.r + o;
                double t0 = q.a0 + q.sw * (lo - a) / L, t1 = q.a0 + q.sw * (hi - a) / L;
                if (rho > 1e-12) P.p.push_back(Prim::arc_ang(q.c, rho, t0, t1 - t0));
                else if (rho < -1e-12) P.p.push_back(Prim::arc_ang(q.c, -rho, t0 + dm::PI, t1 - t0));
            }
        }
    }
    if (sb > S) P.p.push_back(Prim::line(inv(std::max(sa, S), o), inv(sb, o)));
    for (size_t k = 1; k < P.p.size(); ++k) P.p[k].a = P.p[k - 1].b;
    if (P.p.empty()) { V x = inv(sa, o); P.p.push_back(Prim::line(x, x)); }
    return P;
}

// ---- building curves

static bool arc_from(V P, V T, V J, Prim &out) {   // from P with tangent T to J
    V d = J - P; double L2 = dot(d, d);
    if (L2 <= 0) return false;
    double cr = cross(T, d);
    if (std::fabs(cr) < 1e-12 * std::sqrt(L2)) { out = Prim::line(P, J); return true; }
    double k = 2 * cr / L2;
    V c = P + perp(T) * (1.0 / k);
    out = Prim::arc_cse(c, P, J, k > 0);
    return true;
}
bool biarc(V P0, V T0, V P1, V T1, std::vector<Prim> &out) {
    V v = P1 - P0; V t = T0 + T1; double vv = dot(v, v);
    if (vv <= 0) return false;
    double den = 2 * (1 - dot(T0, T1)); double d;
    if (den < 1e-12) {
        if (std::fabs(cross(v, T0)) < 1e-9 * std::sqrt(vv) && dot(v, T0) > 0) { out.push_back(Prim::line(P0, P1)); return true; }
        double vt1 = dot(v, T1);
        if (vt1 <= 0) return false;
        d = vv / (4 * vt1);
    } else {
        double vt = dot(v, t);
        d = (-vt + std::sqrt(vt * vt + den * vv)) / den;
    }
    if (!(d > 0)) return false;
    V Q0 = P0 + T0 * d, Q1 = P1 - T1 * d, J = (Q0 + Q1) * 0.5;
    Prim a, b;
    if (!arc_from(P0, T0, J, a)) return false;
    V Tj = unit(Q1 - Q0);
    if (!arc_from(J, Tj, P1, b)) return false;
    out.push_back(a); out.push_back(b);
    return true;
}

Curve catmull_biarcs(const std::vector<V> &c, double tol) {
    if (c.size() < 2) throw std::runtime_error("stroke needs two points");
    std::vector<V> P; P.push_back(c[0] * 2 - c[1]);
    for (auto &x : c) P.push_back(x);
    P.push_back(c.back() * 2 - c[c.size() - 2]);
    std::vector<V> pts, tan; std::vector<size_t> segstart;
    const int K = 200;
    for (size_t i = 1; i + 2 < P.size(); ++i) {
        V p0 = P[i - 1], p1 = P[i], p2 = P[i + 1], p3 = P[i + 2];
        segstart.push_back(pts.size());
        for (int k = 0; k < K; ++k) {
            double t = (double)k / K;
            V a = p1 * 2, b = p2 - p0, cc = p0 * 2 - p1 * 5 + p2 * 4 - p3, dd = -p0 + p1 * 3 - p2 * 3 + p3;
            pts.push_back((a + b * t + cc * (t * t) + dd * (t * t * t)) * 0.5);
            tan.push_back(unit(b + cc * (2 * t) + dd * (3 * t * t)));
        }
    }
    {
        V p0 = P[P.size() - 4], p1 = P[P.size() - 3], p2 = P[P.size() - 2], p3 = P[P.size() - 1];
        V b = p2 - p0, cc = p0 * 2 - p1 * 5 + p2 * 4 - p3, dd = -p0 + p1 * 3 - p2 * 3 + p3;
        pts.push_back(c.back()); tan.push_back(unit(b + cc * 2 + dd * 3));
    }
    segstart.push_back(pts.size() - 1);
    Curve C;
    std::vector<std::pair<size_t, size_t>> stack;
    for (size_t g = 0; g + 1 < segstart.size(); ++g) {
        stack.clear(); stack.push_back({segstart[g], segstart[g + 1]});
        // depth first, left to right
        std::vector<std::pair<size_t, size_t>> todo; todo.push_back({segstart[g], segstart[g + 1]});
        while (!todo.empty()) {
            auto [i, j] = todo.back(); todo.pop_back();
            std::vector<Prim> got;
            bool ok = biarc(pts[i], tan[i], pts[j], tan[j], got);
            if (ok && j - i >= 2) {
                for (size_t k = i + 1; k < j && ok; ++k) {
                    double d = 1e300;
                    for (auto &q : got) d = std::min(d, d_pt_prim(pts[k], q));
                    if (d > tol) ok = false;
                }
            }
            if (!ok && j - i >= 2) { size_t m = (i + j) / 2; todo.push_back({m, j}); todo.push_back({i, m}); continue; }
            if (!ok) got = {Prim::line(pts[i], pts[j])};
            for (auto &q : got) C.pc.push_back(q);
        }
    }
    for (size_t k = 1; k < C.pc.size(); ++k) C.pc[k].a = C.pc[k - 1].b;
    C.build();
    return C;
}

Curve polyline_fillet(const std::vector<V> &pts, double R) {
    Curve C; size_t n = pts.size();
    if (n < 2) throw std::runtime_error("stroke needs two points");
    std::vector<double> L(n - 1);
    for (size_t i = 0; i + 1 < n; ++i) L[i] = dist(pts[i], pts[i + 1]);
    V cur = pts[0];
    for (size_t i = 1; i + 1 < n; ++i) {
        V a = pts[i - 1], b = pts[i], c = pts[i + 1];
        V u1 = unit(b - a), u2 = unit(c - b);
        double cr = cross(u1, u2), th = dm::atan2(std::fabs(cr), dot(u1, u2));
        if (th < 1e-9) continue;
        double lim1 = i == 1 ? L[0] : L[i - 1] / 2, lim2 = i == n - 2 ? L[i] : L[i] / 2;
        double tl = std::min({R * dm::tan(th / 2), lim1, lim2});
        V s = b - u1 * tl, e = b + u2 * tl; double r = tl / dm::tan(th / 2);
        V nrm = perp(u1) * (cr > 0 ? 1.0 : -1.0); V cc = s + nrm * r;
        if (dist(cur, s) > 0) C.pc.push_back(Prim::line(cur, s));
        C.pc.push_back(Prim::arc_cse(cc, s, e, cr > 0));
        cur = e;
    }
    if (dist(cur, pts[n - 1]) > 0) C.pc.push_back(Prim::line(cur, pts[n - 1]));
    C.build();
    return C;
}

static bool circum(V a, V b, V c, V &ctr) {
    double d = 2 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if (std::fabs(d) < 1e-12) return false;
    double ux = ((a.x * a.x + a.y * a.y) * (b.y - c.y) + (b.x * b.x + b.y * b.y) * (c.y - a.y) + (c.x * c.x + c.y * c.y) * (a.y - b.y)) / d;
    double uy = ((a.x * a.x + a.y * a.y) * (c.x - b.x) + (b.x * b.x + b.y * b.y) * (a.x - c.x) + (c.x * c.x + c.y * c.y) * (b.x - a.x)) / d;
    ctr = V(ux, uy); return true;
}

// ---- the chart

static std::string gfmt(double x) { char b[32]; snprintf(b, sizeof b, "%g", x); return b; }

void Chart::set_grid(const Box &board) const {
    Chart *self = const_cast<Chart *>(this);
    self->gb = board.grown(5.0); self->gcell = 1.0;
    self->gnx = (int)std::ceil((gb.x1 - gb.x0) / gcell); self->gny = (int)std::ceil((gb.y1 - gb.y0) / gcell);
    cells.assign((size_t)gnx * gny, {}); cell_done.assign((size_t)gnx * gny, 0);
}

const std::vector<int> *Chart::cands(V q) const {
    if (gnx == 0) return nullptr;
    int ix = (int)std::floor((q.x - gb.x0) / gcell), iy = (int)std::floor((q.y - gb.y0) / gcell);
    if (ix < 0 || iy < 0 || ix >= gnx || iy >= gny) return nullptr;
    size_t k = (size_t)iy * gnx + ix;
    if (!cell_done[k]) {
        V ctr(gb.x0 + (ix + 0.5) * gcell, gb.y0 + (iy + 0.5) * gcell); double hd = gcell * 0.70710678118654757 + 1e-9;
        int n = (int)cv.pc.size(); std::vector<double> dd(n + 2); double mub = 1e300;
        for (int i = -1; i <= n; ++i) { double d, s; near_piece(cv, i, ctr, d, s); dd[i + 1] = d; mub = std::min(mub, d + hd); }
        for (int i = -1; i <= n; ++i) if (dd[i + 1] - hd <= mub + 1e-9) cells[k].push_back(i);
        cell_done[k] = 1;
    }
    return &cells[k];
}

void Chart::pfwd(V q, double &u, double &v) const {
    switch (kind) {
        case STRAIGHT: { V d = q - origin; u = d.x * c + d.y * s; v = -d.x * s + d.y * c; return; }
        case HUB: { V d = q - hub; u = dm::atan2(d.y, d.x) * R0; v = norm(d); return; }
        case STROKE: { cv.fwd(q, u, v, cands(q)); return; }
        case KEYHOLE: {
            V d = q - hub;
            if (dot(d, T0) < 0) {
                double r = norm(d);
                if (r < 1e-9) { u = 0; v = 0; return; }
                double sg = dot(d, N0) >= 0 ? 1.0 : -1.0;
                double phi = dm::acos(std::max(-1.0, std::min(1.0, dot(d, -T0) / r)));
                u = sg * R0 * phi; v = r; return;
            }
            double ss, o; cv.fwd(q, ss, o, cands(q));
            ss = std::max(ss, 0.0); double sg = o >= 0 ? 1.0 : -1.0;
            u = sg * (cap + ss); v = std::fabs(o); return;
        }
    }
}

V Chart::pinv(double u, double v) const {
    switch (kind) {
        case STRAIGHT: return origin + V(u * c - v * s, u * s + v * c);
        case HUB: return hub + polar(u / R0) * v;
        case STROKE: return cv.inv(u, v);
        case KEYHOLE: {
            v = std::max(v, 0.0);
            if (std::fabs(u) <= cap) {
                double phi = std::fabs(u) / R0, sg = u >= 0 ? 1.0 : -1.0;
                V dr = (-T0) * dm::cos(phi) + N0 * (dm::sin(phi) * sg);
                return hub + dr * v;
            }
            double sg = u > 0 ? 1.0 : -1.0;
            return cv.inv(std::fabs(u) - cap, sg * v);
        }
    }
    return V();
}

Path Chart::plane_(double u0, double u1, double v) const {
    switch (kind) {
        case STRAIGHT: return Path::seg(pinv(u0, v), pinv(u1, v));
        case HUB: {
            if (v <= 1e-12) return Path::seg(hub, hub);
            Path P; P.p.push_back(Prim::arc_ang(hub, v, u0 / R0, (u1 - u0) / R0)); return P;
        }
        case STROKE: return cv.offset(u0, u1, v);
        case KEYHOLE: {
            v = std::max(v, 0.0);
            std::vector<double> cuts = {u0};
            if (u1 > u0) { for (double k : {-cap, cap}) if (k > u0 && k < u1) cuts.push_back(k); }
            else { for (double k : {cap, -cap}) if (k < u0 && k > u1) cuts.push_back(k); }
            cuts.push_back(u1);
            Path P; double alpha = dm::atan2(-T0.y, -T0.x);
            for (size_t i = 0; i + 1 < cuts.size(); ++i) {
                double c0 = cuts[i], c1 = cuts[i + 1], mid = (c0 + c1) / 2;
                Path part;
                if (std::fabs(mid) <= cap) {
                    if (v > 1e-12) part.p.push_back(Prim::arc_ang(hub, v, alpha - c0 / R0, -(c1 - c0) / R0));
                    else part = Path::seg(hub, hub);
                } else if (mid > cap) part = cv.offset(c0 - cap, c1 - cap, v);
                else part = cv.offset(-c0 - cap, -c1 - cap, -v);
                for (auto &q : part.p) { if (!P.p.empty()) q.a = P.p.back().b; P.p.push_back(q); }
            }
            if (P.p.empty()) P = Path::seg(inv(u0, v), inv(u1, v));
            return P;
        }
    }
    return Path();
}

void Chart::set_placement(V t, double rot_deg, double sc) {
    T = t; double a = dm::radians(rot_deg); rot_c = dm::cos(a); rot_s = dm::sin(a); scale = sc > 0 ? sc : 1;
    periodic = kind == HUB ? 2 * dm::PI * R0 * scale : 0;
    if (kind == STROKE || kind == KEYHOLE) {   // the board's corners in pattern coordinates
        Box pb; double k = 1.0 / scale;
        for (V q : {V(board_box.x0, board_box.y0), V(board_box.x1, board_box.y0), V(board_box.x0, board_box.y1), V(board_box.x1, board_box.y1)}) {
            V d = q - T; pb.add(V((d.x * rot_c + d.y * rot_s) * k, (-d.x * rot_s + d.y * rot_c) * k));
        }
        set_grid(pb);
    }
}


static bool circum(V a, V b, V c, V &ctr);

ChartSpec chart_spec_from_json(const js::Value &j) {
    ChartSpec s; s.type = j["type"].str();
    auto pts = [&](const js::Value &a) { std::vector<V> o; for (auto &p : a.a) o.push_back(V(p[0].num(), p[1].num())); return o; };
    s.angle = j["angle"].num(0);
    if (j.has("origin")) s.origin = V(j["origin"][0].num(), j["origin"][1].num());
    if (j.has("at")) s.at = V(j["at"][0].num(), j["at"][1].num());
    s.R0 = j["R0"].num(-1);
    if (j.has("points")) s.points = pts(j["points"]);
    s.tol = j["tol"].num(1e-3);
    if (j.has("polyline")) s.polyline = pts(j["polyline"]);
    s.radius = j["radius"].num(2.0);
    for (auto &p : j["pieces"].a) {
        if (p.has("line")) { auto &l = p["line"]; s.pieces.push_back(Prim::line(V(l[0].num(), l[1].num()), V(l[2].num(), l[3].num()))); }
        else {
            auto &a = p["arc"]; V st(a[0].num(), a[1].num()), m(a[2].num(), a[3].num()), e(a[4].num(), a[5].num()), ctr;
            if (p.has("c")) { auto &k = p["c"]; s.pieces.push_back(Prim::arc_cse(V(k[0].num(), k[1].num()), st, e, k[2].num() > 0)); continue; }   // (exact)
            if (!circum(st, m, e, ctr)) s.pieces.push_back(Prim::line(st, e));
            else s.pieces.push_back(Prim::arc_cse(ctr, st, e, cross(m - st, e - m) > 0));
        }
    }
    s.vmin = j["vmin"].num(0.3);
    const js::Value &pl = j["placement"];
    if (pl.has("at")) s.place_at = V(pl["at"][0].num(), pl["at"][1].num());
    s.place_rotate = pl["rotate"].num(0); s.place_scale = pl["scale"].num(1);
    return s;
}

Chart make_chart(const ChartSpec &j, const Box &board) {
    Chart ch; const std::string &t = j.type;
    auto curve = [&]() -> Curve {
        if (!j.pieces.empty()) {
            Curve C; C.pc = j.pieces;
            for (size_t k = 1; k < C.pc.size(); ++k) C.pc[k].a = C.pc[k - 1].b;
            C.build(); return C;
        }
        if (!j.polyline.empty()) return polyline_fillet(j.polyline, j.radius);
        return catmull_biarcs(j.points, j.tol);
    };
    if (t == "straight") {
        double a = dm::radians(j.angle); ch.kind = Chart::STRAIGHT; ch.c = dm::cos(a); ch.s = dm::sin(a);
        ch.origin = j.origin; ch.name = "straight " + gfmt(j.angle);
    } else if (t == "hub") {
        ch.kind = Chart::HUB; ch.hub = j.at; ch.R0 = j.R0 > 0 ? j.R0 : 10.0;
        ch.name = "hub (" + gfmt(ch.hub.x) + "," + gfmt(ch.hub.y) + ")";
    } else if (t == "stroke") {
        ch.kind = Chart::STROKE; ch.cv = curve(); ch.name = "stroke";
    } else if (t == "keyhole") {
        ch.kind = Chart::KEYHOLE; ch.cv = curve(); ch.R0 = j.R0 > 0 ? j.R0 : 8.0; ch.cap = ch.R0 * dm::PI / 2;
        ch.hub = ch.cv.p0; ch.T0 = ch.cv.t0; ch.N0 = perp(ch.T0); ch.vmin = j.vmin; ch.has_vmin = true;
        ch.name = "keyhole (hub " + gfmt(ch.hub.x) + "," + gfmt(ch.hub.y) + ")";
    } else throw std::runtime_error("unknown chart type " + t);
    ch.board_box = board;
    ch.set_placement(j.place_at, j.place_rotate, j.place_scale);
    return ch;
}

}  // namespace fp
