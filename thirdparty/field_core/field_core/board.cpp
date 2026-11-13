#include "board.h"
#include <stdexcept>

namespace fp {

// ---- region

void Region::build(const std::vector<Prim> &outline, double edge_clearance) {
    edges = outline; edge = edge_clearance; bb = Box();
    for (auto &e : edges) bb.add(e.box());
    if (bb.empty()) throw std::runtime_error("the board has no outline");
    rings.clear();
    for (auto &e : edges) {
        std::vector<V> r;
        if (!e.arc) { r = {e.a, e.b}; }
        else { int n = std::max(8, (int)std::ceil(std::fabs(e.sw) / (dm::TWO_PI / 256))); for (int i = 0; i <= n; ++i) r.push_back(i == 0 ? e.a : i == n ? e.b : e.at((double)i / n)); }
        rings.push_back(r);
    }
    Box g = bb.grown(1.0);
    nx = (int)std::ceil((g.x1 - g.x0) / cs) + 1; ny = (int)std::ceil((g.y1 - g.y0) / cs) + 1;
    cells.assign((size_t)nx * ny, {});
    for (int i = 0; i < (int)edges.size(); ++i) {
        Box b = edges[i].box();
        int ix0 = std::max(0, (int)std::floor((b.x0 - g.x0) / cs)), ix1 = std::min(nx - 1, (int)std::floor((b.x1 - g.x0) / cs));
        int iy0 = std::max(0, (int)std::floor((b.y0 - g.y0) / cs)), iy1 = std::min(ny - 1, (int)std::floor((b.y1 - g.y0) / cs));
        for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) cells[(size_t)iy * nx + ix].push_back(i);
    }
    bb = g;
    rnx = (int)std::ceil((bb.x1 - bb.x0) / rcs) + 1; rny = (int)std::ceil((bb.y1 - bb.y0) / rcs) + 1;
    inside_memo.assign((size_t)rnx * rny, -1);
}

bool Region::inside_exact(V p) const {
    bool in = false;
    for (auto &r : rings)
        for (size_t i = 0; i + 1 < r.size(); ++i) {
            V a = r[i], b = r[i + 1];
            if ((a.y > p.y) != (b.y > p.y)) {
                double x = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
                if (p.x < x) in = !in;
            }
        }
    return in;
}

bool Region::inside(V p) const {
    int ix = (int)std::floor((p.x - bb.x0) / rcs), iy = (int)std::floor((p.y - bb.y0) / rcs);
    if (ix < 0 || iy < 0 || ix >= rnx || iy >= rny) return false;
    int8_t &m = inside_memo[(size_t)iy * rnx + ix];
    if (m < 0) m = inside_exact(V(bb.x0 + (ix + 0.5) * rcs, bb.y0 + (iy + 0.5) * rcs)) ? 1 : 0;
    return m == 1;
}

template <class F> static void edge_cells(const Region &R, const Box &q, F f) {
    int ix0 = std::max(0, (int)std::floor((q.x0 - R.bb.x0) / R.cs)), ix1 = std::min(R.nx - 1, (int)std::floor((q.x1 - R.bb.x0) / R.cs));
    int iy0 = std::max(0, (int)std::floor((q.y0 - R.bb.y0) / R.cs)), iy1 = std::min(R.ny - 1, (int)std::floor((q.y1 - R.bb.y0) / R.cs));
    for (int iy = iy0; iy <= iy1; ++iy)
        for (int ix = ix0; ix <= ix1; ++ix)
            for (int i : R.cells[(size_t)iy * R.nx + ix]) if (!f(i)) return;
}

bool Region::holds(const Shape &s) const {
    double m = edge + s.rad; bool ok = true;
    for (auto &p : s.prims) {
        edge_cells(*this, p.box().grown(m), [&](int i) {
            if (d_prim(p, edges[i]) < m - 1e-9) { ok = false; return false; }
            return true;
        });
        if (!ok) return false;
    }
    if (s.prims.empty()) return false;
    V p = s.prims[0].a;
    if (p.x < bb.x0 || p.y < bb.y0 || p.x > bb.x1 || p.y > bb.y1) return false;
    return m >= 0.2 ? inside(p) : inside_exact(p);
}

bool Region::holds_disk(V c, double r) const {
    if (c.x < bb.x0 || c.y < bb.y0 || c.x > bb.x1 || c.y > bb.y1) return false;
    double m = edge + r; bool ok = true; Box q; q.add(c); q = q.grown(m);
    edge_cells(*this, q, [&](int i) { if (d_pt_prim(c, edges[i]) < m - 1e-9) { ok = false; return false; } return true; });
    if (!ok) return false;
    return m >= 0.2 ? inside(c) : inside_exact(c);
}

double Region::dist_edge(V p, double upto) const {
    double best = upto; Box q; q.add(p); q = q.grown(upto);
    edge_cells(*this, q, [&](int i) { best = std::min(best, d_pt_prim(p, edges[i])); return true; });
    return best;
}

bool Region::point_free(V p, double m) const {
    if (p.x < bb.x0 || p.y < bb.y0 || p.x > bb.x1 || p.y > bb.y1) return false;
    if (dist_edge(p, m + 1.0) <= m) return false;
    return m >= 0.2 ? inside(p) : inside_exact(p);
}

// ---- obstacle index

void Index::init(const Box &b, double cell) {
    bb = b; cs = cell;
    nx = (int)std::ceil((bb.x1 - bb.x0) / cs) + 1; ny = (int)std::ceil((bb.y1 - bb.y0) / cs) + 1;
    for (auto &L : l) { L.s.clear(); L.net.clear(); L.alive.clear(); L.cells.assign((size_t)nx * ny, {}); }
    for (auto &b : big) b.clear();
}

// the boxes along a shape: one per polygon, or per piece cut into lengths of about one cell
template <class F> static void shape_boxes(const Shape &s, double cs, F f) {
    if (!s.poly.empty() || s.prims.empty()) { f(s.bb); return; }
    for (size_t k = 0; k < s.prims.size(); ++k) {
        const Prim &p = s.prims[k]; double L0 = p.length();
        int n = (int)std::ceil(L0 / cs);
        if (n <= 1) { f(s.pb[k].grown(s.rad)); continue; }
        V prev = p.a;
        for (int j = 1; j <= n; ++j) {
            V nx_ = j == n ? p.b : p.at((double)j / n);
            Box q; q.add(prev); q.add(nx_);
            double g = s.rad;
            if (p.arc) { double sl = L0 / n; g += std::min(sl / 2, sl * sl / (8 * p.r)) + 1e-9; }
            f(q.grown(g));
            prev = nx_;
        }
    }
}

int Index::add(int L, const Shape &s, int net) {
    Lay &y = l[map[L]]; int i = (int)y.s.size();
    y.s.push_back(s); y.net.push_back(net); y.alive.push_back(1);
    if (!net_clr.empty() && net >= 0 && net < (int)net_clr.size() && net_clr[net] > 0) big[map[L]].push_back(i);
    shape_boxes(s, cs, [&](const Box &b) {
        int ix0 = std::max(0, (int)std::floor((b.x0 - bb.x0) / cs)), ix1 = std::min(nx - 1, (int)std::floor((b.x1 - bb.x0) / cs));
        int iy0 = std::max(0, (int)std::floor((b.y0 - bb.y0) / cs)), iy1 = std::min(ny - 1, (int)std::floor((b.y1 - bb.y0) / cs));
        for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) {
            auto &c = y.cells[(size_t)iy * nx + ix];
            if (c.empty() || c.back() != i) c.push_back(i);
        }
    });
    return i;
}

template <class F> void Index::each_near(int L, const Box &q, F f) const {
    const Lay &y = l[map[L]];
    auto &st = stamp[map[L]];
    if (st.size() < y.s.size()) st.resize(y.s.size() + 256, 0);
    if (++cur == 0) { for (auto &s2 : stamp) std::fill(s2.begin(), s2.end(), 0); cur = 1; }
    int ix0 = std::max(0, (int)std::floor((q.x0 - bb.x0) / cs)), ix1 = std::min(nx - 1, (int)std::floor((q.x1 - bb.x0) / cs));
    int iy0 = std::max(0, (int)std::floor((q.y0 - bb.y0) / cs)), iy1 = std::min(ny - 1, (int)std::floor((q.y1 - bb.y0) / cs));
    for (int iy = iy0; iy <= iy1; ++iy)
        for (int ix = ix0; ix <= ix1; ++ix)
            for (int i : y.cells[(size_t)iy * nx + ix]) {
                if (st[i] == cur) continue;
                st[i] = cur;
                if (!y.alive[i]) continue;
                if (!f(i)) return;
            }
}

bool Index::ok(int L, const Shape &s, int net, double clr) const {
    // the cells along each piece (a long diagonal track would otherwise visit every cell of its box)
    const Lay &y = l[map[L]];
    auto &st = stamp[map[L]];
    if (st.size() < y.s.size()) st.resize(y.s.size() + 256, 0);
    if (++cur == 0) { for (auto &s2 : stamp) std::fill(s2.begin(), s2.end(), 0); cur = 1; }
    const double own = pair_clr(clr, net, -1);   // (this net's own: its class's if larger)
    double m = own + s.rad;
    auto visit = [&](const Box &q0) -> bool {
        Box q = q0.grown(m);
        int ix0 = std::max(0, (int)std::floor((q.x0 - bb.x0) / cs)), ix1 = std::min(nx - 1, (int)std::floor((q.x1 - bb.x0) / cs));
        int iy0 = std::max(0, (int)std::floor((q.y0 - bb.y0) / cs)), iy1 = std::min(ny - 1, (int)std::floor((q.y1 - bb.y0) / cs));
        for (int iy = iy0; iy <= iy1; ++iy)
            for (int ix = ix0; ix <= ix1; ++ix)
                for (int i : y.cells[(size_t)iy * nx + ix]) {
                    if (st[i] == cur) continue;
                    st[i] = cur;
                    if (!y.alive[i] || y.net[i] == net) continue;
                    if (closer(s, y.s[i], pair_clr(clr, net, y.net[i]) - 1e-9)) return false;
                }
        return true;
    };
    bool good = true;
    shape_boxes(s, cs, [&](const Box &q) { if (good && !visit(q.grown(-s.rad))) good = false; });
    // the larger-clearance nets' shapes, each against its own clearance
    if (good) for (int i : big[map[L]]) { if (!y.alive[i] || y.net[i] == net) continue;
        double c = pair_clr(clr, net, y.net[i]); if (!s.bb.grown(c).meets(y.s[i].bb)) continue;
        if (closer(s, y.s[i], c - 1e-9)) return false; }
    return good;
}

bool Index::ok_disk(int L, V c, double r, int net, double clr) const {
    bool good = true; const Lay &y = l[map[L]];
    Box q; q.add(c); q = q.grown(r + pair_clr(clr, net, -1));
    for (int i : big[map[L]]) { if (!y.alive[i] || y.net[i] == net) continue; const Shape &s = y.s[i];
        double lim = pair_clr(clr, net, y.net[i]) - 1e-9 + r + s.rad; Box qq; qq.add(c); if (!s.bb.meets(qq.grown(lim))) continue;
        if (!s.poly.empty()) { if (pt_in_poly(c, s.poly)) return false; for (size_t k = 0; k < s.poly.size(); ++k) if (d_pt_seg(c, s.poly[k], s.poly[(k + 1) % s.poly.size()]) < lim) return false; continue; }
        for (size_t k = 0; k < s.prims.size(); ++k) if (d_pt_prim(c, s.prims[k]) < lim) return false; }
    each_near(L, q, [&](int i) {
        if (y.net[i] == net) return true;
        const Shape &s = y.s[i];
        if (!s.bb.meets(q)) return true;
        double lim = pair_clr(clr, net, y.net[i]) - 1e-9 + r + s.rad;
        if (!s.poly.empty()) {
            if (pt_in_poly(c, s.poly)) { good = false; return false; }
            for (size_t k = 0; k < s.poly.size(); ++k)
                if (d_pt_seg(c, s.poly[k], s.poly[(k + 1) % s.poly.size()]) < lim) { good = false; return false; }
            return true;
        }
        for (size_t k = 0; k < s.prims.size(); ++k) {
            const Box &pb = s.pb[k];
            if (c.x < pb.x0 - lim || c.x > pb.x1 + lim || c.y < pb.y0 - lim || c.y > pb.y1 + lim) continue;
            if (d_pt_prim(c, s.prims[k]) < lim) { good = false; return false; }
        }
        return true;
    });
    return good;
}

// ---- board

int Board::net_of(const std::string &n) {
    auto it = net_id.find(n);
    if (it != net_id.end()) return it->second;
    int id = (int)net_names.size(); net_names.push_back(n); net_id[n] = id; return id;
}

static void pad_geom(Pad &p) {
    V o(p.x - p.fx, p.y - p.fy);
    if (p.kind == PadIn::CIRCLE || (p.kind == PadIn::OVAL && dist(p.a, p.b) == 0)) {
        p.ax = norm(o) > 0 ? unit(o) : V(1, 0); p.half = p.side = p.r; p.elong = 1.0; return;
    }
    if (p.kind == PadIn::OVAL) {
        V ax = unit(p.b - p.a); if (dot(ax, o) < 0) ax = -ax;
        p.ax = ax; p.half = dist(p.a, p.b) / 2 + p.r; p.side = p.r; p.elong = p.half / std::max(p.side, 1e-6); return;
    }
    // a polygon: the rectangle's edges (a rect pad is given as its four corners)
    const auto &c = p.poly;
    V e1 = c[1] - c[0], e2 = c[2] - c[1]; double l1 = norm(e1), l2 = norm(e2);
    if (l1 < l2) { std::swap(e1, e2); std::swap(l1, l2); }
    V ax = e1 * (1.0 / l1); if (dot(ax, o) < 0) ax = -ax;
    p.ax = ax; p.half = l1 / 2; p.side = l2 / 2; p.elong = l1 / std::max(l2, 1e-6);
}

void Board::build(const Scene &s) {
    net_names.clear(); net_id.clear();
    for (auto &n : s.nets) net_of(n.name);
    for (auto &p : s.pads) if (!p.net.empty()) net_of(p.net);
    nc_net = net_of("~nc"); hole_net = net_of("~hole");
    int N = (int)net_names.size();
    is_signal.assign(N, 0); is_rail.assign(N, 0); is_true_signal.assign(N, 0); rail_w.assign(N, s.rules.track);
    for (int L = 0; L < NLAYERS; ++L) { phys[L] = L; for (int K2 = 0; K2 < L; ++K2) if (s.layer_names[K2] == s.layer_names[L]) { phys[L] = phys[K2]; break; } }
    back_phys = 2; for (int L = 1; L < NLAYERS; ++L) if (s.layer_names[L] == "B.Cu" || s.layer_names[L] == "Bottom Layer") back_phys = phys[L];
    pads.clear();
    for (size_t i = 0; i < s.pads.size(); ++i) {
        const PadIn &q = s.pads[i]; Pad p;
        p.idx = (int)i; p.ref = q.ref; p.num = q.num; p.net = q.net.empty() ? nc_net : net_of(q.net);
        p.x = q.x; p.y = q.y; p.fx = q.fx; p.fy = q.fy; p.w = q.w; p.h = q.h; p.mind = std::min(q.w, q.h); p.tht = q.tht; p.back = q.back && !q.tht;
        p.kind = q.kind; p.a = q.a; p.b = q.b; p.r = q.r; p.poly = q.poly;
        if (q.kind == PadIn::CIRCLE) p.shape = Shape::disk(q.a, q.r);
        else if (q.kind == PadIn::OVAL) p.shape = Shape::capsule(q.a, q.b, q.r);
        else if (q.r > 0 && q.poly.size() == 4) {   // a rounded rectangle: the core shrunk by the corner radius
            V C = (q.poly[0] + q.poly[2]) * 0.5; std::vector<V> core;
            V e1 = unit(q.poly[1] - q.poly[0]), e2 = unit(q.poly[2] - q.poly[1]);
            double h1 = dist(q.poly[1], q.poly[0]) / 2 - q.r, h2 = dist(q.poly[2], q.poly[1]) / 2 - q.r;
            h1 = std::max(h1, 0.0); h2 = std::max(h2, 0.0);
            core = {C - e1 * h1 - e2 * h2, C + e1 * h1 - e2 * h2, C + e1 * h1 + e2 * h2, C - e1 * h1 + e2 * h2};
            p.shape = Shape::polygon(core, q.r);
        } else p.shape = Shape::polygon(q.poly, 0);
        pad_geom(p);
        pads.push_back(p);
    }
    byn.assign(N, {});
    for (auto &p : pads) {
        if (p.net == nc_net) continue;
        const std::string &nm = net_names[p.net];
        if (nm.rfind("unconnected", 0) == 0) continue;
        byn[p.net].push_back(p.idx);
    }
    signal.clear(); power.clear();
    for (auto &n : s.nets) if (n.cls == NetIn::SIGNAL && !byn[net_id[n.name]].empty()) { int id = net_id[n.name]; signal.push_back(id); is_signal[id] = is_true_signal[id] = 1; }
    for (auto &n : s.nets) if (n.cls == NetIn::RAIL && !byn[net_id[n.name]].empty()) {
        int id = net_id[n.name]; signal.push_back(id); is_signal[id] = is_rail[id] = 1;
        rail_w[id] = n.width > 0 ? n.width : s.rules.track;
    }
    for (auto &n : s.nets) if (n.cls == NetIn::GROUND && !byn[net_id[n.name]].empty()) power.push_back(net_id[n.name]);
    nconn = 0;
    for (int n : signal) if (is_true_signal[n]) nconn += (int)byn[n].size() - 1;
    hole_at = s.hole_at; hole_d = s.hole_d;
    region.build(s.outline, s.rules.edge);
    box = Box(); for (auto &e : s.outline) box.add(e.box());
}

}  // namespace fp
