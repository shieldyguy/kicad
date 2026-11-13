// field.cpp: the planner, a port of braid-experiments/field/round2/field2.py (the model and its order of
// work kept; shapely's polygons replaced by exact lines, arcs and circles; the stages that do not depend on the
// chart computed once and reused).  Comments name the prototype's functions.
#include <chrono>
#include <functional>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <queue>
#include <unordered_map>
#include <set>
#include <stdexcept>
#include <tuple>
#include "band.h"
#include "board.h"
#include "field.h"
#include "parts.h"

namespace fp {

namespace {
const double NONE = -1.0;   // "no radius" (the prototype's None)
struct Consts {
    double W, CLR, VD, EDGE, PITCH, VV, SH, VIA_COST, HOLE_CLR;
};
}  // namespace

// ---- fillets (field2.fillet): every interior corner of a polyline rounded with radius R, or the largest that
// fits; returns the path and the smallest radius used (NONE when nothing was rounded)
Path fillet(const std::vector<V> &pts_in, double R, double keep0, double &rmin) {
    std::vector<V> P; P.push_back(pts_in[0]);
    for (size_t i = 1; i < pts_in.size(); ++i) if (dm::hypot(pts_in[i].x - P.back().x, pts_in[i].y - P.back().y) > 1e-7) P.push_back(pts_in[i]);
    rmin = NONE; Path out;
    if (P.size() < 2) { out.p.push_back(Prim::line(P[0], P[0])); return out; }
    if (P.size() < 3) { out.p.push_back(Prim::line(P[0], P[1])); return out; }
    size_t n = P.size(); std::vector<double> L(n - 1);
    for (size_t i = 0; i + 1 < n; ++i) L[i] = dm::hypot(P[i + 1].x - P[i].x, P[i + 1].y - P[i].y);
    V cur = P[0];
    auto line_to = [&](V b) { if (!(b == cur)) { out.p.push_back(Prim::line(cur, b)); cur = b; } };
    for (size_t i = 1; i + 1 < n; ++i) {
        V a = P[i - 1], b = P[i], c = P[i + 1];
        V u1 = (b - a) * (1.0 / L[i - 1]), u2 = (c - b) * (1.0 / L[i]);
        double cr = cross(u1, u2), th = dm::atan2(std::fabs(cr), dot(u1, u2));
        if (th < 2e-3) { line_to(b); continue; }
        double lim1 = i == 1 ? (L[0] - keep0) : L[i - 1] / 2, lim2 = i == n - 2 ? L[i] : L[i] / 2;
        double tl = std::max(0.0, std::min({R * dm::tan(th / 2), lim1, lim2}));
        if (tl < 1e-4) { line_to(b); rmin = 0.0; continue; }
        double r = tl / dm::tan(th / 2); rmin = rmin == NONE ? r : std::min(rmin, r);
        V s = b - u1 * tl, e = b + u2 * tl;
        V nrm = perp(u1) * (cr > 0 ? 1.0 : -1.0); V C = s + nrm * r;
        line_to(s);
        out.p.push_back(Prim::arc_cse(C, s, e, cr > 0)); cur = e;
    }
    line_to(P[n - 1]);
    if (out.p.empty()) out.p.push_back(Prim::line(P[0], P[0]));
    return out;
}

// the same on a path: corners between two lines rounded, arcs kept (front_route's pulled paths)
Path fillet_path(const Path &in, double R, double &rmin) {
    rmin = NONE; Path out; if (in.p.empty()) return in;
    std::vector<Prim> P;
    for (auto &q : in.p) if (q.length() > 1e-7) P.push_back(q);
    if (P.empty()) return in;
    size_t n = P.size();
    std::vector<V> st(n), en(n);
    for (size_t i = 0; i < n; ++i) { st[i] = P[i].a; en[i] = P[i].b; }
    for (size_t i = 0; i + 1 < n; ++i) {
        if (P[i].arc || P[i + 1].arc) continue;
        V a = st[i], b = P[i].b, c = en[i + 1];
        double L1 = dist(a, b), L2 = dist(b, c);
        if (L1 < 1e-9 || L2 < 1e-9) continue;
        V u1 = (b - a) * (1.0 / L1), u2 = (c - b) * (1.0 / L2);
        double cr = cross(u1, u2), th = dm::atan2(std::fabs(cr), dot(u1, u2));
        if (th < 2e-3) continue;
        double lim1 = i == 0 ? L1 : L1 / 2, lim2 = i + 1 == n - 1 ? L2 : L2 / 2;
        double tl = std::max(0.0, std::min({R * dm::tan(th / 2), lim1, lim2}));
        if (tl < 1e-4) { rmin = 0.0; continue; }
        double r = tl / dm::tan(th / 2); rmin = rmin == NONE ? r : std::min(rmin, r);
        en[i] = b - u1 * tl; st[i + 1] = b + u2 * tl;
        P[i].b = en[i]; P[i + 1].a = st[i + 1];
        V nrm = perp(u1) * (cr > 0 ? 1.0 : -1.0); V C = en[i] + nrm * r;
        // the arc goes between; mark by inserting after
        P.insert(P.begin() + i + 1, Prim::arc_cse(C, en[i], st[i + 1], cr > 0));
        st.insert(st.begin() + i + 1, en[i]); en.insert(en.begin() + i + 1, st[i + 2]);
        ++i; ++n;
    }
    for (auto &q : P) if (q.length() > 0) out.p.push_back(q);
    if (out.p.empty()) out = in;
    return out;
}

std::vector<double> isotonic_spread(const std::vector<double> &p, double s) {
    std::vector<std::pair<double, int>> blocks;
    for (size_t i = 0; i < p.size(); ++i) {
        blocks.push_back({p[i] - i * s, 1});
        while (blocks.size() > 1 && blocks[blocks.size() - 2].first > blocks.back().first) {
            auto b2 = blocks.back(); blocks.pop_back(); auto b1 = blocks.back(); blocks.pop_back();
            blocks.push_back({(b1.first * b1.second + b2.first * b2.second) / (b1.second + b2.second), b1.second + b2.second});
        }
    }
    std::vector<double> out;
    for (auto &b : blocks) for (int k = 0; k < b.second; ++k) out.push_back(b.first);
    for (size_t i = 0; i < out.size(); ++i) out[i] += i * s;
    return out;
}

namespace {
std::vector<double> arange(double a, double b, double step) {
    std::vector<double> o; double n = std::ceil((b - a) / step);
    for (long i = 0; i < (long)n; ++i) o.push_back(a + i * step);
    return o;
}
double round_to(double x, double q) { return dm::pyround(x / q) * q; }
double round4(double x) { return dm::pyround(x * 1e4) / 1e4; }

// the part of a line through P along D (t in [0, 1]) inside a convex shape: [t0, t1] or empty
bool clip_disc(V P, V D, V c, double r, double &t0, double &t1) {
    V f = P - c; double A = dot(D, D), B = dot(f, D), C = dot(f, f) - r * r, disc = B * B - A * C;
    if (A <= 0 || disc < 0) return false;
    double sq = std::sqrt(disc); t0 = (-B - sq) / A; t1 = (-B + sq) / A; return true;
}
bool clip_convex(V P, V D, const std::vector<V> &poly, double &t0, double &t1) {
    t0 = -1e300; t1 = 1e300; size_t n = poly.size();
    double area = 0; for (size_t i = 0; i < n; ++i) area += cross(poly[i], poly[(i + 1) % n]);
    double sg = area >= 0 ? 1 : -1;
    for (size_t i = 0; i < n; ++i) {
        V a = poly[i], b = poly[(i + 1) % n]; V e = b - a;
        // inside: sg * cross(e, X - a) >= 0
        double num = sg * cross(e, P - a), den = sg * cross(e, D);
        if (std::fabs(den) < 1e-15) { if (num < 0) return false; continue; }
        double t = -num / den;
        if (den > 0) t0 = std::max(t0, t); else t1 = std::min(t1, t);
    }
    return t0 <= t1;
}

}  // namespace

// ============================================================================================ the field

// a line against a line or an arc: where they cross
static void spoke_x(const Prim &ray, const Prim &q, std::vector<V> &out) {
    V d = ray.b - ray.a;
    if (!q.arc) {
        V e = q.b - q.a; double den = cross(d, e); if (std::fabs(den) < 1e-15) return;
        V w = q.a - ray.a; double t = cross(w, e) / den, u = cross(w, d) / den;
        if (t >= 0 && t <= 1 && u >= -1e-9 && u <= 1 + 1e-9) out.push_back(ray.a + d * t);
        return;
    }
    V f = ray.a - q.c; double A = dot(d, d), B = dot(f, d), C = dot(f, f) - q.r * q.r, disc = B * B - A * C;
    if (disc < 0) return;
    double sq = std::sqrt(disc);
    for (double t : {(-B - sq) / A, (-B + sq) / A}) if (t >= 0 && t <= 1) { V x = ray.a + d * t; if (q.has_dir(x - q.c)) out.push_back(x); }
}

struct Dot { double cost; V q; int pad; Path path; double w; };
struct Access { V xy; int on = 0; int pad = -1; int dot = -1; double u = 0, v = 0, a = 0, b = 0; };
struct Term {
    std::vector<Access> acc, use;
    std::vector<int> pads;
    bool smd = false, tree = false;
    std::vector<Dot> dots;
};
struct TrackRec { int L; Path path; int net; double w; int si = -1, stage = 0; };       // si: its shape in the index
struct ViaRec { V p; int net; int kind; int si[3] = {-1, -1, -1}; int stage = 0; };   // kind 0 dot 1 corner 2 power
struct FanCand { V q; Path path; };
struct Att {
    double col = 0, cu = 0; V P; std::vector<V> vias, corners;   // cu: the hop coordinate; col found later
    std::vector<std::tuple<int, Path, double>> trk;
    double cost = 0; int dot = -1; double r = NONE; bool has_r = false; int t = -1;
};
struct NetLog { double v = 0; int att = 0, of = 0, dog = 0, spines = 0; bool sw = false; };

// debugging switches, read once (getenv in the planner's inner loops cost a tenth of a field's time)
static bool dbg_on() { static const bool on = getenv("FIELD_DEBUG") != nullptr; return on; }
static const char *dbg_name() { static const char *n = getenv("FIELD_NET"); return n; }

struct Field {
    const Board *bd; const Grid *g; const Chart *ch; const Options *opt; Consts K;
    std::map<int, const Grid *> pins; std::vector<int> pinned_order; bool pin_mode = false;
    std::set<int> no_fan, no_fan_pad; std::map<int, std::vector<V>> ring_dot; std::map<int, V> pin_hub;   // a band net's hub: its spokes   // band nets: no fan (they take a dot on the ring of dots)   // band nets: each on its own lane
    Index st;
    std::vector<ViaRec> vias;
    std::vector<std::vector<std::pair<V, int>>> vgrid, rvias; std::vector<std::vector<int>> tgrid; Box vbb; int vnx = 0, vny = 0;
    std::vector<TrackRec> tracks;
    std::map<int, std::vector<std::pair<int, int>>> resv;
    std::map<int, std::vector<FanCand>> fans;   // pad -> candidates
    std::vector<char> has_fan_resv; std::vector<V> fan_resv;
    std::vector<FanGroup> fan_groups;
    std::vector<std::vector<Term>> terms; std::vector<char> has_terms; std::vector<int> term_order;
    std::vector<std::pair<int, std::vector<int>>> power_want;
    std::vector<int> first;
    std::vector<std::pair<int, int>> failed;          // net, missing
    std::vector<std::tuple<int, int>> nodot;           // net, pad
    std::vector<std::tuple<int, bool, double, double, double>> lanes;
    std::map<int, NetLog> netlog; std::map<int, int> trees; std::map<int, bool> marked_ok;
    std::vector<int> joined_by_net;
    std::set<int> marked, tail_nets, front_auto; int back_L = -1;
    std::map<int, std::string> clr_blocked;
    std::vector<std::vector<V>> back_bodies;
    // the power layer's regions (the planning phase): a plane rail's via must land in its own region, the background's
    // outside every region (by a via and a clearance)
    const std::vector<int> *reg_owner = nullptr; double reg_x0 = 0, reg_y0 = 0, reg_res = 0.25; int reg_nx = 0, reg_ny = 0;
    std::set<int> reg_nets; int reg_bg = -1;
    bool region_ok(V q, int net) const {
        if (!reg_owner || (!reg_nets.count(net) && net != reg_bg)) return true;
        int k = (int)std::ceil((K.VD / 2 + K.CLR) / reg_res);
        long cx = (long)std::floor((q.x - reg_x0) / reg_res + 0.5), cy = (long)std::floor((q.y - reg_y0) / reg_res + 0.5);
        for (int dy = -k; dy <= k; ++dy) for (int dx = -k; dx <= k; ++dx) { long x = cx + dx, y = cy + dy; if (x < 0 || y < 0 || x >= reg_nx || y >= reg_ny) continue;
            int o = (*reg_owner)[(size_t)y * reg_nx + x];
            if (net == reg_bg) { if (o >= 0) return false; }      // (the background: no region near)
            else if (dx * dx + dy * dy <= (k - 1) * (k - 1) && o != net) return false; }   // (its own region all round it)
        return true;
    }   // back parts' courtyards kept clear (no via under them)   // nets whose pads sit closer than their class clearance to other nets' pads
    std::vector<double> corner_r;
    int joined = 0, done = 0, rounds = 0; std::string retried;
    int stage = 0;                       // 0 while preparing (front joins, marked nets), 1 while planning
    std::map<int, int> got_by;           // connections each net's planning made
    struct Hint { bool sw = false; double vt = 0; std::vector<V> dots; };
    const std::map<int, Hint> *hints = nullptr;   // warm start: each net's first spine and dots from a plan before
    double hint_bonus = 0;                        // how much better (mm) another lane must be to replace it
    // history costs (negotiated congestion): per 0.5 mm cell and layer, how much a lane through it has cost other nets
    const std::unordered_map<long long, double> *hist = nullptr;
    static long long hkey(V q, int L) { return ((long long)std::floor(q.y * 2) + (1LL << 20)) * (1LL << 22) * 4 + ((long long)std::floor(q.x * 2) + (1LL << 20)) * 4 + L; }
    double hist_cost(const Path &p, int L) const {
        double c = 0, len = p.length(); int n = std::max(1, (int)std::ceil(len / 0.5)); std::set<long long> seen;
        for (int i = 0; i <= n; ++i) { long long k = hkey(p.at_len(len * i / n), L); if (!seen.insert(k).second) continue; auto it = hist->find(k); if (it != hist->end()) c += it->second; }
        return c;
    }
    std::set<int> maze_keep;     // nets the maze may not cross (laid by it a level up)
    bool front_ways = false;     // hops or lanes on the front: each surface pad's way out kept until its net plans
    std::vector<std::tuple<int, double, double, double>> necks;   // a rail necked down to land: net, its width, the neck's, neck length
    // a rail the maze laid narrower: each piece widened back to the rail's width where it fits; the rest is the neck
    void widen_back(int net, double w_full, double w_neck) {
        std::vector<TrackRec> keep, mine;
        for (auto &t : tracks) (t.net == net && t.stage == 1 && std::fabs(t.w - w_neck) < 1e-9 ? mine : keep).push_back(t);
        if (mine.empty()) return;
        for (auto &t : mine) if (t.si >= 0) st.kill(t.L, t.si);
        tracks = keep; double neck_len = 0;
        for (auto &t : mine) for (auto &q : t.path.p) {
            // in pieces of about 0.5 mm: each the rail's width where that fits, the neck's where not; runs of one width
            // merged (a long straight is wide wherever it can be, not narrow all along for one tight spot)
            int nseg = std::max(1, (int)std::ceil(q.length() / 0.5));
            std::vector<Prim> pcs; for (int k = 0; k < nseg; ++k) pcs.push_back(q.arc ? Prim::arc_ang(q.c, q.r, q.a0 + q.sw * k / nseg, q.sw / nseg) : Prim::line(q.a + (q.b - q.a) * ((double)k / nseg), q.a + (q.b - q.a) * ((double)(k + 1) / nseg)));
            if (q.arc) { pcs.front().a = q.a; pcs.back().b = q.b; }
            std::vector<double> ws; for (auto &pc : pcs) { Path P1; P1.p.push_back(pc); ws.push_back(trk_ok(t.L, P1, net, w_full) ? w_full : w_neck); }
            for (size_t k = 0; k < pcs.size(); ) { size_t e = k; Path P; while (e < pcs.size() && ws[e] == ws[k]) P.p.push_back(pcs[e++]);
                if (!trk_ok(t.L, P, net, ws[k])) { Path P2 = P; for (size_t z = 0; z < P2.p.size(); ++z) { Path one; one.p.push_back(P2.p[z]); add_trk(t.L, one, net, w_neck); neck_len += P2.p[z].length(); } k = e; continue; }
                if (ws[k] < w_full) neck_len += P.length();
                add_trk(t.L, P, net, ws[k]); k = e; }
        }
        if (neck_len > 0) necks.push_back({net, w_full, w_neck, neck_len});
    }
    // the copper that joins nothing: a via whose tracks are all on one copper (a stub meeting a hop on the front, the
    // power stack: no via there; it would punch both planes for nothing), a track piece with a free end (a dead stub);
    // taken out until none is left.  Returns how many.
    int prune_dangling() {
        int removed = 0;
        auto touches = [&](V q, int net, double w, int L, int skip_t) {
            for (int pi : bd->byn[net]) { const Pad &p = pad(pi); bool on = p.tht || (p.back ? (back_L >= 0 && st.map[L] == st.map[back_L]) : st.map[L] == st.map[F]);
                if (on && d_pt_shape(q, p.shape) <= w / 2 + 1e-6) return true; }
            for (auto &v : vias) if (v.net == net && dist(v.p, q) <= K.VD / 2 + 1e-6) return true;
            for (size_t i = 0; i < tracks.size(); ++i) { if ((int)i == skip_t) continue; auto &t = tracks[i]; if (t.net != net || st.map[t.L] != st.map[L]) continue;
                for (auto &pr : t.path.p) if (d_pt_prim(q, pr) <= std::max(w, t.w) / 2 + 1e-6) return true; }
            return false;
        };
        for (bool again = true; again; ) {
            again = false;
            std::vector<char> dead(tracks.size(), 0);
            for (size_t i = 0; i < tracks.size(); ++i) { auto &t = tracks[i]; if (t.stage != 1 || t.path.p.empty() || !bd->is_signal[t.net] || t.path.length() > 1.0) continue;
                V a = t.path.p.front().a, b = t.path.p.back().b;
                bool ta = touches(a, t.net, t.w, t.L, (int)i), tb = touches(b, t.net, t.w, t.L, (int)i);
                // a short dead-end stub: one end on copper, the other on nothing (none of its net within half a mm either)
                if (ta != tb) { V fr = ta ? b : a; if (!touches(fr, t.net, t.w + 1.0, t.L, (int)i)) dead[i] = 1; } }
            { std::vector<TrackRec> keep; for (size_t i = 0; i < tracks.size(); ++i) { if (dead[i]) { if (tracks[i].si >= 0) st.kill(tracks[i].L, tracks[i].si); ++removed; again = true; } else keep.push_back(tracks[i]); } tracks.swap(keep); }
            if (again) continue;
            for (size_t i = 0; i < vias.size() && front_ways; ++i) { auto &v = vias[i]; if (v.stage != 1 || v.kind == 2 || !bd->is_signal[v.net]) continue;
                std::set<int> phys; for (auto &t : tracks) if (t.net == v.net) for (auto &pr : t.path.p) if (d_pt_prim(v.p, pr) <= K.VD / 2) { phys.insert(st.map[t.L]); break; }
                for (int pi : bd->byn[v.net]) if (!pad(pi).tht && d_pt_shape(v.p, pad(pi).shape) <= K.VD / 2) phys.insert(pad(pi).back && back_L >= 0 ? st.map[back_L] : st.map[F]);
                bool tht_here = false; for (int pi : bd->byn[v.net]) if (pad(pi).tht && d_pt_shape(v.p, pad(pi).shape) <= K.VD / 2) tht_here = true;
                if (phys.size() != 1 || tht_here) continue;   // (on one copper only: a via there joins nothing more)
                for (int L = 0; L < NLAYERS; ++L) if (v.si[L] >= 0) st.kill(L, v.si[L]);
                auto &cell = vgrid[vcell(v.p)]; for (size_t k = 0; k < cell.size(); ++k) if (cell[k].second == v.net && dist(cell[k].first, v.p) < 1e-9) { cell.erase(cell.begin() + k); break; }
                vias.erase(vias.begin() + i); ++removed; again = true; break; }
        }
        return removed;
    }
    std::vector<V> maze_plane_hits;  // a crossing search: the plane vias (ground or power) its way crosses
    // lift a plane via (and the stub to it) and later seat it again, elsewhere if it must (place_dot)
    int lift_plane_via(V q) {
        int net = -1;
        for (size_t i = 0; i < vias.size(); ++i) if (vias[i].kind == 2 && vias[i].stage == 1 && dist(vias[i].p, q) < 1e-6) {
            net = vias[i].net; for (int L = 0; L < NLAYERS; ++L) if (vias[i].si[L] >= 0) st.kill(L, vias[i].si[L]);
            auto &cell = vgrid[vcell(q)]; for (size_t k = 0; k < cell.size(); ++k) if (cell[k].second == net && dist(cell[k].first, q) < 1e-6) { cell.erase(cell.begin() + k); break; }
            vias.erase(vias.begin() + i); break; }
        if (net < 0) return -1;
        for (size_t i = 0; i < tracks.size(); ++i) { auto &t = tracks[i]; if (t.net != net || t.stage != 1 || t.L != F || t.path.p.empty()) continue;
            if (dist(t.path.p.front().a, q) < 1e-6 || dist(t.path.p.back().b, q) < 1e-6) { if (t.si >= 0) st.kill(t.L, t.si); tracks.erase(tracks.begin() + i); break; } }
        return net;
    }
    bool seat_plane_via(int net, V q) {   // the cluster of the plane pads nearest where the via was
        const std::vector<int> *best = nullptr; double bd2 = 1e300;
        for (auto &[n, c] : power_want) if (n == net) for (int pi : c) { double d = dist(pad(pi).c(), q); if (d < bd2) { bd2 = d; best = &c; } }
        if (!best) return false;
        return place_dot(*best, net, 2);
    }
    std::vector<int> maze_escapes; // pads whose way out (a stub's room along the pad's axis) the maze keeps clear
    bool quick_rounds = false;   // a chart's retry rounds search as a field's do (the first round in full)
    double phase = 0;                             // the candidate lanes' lattice offset (a restart moves it)
    bool full_search = false;                     // a field's rescue round: every view, every lane, for every net
    std::vector<int> planned_order;      // the order the nets were planned in
    bool reserve_power = false;
    // within one spine search the board does not change: a dogleg's jog (its via J and its track) depends on the
    // access, the step and the view, not on the lane tried, so it is checked once
    struct JKey { const Access *a; int k; int sg; int sw; bool operator==(const JKey &o) const { return a == o.a && k == o.k && sg == o.sg && sw == o.sw; } };
    struct JHash { size_t operator()(const JKey &k) const { return std::hash<const void *>()(k.a) * 31 + k.k * 7 + (k.sg + 1) * 3 + k.sw; } };
    mutable std::unordered_map<JKey, int8_t, JHash> jmemo;
    // a hop from an access toward a lane is a ray: if it is blocked reaching distance d, it is blocked reaching
    // any farther lane on that side (the shorter track lies inside the longer).  The nearest blocked distance
    // per (access, kind, side) is kept for the spine search.
    mutable std::unordered_map<JKey, double, JHash> hmemo;
    // a hub pin's dot on the ring of dots hops along the hub's spoke (its normal), whoever owns the ground there:
    // samples of (distance along the spoke, u, v), per access, for one spine search
    std::map<int, V> hub_spoke;   // pad -> its hub's centre
    std::map<int, V> hub_place;   // pad -> its place on the ring
    std::map<int, std::pair<V, double>> esc_pad;   // a hub's centre part's pins: the hub, and the radius their dots keep out of
    std::set<int> soft_place;     // places a pin prefers but need not use (a hub's centre ring with no band)
    mutable std::unordered_map<const Access *, std::vector<std::tuple<double, double, double>>> smemo;
    bool spoke_hit(const Access &a, V hub, double vt, V &P, double &u, double &len) const {
        auto it = smemo.find(&a);
        if (it == smemo.end()) {
            std::vector<std::tuple<double, double, double>> sm; V d = a.xy - hub; double dl = norm(d);
            if (dl > 1e-6) { d = d * (1.0 / dl); for (int k = 3; k <= 700; ++k) { double t = k * 0.1; double uu, vv; g->fwd(a.xy + d * t, uu, vv); sm.push_back({t, uu, vv}); } }
            it = smemo.emplace(&a, std::move(sm)).first;
        }
        const auto &sm = it->second;
        const double jump = 0.5 * g->rate_at(hub);   // (a weak shape's well climbs faster: its steps are larger)
        for (size_t k = 1; k < sm.size(); ++k) {
            double v0 = std::get<2>(sm[k - 1]) - vt, v1 = std::get<2>(sm[k]) - vt;
            if ((v0 < 0) == (v1 < 0) || std::fabs(v1 - v0) > jump) continue;   // (a jump: a seam, not a crossing)
            double t = std::get<0>(sm[k - 1]) + 0.1 * (-v0) / (v1 - v0);
            V d = unit(a.xy - hub); double vv; g->fwd(a.xy + d * t, u, vv);
            if (!g->inv(u, vt, P)) return false;
            len = dist(a.xy, P); return true;
        }
        return false;
    }
    bool hop_known_blocked(const JKey &k, double d) const { auto it = hmemo.find(k); return it != hmemo.end() && d >= it->second; }
    void hop_blocked(const JKey &k, double d) const { auto it = hmemo.find(k); if (it == hmemo.end() || d < it->second) hmemo[k] = d; }

    // -- set up (Field.__init__)
    void init(const Board &b, const Options &o, const Consts &k, const std::vector<std::string> &mk, const Scene &sc) {
        bd = &b; opt = &o; K = k; ch = nullptr; g = nullptr;
        st.init(b.box.grown(2.0), 1.0);
        {   // per-net clearance: a net whose class asks more than the rule (both items of a pair keep the larger)
            st.net_clr.clear(); st.max_clr = K.CLR; clr_blocked.clear();
            for (auto &n : sc.nets) if (n.clearance > K.CLR + 1e-9) { auto it = b.net_id.find(n.name); if (it == b.net_id.end()) continue;
                if (st.net_clr.empty()) st.net_clr.assign(b.net_names.size(), 0); st.net_clr[it->second] = n.clearance; st.max_clr = std::max(st.max_clr, n.clearance);
                // a pad of it placed closer than that clearance to another net's pad: no copper can leave it so (the
                // placement's, not the routing's: said, and not searched for)
                for (int pi : b.byn[it->second]) for (auto &q : b.pads) if (q.net != it->second && q.net >= 0 && q.net != b.nc_net && dist(q.c(), b.pads[pi].c()) < n.clearance + std::max(q.w, q.h) + std::max(b.pads[pi].w, b.pads[pi].h)) {
                    if (d_shape(b.pads[pi].shape, q.shape) < n.clearance - 1e-6 && !clr_blocked.count(it->second)) clr_blocked[it->second] = b.pads[pi].ref + "." + b.pads[pi].num + " is " + std::to_string(d_shape(b.pads[pi].shape, q.shape)).substr(0, 4) + " mm from " + q.ref + "." + q.num + " (" + b.net_names[q.net] + "), under its class's " + std::to_string(n.clearance).substr(0, 4) + " mm clearance: the placement, not the routing"; }
            }
        }
        for (int L : {LANE, HOP}) if (sc.layer_names[L] == sc.layer_names[0]) st.map[L] = F;   // lanes or hops on the front: one copper with the pads and stubs
        // the back: the logical layer on B.Cu (the hop layer today, the lane layer on the power stack)
        back_L = -1; for (int L : {HOP, LANE}) if (sc.layer_names[L] == "B.Cu" || sc.layer_names[L] == "Bottom Layer") back_L = L;
        for (auto &p : b.pads) {
            if (p.tht) for (int L = 0; L < NLAYERS; ++L) st.add(L, p.shape, p.net);
            else if (p.back) { if (back_L >= 0) st.add(back_L, p.shape, p.net); }   // a surface pad on the back: there only
            else st.add(F, p.shape, p.net);
        }
        front_ways = st.map[HOP] == F || st.map[LANE] == F;
        // a pad with its own larger clearance (a fiducial): the room it keeps, as an obstacle round it
        for (size_t i = 0; i < b.pads.size() && i < sc.pads.size(); ++i) { const PadIn &q = sc.pads[i]; if (q.clearance <= K.CLR) continue;
            double r = std::max(q.w, q.h) / 2 + q.clearance - K.CLR; Shape d = Shape::disk(V(q.x, q.y), r);
            if (q.tht) { for (int L = 0; L < NLAYERS; ++L) st.add(L, d, b.hole_net); } else if (q.back) { int bl = -1; for (int L : {HOP, LANE}) if (sc.layer_names[L] == "B.Cu" || sc.layer_names[L] == "Bottom Layer") bl = L; if (bl >= 0) st.add(bl, d, b.hole_net); } else st.add(F, d, b.hole_net); }
        for (size_t i = 0; i < b.hole_at.size(); ++i)
            for (int L = 0; L < NLAYERS; ++L) st.add(L, Shape::disk(b.hole_at[i], b.hole_d[i] / 2 + K.HOLE_CLR), b.hole_net);
        // a part on the back: its body over the back layer, kept clear of other copper there and of every via
        // (its own pads keep their copper: they are not under the shape's net check, and they reach every layer anyway)
        if (back_L >= 0) for (auto &pp : sc.parts) {
            bool keep = pp.keep_clear == 1 || (pp.keep_clear < 0 && pp.back && o.keep_back_clear);
            if (!keep || pp.courtyard.size() < 3) continue;
            st.add(back_L, Shape::polygon(pp.courtyard), b.hole_net); back_bodies.push_back(pp.courtyard);
        }
        for (auto &ko : sc.keepouts) for (int L = 0; L < NLAYERS; ++L) if (ko.layers & (1 << L)) st.add(L, Shape::polygon(ko.poly), b.hole_net);
        for (auto &cu : sc.copper) {
            int net = cu.net.empty() ? b.nc_net : const_cast<Board &>(b).net_id.count(cu.net) ? b.net_id.at(cu.net) : b.nc_net;
            Shape s = cu.via ? Shape::disk(cu.at, cu.size / 2) : Shape::track(cu.path, cu.width / 2);
            for (int L = 0; L < NLAYERS; ++L) if (cu.layers & (1 << L)) st.add(L, s, net);
        }
        vbb = b.box.grown(3.0);
        vnx = (int)std::ceil((vbb.x1 - vbb.x0) / K.VV) + 1; vny = (int)std::ceil((vbb.y1 - vbb.y0) / K.VV) + 1;
        vgrid.assign((size_t)vnx * vny, {}); rvias.assign((size_t)vnx * vny, {});
        // through-hole pads by via cell: no via is drilled into one (it reaches every layer already) or beside its hole
        tgrid.assign((size_t)vnx * vny, {});
        for (auto &p : b.pads) if (p.tht) { Box bb = p.shape.bb.grown(K.VD / 2 + K.CLR);
            for (double y = bb.y0; y <= bb.y1 + K.VV; y += K.VV) for (double x = bb.x0; x <= bb.x1 + K.VV; x += K.VV) { int c = vcell(V(std::min(x, bb.x1), std::min(y, bb.y1)));
                auto &cl = tgrid[c]; if (std::find(cl.begin(), cl.end(), p.idx) == cl.end()) cl.push_back(p.idx); } }
        has_fan_resv.assign(b.pads.size(), 0); fan_resv.assign(b.pads.size(), V());
        int N = (int)b.net_names.size();
        terms.assign(N, {}); has_terms.assign(N, 0); joined_by_net.assign(N, 0);
        for (auto &m : mk) { auto it = b.net_id.find(m); if (it != b.net_id.end()) marked.insert(it->second); }
        if (!o.tail_ref.empty()) for (auto &p : b.pads) if (p.ref == o.tail_ref && p.net != b.nc_net) tail_nets.insert(p.net);
    }

    bool dbg_net(int net) const { return dbg_name() && bd->net_names[net] == dbg_name(); }
    std::map<int, double> width_override;   // (a trial: a rail planned narrower, to say what width would fit)
    double wid(int net) const { if (!width_override.empty()) { auto it = width_override.find(net); if (it != width_override.end()) return it->second; } return bd->is_rail[net] ? bd->rail_w[net] : K.W; }
    double stub_w(int net, const Pad *p) const { return p ? std::min(wid(net), std::max(K.W, 2 * p->side)) : K.W; }
    const Pad &pad(int i) const { return bd->pads[i]; }

    // -- primitives
    int vcell(V q) const {
        int ix = std::min(vnx - 1, std::max(0, (int)std::floor((q.x - vbb.x0) / K.VV)));
        int iy = std::min(vny - 1, std::max(0, (int)std::floor((q.y - vbb.y0) / K.VV)));
        return iy * vnx + ix;
    }
    bool via_clear(V q, int net) const {
        int c = vcell(q), cx = c % vnx, cy = c / vnx; double lim = K.VV * K.VV - 1e-9;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            int x = cx + dx, y = cy + dy; if (x < 0 || y < 0 || x >= vnx || y >= vny) continue;
            size_t k = (size_t)y * vnx + x;
            for (auto &v : vgrid[k]) if ((v.first.x - q.x) * (v.first.x - q.x) + (v.first.y - q.y) * (v.first.y - q.y) < lim) return false;
            for (auto &v : rvias[k]) if (v.second != net && (v.first.x - q.x) * (v.first.x - q.x) + (v.first.y - q.y) * (v.first.y - q.y) < lim) return false;
        }
        return true;
    }
    bool via_ok_n(V q, int net, const int *own, int nown) const {
        if (!via_clear(q, net)) return false;
        if (!tgrid.empty()) for (int pi : tgrid[vcell(q)]) if (d_pt_shape(q, pad(pi).shape) < K.VD / 2 + K.CLR) return false;
        for (auto &bb : back_bodies) if (pt_in_poly(q, bb)) return false;
        if (!region_ok(q, net)) return false;
        double r = K.VD / 2;
        if (!bd->region.holds_disk(q, r)) return false;
        for (int k = 0; k < nown; ++k) {
            int pi = own[k]; if (pi < 0) continue;
            const Pad &p = pad(pi); double dd = d_pt_shape(q, p.shape);
            if (p.tht) { if (dd < K.VD / 2 + 0.2) return false; }
            else if (dd < K.VD / 2 - 1e-6 && p.mind < 1.5) return false;
            else if (dd > 1e-9 && dd < K.VD / 2 + K.W / 2) return false;   // (a via half over its pad's edge: a neck there; on it or clear of it)
        }
        for (int L = 0; L < NLAYERS; ++L) if (!st.ok_disk(L, q, r, net, K.CLR)) return false;
        return true;
    }
    bool via_ok(V q, int net) const { return via_ok_n(q, net, nullptr, 0); }
    bool via_ok(V q, int net, int pad1) const { return via_ok_n(q, net, &pad1, 1); }
    bool via_ok(V q, int net, const std::vector<int> &own) const { return via_ok_n(q, net, own.data(), (int)own.size()); }
    std::vector<V> hub_centres;   // a lane or hop may not turn at a hub's centre (two arcs meeting at a point: a neck)
    bool trk_ok(int L, const Path &pts, int net, double w = 0) const {
        if (pts.p.empty() || pts.length() < 1e-6) return true;
        if (L != F && !hub_centres.empty()) for (size_t k = 0; k + 1 < pts.p.size(); ++k) for (V hc : hub_centres) if (dist(pts.p[k].b, hc) < 0.05) return false;
        Shape g = Shape::track(pts, (w > 0 ? w : wid(net)) / 2);
        return bd->region.holds(g) && st.ok(L, g, net, K.CLR);
    }
    void add_via(V q, int net, int kind) {
        ViaRec r; r.p = q; r.net = net; r.kind = kind; r.stage = stage; vgrid[vcell(q)].push_back({q, net});
        Shape d = Shape::disk(q, K.VD / 2);
        for (int L = 0; L < NLAYERS; ++L) r.si[L] = st.add(L, d, net);
        vias.push_back(r);
    }
    void add_trk(int L, const Path &pts, int net, double w = 0) {
        if (pts.p.empty() || pts.length() < 1e-6) return;
        if (w <= 0) w = wid(net);
        TrackRec r; r.L = L; r.path = pts; r.net = net; r.w = w; r.stage = stage; r.si = st.add(L, Shape::track(pts, w / 2), net);
        tracks.push_back(r);
    }

    // -- leave a pad along its own axis, then turn with a fillet (field2.leave)
    bool leave(const Pad &p, V q, double R, Path &out, double &r) const {
        V c = p.c(); r = NONE;
        if (p.elong < 1.25) { out = Path::seg(c, q); return true; }
        V ax = p.ax, d = q - c; double dl = dm::hypot(d.x, d.y);
        if (dl < 1e-6) { out = Path::seg(c, q); return true; }
        double sg = dot(ax, d) >= 0 ? 1 : -1;
        double cos_t = std::fabs(dot(ax, d)) / dl;
        if (cos_t > 0.999 && std::fabs(cross(ax, d)) < 0.01) { out = Path::seg(c, q); return true; }
        double th = dm::acos(std::min(1.0, cos_t)); double ext = std::min(std::max(R * dm::tan(th / 2), 0.08), 0.8);
        V E = c + ax * (sg * (p.half + ext));
        if (dm::hypot(q.x - E.x, q.y - E.y) < 0.05) { out = Path::seg(c, q); return true; }
        V e = q - E; double el = dm::hypot(e.x, e.y);
        if (dot(e, ax) * sg / el < dm::cos(dm::radians(100))) return false;
        out = fillet({c, E, q}, R, p.half, r);
        return true;
    }
    bool leave_ok(const Pad &p, V q, int net, double w, Path &out, double &r) const {
        for (double R : {opt->radius, opt->radius / 2, opt->radius / 4}) {
            if (!leave(p, q, R, out, r)) return false;
            if (trk_ok(F, out, net, w)) return true;
        }
        return false;
    }

    // -- step 1: neighbours join on the front (field2.clusters)
    std::vector<std::vector<int>> clusters(int net) {
        const auto &pads = bd->byn[net]; int n = (int)pads.size(); std::vector<int> par(n);
        for (int i = 0; i < n; ++i) par[i] = i;
        auto find = [&](int i) { while (par[i] != i) { par[i] = par[par[i]]; i = par[i]; } return i; };
        if (opt->front_join > 0) {
            std::vector<std::tuple<double, int, int>> pairs;
            for (int i = 0; i < n; ++i) for (int j = i + 1; j < n; ++j) {
                const Pad &a = pad(pads[i]), &b = pad(pads[j]);
                pairs.push_back({dm::hypot(a.x - b.x, a.y - b.y), i, j});
            }
            std::stable_sort(pairs.begin(), pairs.end());
            for (auto &[d, i, j] : pairs) {
                if (d > opt->front_join || find(i) == find(j)) continue;
                if (pad(pads[i]).back || pad(pads[j]).back) continue;   // (a front join joins front pads only)
                const Pad &a = pad(pads[i]), &b = pad(pads[j]); double w = std::min(stub_w(net, &a), stub_w(net, &b));
                Path pts = Path::seg(a.c(), b.c()); bool have_straight = false; Path straight;
                for (int k = 0; k < 2 && !have_straight; ++k) {
                    const Pad &x = k == 0 ? a : b, &y = k == 0 ? b : a;
                    if (x.elong < 1.25 || x.tht) continue;
                    V dd = y.c() - x.c(); double sgn = dot(x.ax, dd) >= 0 ? 1 : -1;
                    V P = x.c(), D = x.ax * (sgn * 4.0);
                    double t0, t1; bool hit = false, any = false; double lo = 1e300, hi = -1e300; double m = w / 2 + 0.01;
                    auto take = [&](bool ok, double a0, double a1) { if (ok) { a0 = std::max(a0, 0.0); a1 = std::min(a1, 1.0); if (a0 <= a1) { lo = std::min(lo, a0); hi = std::max(hi, a1); any = true; } } };
                    if (y.kind == PadIn::CIRCLE) { if (y.r - m > 0) { bool ok = clip_disc(P, D, y.a, y.r - m, t0, t1); take(ok, t0, t1); } }
                    else if (y.kind == PadIn::OVAL) {
                        double rr = y.r - m;
                        if (rr > 0) {
                            bool ok = clip_disc(P, D, y.a, rr, t0, t1); take(ok, t0, t1);
                            ok = clip_disc(P, D, y.b, rr, t0, t1); take(ok, t0, t1);
                            V e = unit(y.b - y.a), nn = perp(e);
                            std::vector<V> rect = {y.a - nn * rr, y.b - nn * rr, y.b + nn * rr, y.a + nn * rr};
                            if (dist(y.a, y.b) > 0) { ok = clip_convex(P, D, rect, t0, t1); take(ok, t0, t1); }
                        }
                    } else if (y.poly.size() == 4) {
                        V C = (y.poly[0] + y.poly[2]) * 0.5; V e1 = unit(y.poly[1] - y.poly[0]), e2 = unit(y.poly[2] - y.poly[1]);
                        double h1 = dist(y.poly[1], y.poly[0]) / 2 - m, h2 = dist(y.poly[2], y.poly[1]) / 2 - m;
                        if (h1 > 0 && h2 > 0) {
                            std::vector<V> core = {C - e1 * h1 - e2 * h2, C + e1 * h1 - e2 * h2, C + e1 * h1 + e2 * h2, C - e1 * h1 + e2 * h2};
                            bool ok = clip_convex(P, D, core, t0, t1); take(ok, t0, t1);
                        }
                    }
                    hit = any;
                    if (hit) {
                        V mpt = P + D * ((lo + hi) / 2);
                        Path cand = Path::seg(x.c(), mpt);
                        if (trk_ok(F, cand, net, w)) { straight = cand; have_straight = true; }
                    }
                }
                if (have_straight) pts = straight;
                else if (a.elong >= 1.25 && !a.tht) { Path pp; double r; if (leave_ok(a, b.c(), net, w, pp, r)) pts = pp; }
                if (trk_ok(F, pts, net, w)) {
                    add_trk(F, pts, net, w); par[find(i)] = find(j);
                    if (bd->is_signal[net]) { joined += 1; joined_by_net[net] += 1; }
                }
            }
        }
        std::vector<int> roots; std::map<int, std::vector<int>> cl;
        for (int i = 0; i < n; ++i) { int r = find(i); if (!cl.count(r)) roots.push_back(r); cl[r].push_back(pads[i]); }
        std::vector<std::vector<int>> out;
        for (int r : roots) out.push_back(cl[r]);
        return out;
    }

    // -- fans (field2.fan_paths, build_fans, plan_fan)
    struct FanPath { V c, ax; Path dense; };
    void fan_cut(const FanPath &fp_, double depth, V &q, Path &pts) const {
        pts.p.clear();
        auto dep = [&](V x) { return dot(x - fp_.c, fp_.ax); };
        for (auto &pr : fp_.dense.p) {
            if (dep(pr.b) >= depth) {
                double lo = 0, hi = 1;
                if (!pr.arc) {
                    double d0 = dep(pr.a), d1 = dep(pr.b); double t = (depth - d0) / std::max(d1 - d0, 1e-9);
                    t = std::max(0.0, std::min(1.0, t)); q = pr.a + (pr.b - pr.a) * t;
                    pts.p.push_back(Prim::line(pr.a, q));
                } else {
                    for (int it = 0; it < 60; ++it) { double m = (lo + hi) / 2; if (dep(pr.at(m)) >= depth) hi = m; else lo = m; }
                    Prim part = Prim::arc_ang(pr.c, pr.r, pr.a0, pr.sw * hi); part.a = pr.a; q = part.b;
                    pts.p.push_back(part);
                }
                return;
            }
            pts.p.push_back(pr);
        }
        q = fp_.dense.end();
    }
    void fan_paths(const std::vector<int> &g, double sg, double s, double slide, std::vector<FanPath> &paths,
                   std::vector<int> &order, double &half, double &Ls) const {
        V ax = pad(g[0]).ax * sg; V tv(-ax.y, ax.x);
        std::vector<double> lat; for (int pi : g) lat.push_back(pad(pi).x * tv.x + pad(pi).y * tv.y);
        order.resize(g.size()); for (size_t i = 0; i < g.size(); ++i) order[i] = (int)i;
        std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return lat[a] < lat[b]; });
        std::vector<double> sl; for (int i : order) sl.push_back(lat[i]);
        std::vector<double> x = isotonic_spread(sl, s);
        std::vector<double> dl(g.size());
        for (size_t k = 0; k < order.size(); ++k) dl[order[k]] = x[k] + slide - lat[order[k]];
        double dmax = 0; for (double v : dl) dmax = std::max(dmax, std::fabs(v));
        double Rf = opt->fan_radius, tn = opt->fan_slope;
        half = 0; for (int pi : g) half = std::max(half, pad(pi).half);
        Ls = dmax / tn + 0.3; double far = half + Ls + 1.9;
        paths.assign(g.size(), {});
        for (int i : order) {
            const Pad &p = pad(g[i]); V c = p.c(); double dd = dl[i];
            auto P = [&](double dep, double lo) { return c + ax * dep + tv * lo; };
            double a0 = half + 0.12;
            std::vector<V> poly = {c, P(a0, 0)};
            if (std::fabs(dd) > 1e-3) poly.push_back(P(a0 + std::max(std::fabs(dd) / tn, 0.5), dd));
            poly.push_back(P(far, dd));
            double r; paths[i] = {c, ax, fillet(poly, Rf, half, r)};
        }
    }

    struct FO { double dep; V q; Path pts; Shape via, trk; };
    bool compat(const FO &A, const FO &B) const {
        if (dm::hypot(A.q.x - B.q.x, A.q.y - B.q.y) < K.VV) return false;
        double g = K.CLR - 1e-9;
        return !closer(A.trk, B.via, g) && !closer(A.via, B.trk, g) && !closer(A.trk, B.trk, g);
    }

    void plan_fan(const std::vector<int> &g, const std::map<int, int> &need) {
        std::vector<std::pair<double, std::tuple<double, double, double>>> dummy;
        struct Best { int fits; double negd; double sg; std::map<int, std::pair<V, Path>> got; std::vector<int> fit; double s, sl; bool set = false; } best;
        std::map<int, std::vector<std::pair<V, Path>>> cands;
        std::vector<std::tuple<double, double, double>> pats;
        std::vector<double> slides = {0.0};
        for (int k = 1; k <= 8; ++k) for (double s2 : {1.0, -1.0}) slides.push_back(k * s2 * 0.125);
        for (double sl : slides) for (double s : {K.SH, K.VV + 0.01}) for (double sg : {1.0, -1.0}) pats.push_back({sg, s, sl});
        for (auto &[sg, s, sl] : pats) {
            std::vector<FanPath> paths; std::vector<int> order; double half, Ls;
            fan_paths(g, sg, s, sl, paths, order, half, Ls);
            std::vector<std::vector<FO>> opts;
            for (int i : order) {
                int net = need.at(g[i]); std::vector<FO> o;
                for (double dep : arange(half + 0.26, half + Ls + 1.8, 0.1)) {
                    V q; Path pts; fan_cut(paths[i], dep, q, pts);
                    if (!trk_ok(F, pts, net, K.W)) break;
                    if (!via_ok(q, net, g[i])) continue;
                    o.push_back({dep, q, pts, Shape::disk(q, K.VD / 2), Shape::track(pts, K.W / 2)});
                }
                opts.push_back(std::move(o));
            }
            // neighbours in the row choose together: a chain, best by (dots set, least depth)
            struct Ent { int si; int cnt; double neg; int back; };
            std::vector<std::vector<Ent>> Vt; Vt.push_back({{-1, 0, 0.0, -2}});
            for (size_t k = 0; k < opts.size(); ++k) {
                const auto &o = opts[k]; const auto &prev = Vt.back(); std::vector<Ent> cur;
                for (int si = -1; si < (int)o.size(); ++si) {
                    bool have = false; Ent bv{si, 0, 0, 0};
                    for (auto &pe : prev) {
                        if (si >= 0 && pe.si >= 0 && !compat(opts[k - 1][pe.si], o[si])) continue;
                        int nc = pe.cnt + (si >= 0); double nn = pe.neg - (si >= 0 ? o[si].dep : 0);
                        if (!have || nc > bv.cnt || (nc == bv.cnt && nn > bv.neg)) { bv = {si, nc, nn, pe.si}; have = true; }
                    }
                    if (have) cur.push_back(bv);
                }
                Vt.push_back(cur);
            }
            const auto &last = Vt.back(); size_t bi = 0;
            for (size_t e = 1; e < last.size(); ++e) if (last[e].cnt > last[bi].cnt || (last[e].cnt == last[bi].cnt && last[e].neg > last[bi].neg)) bi = e;
            int si = last[bi].si; std::vector<int> pick;
            for (size_t k = opts.size(); k >= 1; --k) {
                pick.push_back(si);
                int back = -2;
                for (auto &e : Vt[k]) if (e.si == si) { back = e.back; break; }
                si = back;
            }
            std::reverse(pick.begin(), pick.end());
            std::map<int, std::pair<V, Path>> got; std::vector<int> fit; std::vector<std::pair<int, const FO *>> geo;
            for (size_t k = 0; k < pick.size(); ++k) {
                if (pick[k] < 0) continue;
                int i = order[k]; int net = need.at(g[i]); const FO &A = opts[k][pick[k]];
                bool bad = false;
                for (auto &[n2, B] : geo) if (n2 != net && !compat(A, *B)) { bad = true; break; }
                if (bad) continue;
                geo.push_back({net, &A}); got[i] = {A.q, A.pts}; fit.push_back(i); cands[g[i]].push_back({A.q, A.pts});
            }
            double depth = 0; for (auto &[i, v] : got) depth += dm::hypot(v.first.x - pad(g[i]).x, v.first.y - pad(g[i]).y);
            // python sums in dict insertion order (order of fit); redo in that order for the same rounding
            depth = 0; for (int i : fit) depth += dm::hypot(got[i].first.x - pad(g[i]).x, got[i].first.y - pad(g[i]).y);
            int nf = (int)fit.size(); double negd = -depth - 0.5 * std::fabs(sl);
            // depths within a nanometre count as equal (a pattern and its mirror differ only in rounding): then outward wins
            bool better = !best.set || nf > best.fits || (nf == best.fits && (negd > best.negd + 1e-9 || (std::fabs(negd - best.negd) <= 1e-9 && sg > best.sg)));
            if (better) { best.set = true; best.fits = nf; best.negd = negd; best.sg = sg; best.got = got; best.fit = fit; best.s = s; best.sl = sl; }
        }
        std::set<double> rowset;
        for (int i : best.fit) rowset.insert(round_to(dm::hypot(best.got[i].first.x - pad(g[i]).x, best.got[i].first.y - pad(g[i]).y), 0.1));
        FanGroup fg; fg.ref = pad(g[0]).ref;
        for (int pi : g) { fg.pins.push_back(pad(pi).num); fg.nets.push_back(bd->net_names[need.at(pi)]); }
        fg.sg = best.sg; fg.s = round_to(best.s, 0.001); fg.slide = best.sl; fg.fits = (int)best.fit.size(); fg.depths = (int)rowset.size();
        fan_groups.push_back(fg);
        for (int i : best.fit) {
            int pi = g[i]; int net = need.at(pi); V q = best.got[i].first; const Path &pts = best.got[i].second;
            auto &r = resv[net];
            bool soft = opt->escape_soft && dense(pi) && !(2 * pad(pi).side <= 0.45 && pad(pi).elong >= 1.5);   // (a pin only the escape rule fans)
            if (!soft) {
                r.push_back({F, st.add(F, Shape::track(pts, K.W / 2), net)});
                for (int L = 0; L < NLAYERS; ++L) r.push_back({L, st.add(L, Shape::disk(q, K.VD / 2), net)});
            } else r.push_back({F, st.add(F, Shape::track(pts, K.W / 2), net)});   // its stub kept, its via a place other vias keep off
            rvias[vcell(q)].push_back({q, net});
            has_fan_resv[pi] = 1; fan_resv[pi] = q;
        }
        for (int pi : g) {
            std::set<std::pair<double, double>> seen; std::vector<FanCand> lst;
            for (auto &[q, pts] : cands[pi]) {
                auto k = std::make_pair(dm::pyround(q.x * 1000) / 1000, dm::pyround(q.y * 1000) / 1000);
                if (seen.count(k)) continue;
                seen.insert(k); lst.push_back({q, pts});
            }
            fans[pi] = lst;
        }
    }

    void build_fans(const std::vector<std::pair<int, int>> &need_list) {
        std::map<int, int> need; for (auto &[p, n] : need_list) need[p] = n;
        std::vector<std::tuple<std::string, int, int>> keys; std::map<std::tuple<std::string, int, int>, std::vector<int>> sides;
        for (auto &[pi, net] : need_list) {
            const Pad &p = pad(pi);
            if (p.tht || marked.count(net) || no_fan.count(net) || no_fan_pad.count(pi)) continue;
            if (dense(pi) ? p.elong < 1.25 : (p.elong < 1.5 || 2 * p.side > 0.45)) continue;   // (a dense part: every elongated pin)
            int ang = (int)dm::pymod(dm::pyround(dm::degrees(dm::atan2(p.ax.y, p.ax.x))), 360);
            double proj = (p.x - p.fx) * p.ax.x + (p.y - p.fy) * p.ax.y;
            auto key = std::make_tuple(p.ref, ang, (int)dm::pyround(proj / 0.1));
            if (!sides.count(key)) keys.push_back(key);
            sides[key].push_back(pi);
        }
        for (auto &key : keys) {
            auto ps = sides[key];
            V tv(-pad(ps[0]).ax.y, pad(ps[0]).ax.x);
            std::stable_sort(ps.begin(), ps.end(), [&](int a, int b) { return pad(a).x * tv.x + pad(a).y * tv.y < pad(b).x * tv.x + pad(b).y * tv.y; });
            std::vector<std::vector<int>> groups = {{ps[0]}};
            for (size_t k = 1; k < ps.size(); ++k) {
                const Pad &p = pad(ps[k]), &q = pad(groups.back().back());
                if (std::fabs((p.x - q.x) * tv.x + (p.y - q.y) * tv.y) > 1.3) groups.push_back({ps[k]});
                else groups.back().push_back(ps[k]);
            }
            for (auto &gr : groups) plan_fan(gr, need);
        }
    }

    void release(int net) {
        auto it = resv.find(net);
        if (it != resv.end()) { for (auto &[L, i] : it->second) st.kill(L, i); resv.erase(it); }
        for (auto &lst : rvias) {
            if (lst.empty()) continue;
            lst.erase(std::remove_if(lst.begin(), lst.end(), [&](const std::pair<V, int> &v) { return v.second == net; }), lst.end());
        }
    }

    // -- step 2: dots (field2.dot_cands)
    std::vector<Dot> dot_cands(const std::vector<int> &pads, int net, bool first = false, int nmax = 14, int reach = 26) const {
        std::vector<Dot> out;
        for (int pi : pads) {
            const Pad &p = pad(pi); double w = stub_w(net, &p); V c = p.c();
            auto rd = ring_dot.find(pi); bool ring_ok = false;
            if (rd != ring_dot.end()) for (V q : rd->second) {   // its dot on the ring of dots, first
                Path pts; double rr;
                bool vo = via_ok(q, net, pi), lo = vo && leave_ok(p, q, net, w, pts, rr);
                if (dbg_on()) {
                    fprintf(stderr, "ring dot %s (%.2f,%.2f): via %d leave %d", bd->net_names[net].c_str(), q.x, q.y, (int)vo, (int)lo);
                    if (!vo || !lo) {   // what is in the way: nets of the shapes too near
                        std::set<std::string> by;
                        for (int L = 0; L < NLAYERS; ++L) for (size_t i = 0; i < st.l[st.map[L]].s.size(); ++i) if (st.l[st.map[L]].alive[i] && st.l[st.map[L]].net[i] != net && d_pt_shape(q, st.l[st.map[L]].s[i]) < K.VD / 2 + K.CLR) by.insert(std::to_string(L) + ":" + (st.l[st.map[L]].net[i] >= 0 && st.l[st.map[L]].net[i] < (int)bd->net_names.size() ? bd->net_names[st.l[st.map[L]].net[i]] : "?"));
                        if (!via_clear(q, net)) by.insert("via-grid");
                        if (vo) { Path lp; double r2; bool lv = leave(p, q, opt->radius, lp, r2); by.insert(lv ? "leave-path" : "leave-angle");
                            if (lv) { Shape ts = Shape::track(lp, w / 2); for (size_t i = 0; i < st.l[st.map[F]].s.size(); ++i) if (st.l[st.map[F]].alive[i] && st.l[st.map[F]].net[i] != net && d_shape(ts, st.l[st.map[F]].s[i]) < K.CLR) by.insert("F:" + (st.l[st.map[F]].net[i] >= 0 && st.l[st.map[F]].net[i] < (int)bd->net_names.size() ? bd->net_names[st.l[st.map[F]].net[i]] : "?")); if (!bd->region.holds(ts)) by.insert("edge"); } }
                        for (auto &b : by) fprintf(stderr, " [%s]", b.c_str());
                    }
                    fprintf(stderr, "\n");
                }
                if (lo) { out.push_back({pts.length() - 2.0, q, pi, pts, w}); ring_ok = true; }
            }
            if (ring_ok && !soft_place.count(pi)) continue;   // a pin with its place on the ring uses that place: nobody squats in a neighbour's
            auto fi = fans.find(pi);
            if (fi != fans.end())
                for (auto &fc : fi->second)
                    if (via_ok(fc.q, net, pi) && trk_ok(F, fc.path, net, K.W)) {
                        double bonus = (has_fan_resv[pi] && fan_resv[pi] == fc.q) ? -0.3 : 0.0;
                        out.push_back({fc.path.length() + bonus, fc.q, pi, fc.path, K.W});
                    }
            if (p.mind >= 1.5) {   // a big pad: a via anywhere inside its copper, no track
                double m = K.VD / 2 + 0.02; int got = 0;
                // the pad shrunk by m: its box, and a test
                Box ib; bool ok_inner = false;
                auto inner_has = [&](V q) -> bool {
                    if (p.kind == PadIn::CIRCLE) return dist(q, p.a) < p.r - m;
                    if (p.kind == PadIn::OVAL) return d_pt_seg(q, p.a, p.b) < p.r - m;
                    if (!pt_in_poly(q, p.poly)) return false;
                    double d = 1e300; for (size_t i = 0; i < p.poly.size(); ++i) d = std::min(d, d_pt_seg(q, p.poly[i], p.poly[(i + 1) % p.poly.size()]));
                    return d > m;
                };
                if (p.kind == PadIn::CIRCLE) { if (p.r - m > 0) { ib.add(p.a - V(p.r - m, p.r - m)); ib.add(p.a + V(p.r - m, p.r - m)); ok_inner = true; } }
                else if (p.kind == PadIn::OVAL) { if (p.r - m > 0) { ib.add(p.a); ib.add(p.b); ib = ib.grown(p.r - m); ok_inner = true; } }
                else if (p.poly.size() == 4) {
                    V C = (p.poly[0] + p.poly[2]) * 0.5; V e1 = unit(p.poly[1] - p.poly[0]), e2 = unit(p.poly[2] - p.poly[1]);
                    double h1 = dist(p.poly[1], p.poly[0]) / 2 - m, h2 = dist(p.poly[2], p.poly[1]) / 2 - m;
                    if (h1 > 0 && h2 > 0) { for (double s1 : {-1.0, 1.0}) for (double s2 : {-1.0, 1.0}) ib.add(C + e1 * (h1 * s1) + e2 * (h2 * s2)); ok_inner = true; }
                }
                if (ok_inner) {
                    std::vector<V> spots;
                    for (double x : arange(ib.x0, ib.x1 + 1e-6, 0.3)) for (double y : arange(ib.y0, ib.y1 + 1e-6, 0.3)) spots.push_back(V(x, y));
                    std::stable_sort(spots.begin(), spots.end(), [&](V a, V b) { return dm::hypot(a.x - c.x, a.y - c.y) < dm::hypot(b.x - c.x, b.y - c.y); });
                    spots.insert(spots.begin(), c);
                    for (V q : spots) {
                        if (inner_has(q) && via_ok(q, net, pi)) {
                            out.push_back({0.0, q, pi, Path::seg(q, q), w}); got += 1;
                            if (got >= 2) break;
                        }
                    }
                }
            }
            double base = dm::atan2(p.ax.y, p.ax.x);
            double r0 = (p.elong >= 1.25 ? p.half : std::max(p.w, p.h) / 2) + K.VD / 2 + 0.05;
            for (int k = 0; k < 16; ++k) {
                double a = base + k * 2 * dm::PI / 16, last = -9; int got = 0;
                V dir = polar(a);
                for (int i = 0; i < reach; ++i) {
                    double r = r0 + 0.1 * i;
                    if (r - last < 0.6 - 1e-9) continue;
                    V q(c.x + r * dir.x, c.y + r * dir.y);
                    if (!via_ok(q, net, pi)) continue;
                    Path pts; double rr;
                    if (!leave_ok(p, q, net, w, pts, rr)) {
                        if (!trk_ok(F, Path::seg(c, q), net, w)) break;
                        continue;
                    }
                    out.push_back({pts.length() + 0.4 * (rr != NONE && rr < 0.1), q, pi, pts, w}); last = r; got += 1;
                    if (first || got == 2) break;
                }
            }
        }
        if (!esc_pad.empty()) {   // a pin nearer a hub's centre than its escape ring leaves on the front to beyond it
            std::vector<Dot> keep; for (auto &d : out) { auto e = esc_pad.find(d.pad); if (e == esc_pad.end() || dist(d.q, e->second.first) >= e->second.second) keep.push_back(d); }
            out.swap(keep);
        }
        if (hints && hint_bonus > 0) { auto h = hints->find(net); if (h != hints->end()) for (auto &d : out) for (V q : h->second.dots) if (dist(q, d.q) < 1e-6) { d.cost -= hint_bonus; break; } }
        if (eg_on && eg.net == net && !out.empty()) {   // the dots that leave the other pads their sites
            std::vector<Dot> keep2; for (auto &d : out) if (eg_allows(d.q)) keep2.push_back(d);
            if (!keep2.empty()) out.swap(keep2);
        }
        std::stable_sort(out.begin(), out.end(), [](const Dot &a, const Dot &b) { return a.cost < b.cost; });
        size_t keep = first ? 1 : (size_t)nmax;
        if (out.size() > keep) out.resize(keep);
        return out;
    }

    bool place_dot(const std::vector<int> &pads, int net, int kind) {
        auto c = dot_cands(pads, net, true);
        if (c.empty()) c = dot_cands(pads, net, true, 14, 60);
        release(net);
        if (c.empty()) return false;
        if (c[0].path.length() > 1e-6) add_trk(F, c[0].path, net, c[0].w);
        add_via(c[0].q, net, kind);
        return true;
    }

    void fanout() {
        find_dense();
        const int ALL = 7; std::vector<std::pair<int, int>> need;
        auto add_need = [&](int pi, int net) { for (auto &x : need) if (x.first == pi) { x.second = net; return; } need.push_back({pi, net}); };
        std::vector<int> nets = bd->signal; for (int n : bd->power) nets.push_back(n);
        for (int net : nets) {
            if (marked.count(net)) continue;
            auto cls = clusters(net); bool sig = bd->is_signal[net];
            if (sig) { has_terms[net] = 1; terms[net].clear(); term_order.push_back(net); }
            for (auto &c : cls) {
                std::vector<int> tht; for (int pi : c) if (pad(pi).tht) tht.push_back(pi);
                std::vector<int> bk; for (int pi : c) if (pad(pi).back) bk.push_back(pi);
                if (tht.empty() && !bk.empty() && back_L >= 0) {   // surface pads on the back: reached on the back layer
                    if (sig) { Term t; for (int pi : bk) { Access a; a.xy = pad(pi).c(); a.on = 1 << back_L; a.pad = pi; t.acc.push_back(a); } t.pads = c; terms[net].push_back(t); }
                    else for (int pi : bk) nodot.push_back({net, pi});   // (a back ground pad: the maze finds its via on the back)
                    continue;
                }
                if (sig && cls.size() < 2) continue;
                if (!tht.empty()) {
                    if (sig) {
                        Term t; for (int pi : tht) { Access a; a.xy = pad(pi).c(); a.on = ALL; t.acc.push_back(a); }
                        t.pads = c; terms[net].push_back(t);
                    }
                    continue;
                }
                if (!sig) { power_want.push_back({net, c}); if (c.size() == 1) add_need(c[0], net); else for (int pi : c) if (dense(pi)) add_need(pi, net); continue; }
                Term t; t.pads = c; t.smd = true;
                if (opt->front_hops) for (int pi : c) { Access a; a.xy = pad(pi).c(); a.on = 1 << F; a.pad = pi; t.acc.push_back(a); }
                terms[net].push_back(t);
                if (c.size() == 1) add_need(c[0], net); else for (int pi : c) if (dense(pi)) add_need(pi, net);
            }
        }
        if (opt->fan) build_fans(need);
    }
    // dense parts: a part with four or more pads whose pins are nearer each other than a via and its clearances and
    // a little: their escapes are allocated together, every pin's (signal, rail, ground), before any lane is planned
    std::set<std::string> dense_refs;
    void find_dense() {
        dense_refs.clear();
        std::map<std::string, std::vector<int>> by;
        for (auto &p : bd->pads) if (p.net >= 0 && p.net != bd->nc_net && !bd->byn[p.net].empty()) by[p.ref].push_back(p.idx);
        for (auto &[ref, ps] : by) {
            if (ps.size() < 4) continue;
            double m = 1e300; for (size_t i = 0; i < ps.size(); ++i) for (size_t j = i + 1; j < ps.size(); ++j) m = std::min(m, dist(pad(ps[i]).c(), pad(ps[j]).c()));
            if (m < K.VV + 0.35) dense_refs.insert(ref);
        }
    }
    bool dense(int pi) const {
        if (!opt->escape || !dense_refs.count(pad(pi).ref)) return false;
        int n = pad(pi).net; return opt->escape_all || (n >= 0 && !bd->is_true_signal[n]);   // (else rails and ground only: planned last)
    }
    void reserve_ground(const std::set<int> *only = nullptr) {   // a ground pad's dot kept free while the signals plan
        for (auto &[net, c] : power_want) {
            if (only) { bool in = false; for (int pi : c) if (only->count(pi)) in = true; if (!in) continue; }
            bool fanned = false; for (int pi : c) if (fans.count(pi)) fanned = true;
            if (fanned) continue;
            auto cc = dot_cands(c, net, true);
            if (cc.empty()) continue;
            auto &r = resv[net];
            if (cc[0].path.length() > 1e-6) r.push_back({F, st.add(F, Shape::track(cc[0].path, cc[0].w / 2), net)});
            for (int L = 0; L < NLAYERS; ++L) r.push_back({L, st.add(L, Shape::disk(cc[0].q, K.VD / 2), net)});
            rvias[vcell(cc[0].q)].push_back({cc[0].q, net});
        }
    }
    // a net's dots from a plan where it routed, kept free (a via's disk on every layer) for it while the nets
    // before it plan; a dot that no longer fits is skipped (in the order given)
    int reserve_dots(const std::vector<int> &order, const std::map<int, std::vector<V>> &mem) {
        int n = 0;
        for (int net : order) { auto it = mem.find(net); if (it == mem.end()) continue;
            for (V q : it->second) { if (!via_ok(q, net)) continue;
                auto &r = resv[net]; for (int L = 0; L < NLAYERS; ++L) r.push_back({L, st.add(L, Shape::disk(q, K.VD / 2), net)});
                rvias[vcell(q)].push_back({q, net}); ++n; } }
        return n;
    }
    void power() {
        auto pw = power_want;
        std::stable_sort(pw.begin(), pw.end(), [&](const auto &a, const auto &b) {
            double ma = 1e300, mb = 1e300; for (int pi : a.second) ma = std::min(ma, pad(pi).mind); for (int pi : b.second) mb = std::min(mb, pad(pi).mind);
            return ma < mb;
        });
        for (auto &[net, c] : pw) { if (placed_first.count(c[0])) continue; if (!place_dot(c, net, 2)) nodot.push_back({net, c[0]}); }
        // a ground pad with no room for a via of its own: a front track to the nearest of its net's vias or
        // through-hole pads that one fits to (a straight, or out along the pad's axis and turned)
        if (opt->ground_front) {
            std::vector<std::tuple<int, int>> still;
            for (auto &[net, pi] : nodot) if (!ground_front(net, pi)) still.push_back({net, pi}); else ground_fronted += 1;
            nodot = still;
        }
    }
    int ground_fronted = 0;
    bool ground_front(int net, int pi0) {
        std::vector<int> c; for (auto &[n2, cc] : power_want) if (n2 == net && std::find(cc.begin(), cc.end(), pi0) != cc.end()) c = cc;
        if (c.empty()) c = {pi0};
        std::vector<std::pair<double, V>> tg;
        for (auto &v : vias) if (v.net == net) tg.push_back({0, v.p});
        for (int pj : bd->byn[net]) if (pad(pj).tht) tg.push_back({0, pad(pj).c()});
        for (int pi : c) {
            const Pad &p = pad(pi); double w = stub_w(net, &p);
            for (auto &t : tg) t.first = dist(t.second, p.c());
            std::stable_sort(tg.begin(), tg.end(), [](const std::pair<double, V> &a, const std::pair<double, V> &b) { return a.first < b.first; });
            for (auto &[d, q] : tg) {
                if (d > opt->ground_front_reach) break;
                Path pts; double rr;
                if (leave_ok(p, q, net, w, pts, rr)) { add_trk(F, pts, net, w); return true; }
                Path st2 = Path::seg(p.c(), q);
                if (trk_ok(F, st2, net, w)) { add_trk(F, st2, net, w); return true; }
            }
        }
        return false;
    }

    // -- step 3: the plan
    // the planner's two views of the grid: spines on lanes with hops across (sw false), or spines on hops with
    // lanes across (sw true).  a is along the spine, b across it.
    struct View {
        const Grid *g; bool sw;
        void ab(double u, double v, double &a, double &b) const { if (sw) { a = v; b = u; } else { a = u; b = v; } }
        bool pt(double a, double b, V &p) const { return sw ? g->inv(b, a, p) : g->inv(a, b, p); }
        double col(double a, double b) const { return sw ? a : g->col(a, b); }   // where on the spine's line
        bool hopseg(double u, double v0, double v1, Path &o) const {
            V p0, p1; if (!g->inv(u, v0, p0) || !g->inv(u, v1, p1)) return false; o = Path::seg(p0, p1); return true;
        }
        bool along(double c0, double c1, double b, Path &o) const { return sw ? hopseg(b, c0, c1, o) : g->lane(c0, c1, b, o); }
        bool jog(double a, double a2, double b, Path &o) const { return sw ? hopseg(b, a, a2, o) : g->jog(a, a2, b, o); }
        // from an access at (a, b0) across to the spine's line at b1 (the access point replaces the start)
        bool across(V from, double a, double b0, double b1, Path &o) const {
            if (sw) return g->lane_short(g->col(b0, a), g->col(b1, a), a, o);
            if (g->hop_from_access()) { V p1; if (!g->inv(a, b1, p1)) return false; o = Path::seg(from, p1); return true; }
            return hopseg(a, b0, b1, o);
        }
    };

    std::vector<Access> tree_access(int net) const {
        std::vector<Access> acc;
        for (auto &v : vias) if (v.net == net) { Access a; a.xy = v.p; a.on = 7; acc.push_back(a); }
        for (auto &t : tracks) {
            if (t.net != net || t.L == F) continue;
            double L = t.path.length();
            for (double s : arange(0.4, L - 0.39, 0.5)) { Access a; a.xy = t.path.at_len(s); a.on = 1 << t.L; acc.push_back(a); }
        }
        return acc;
    }

    void refresh_use(Term &t, int net) const {
        t.use = t.acc; t.dots.clear();
        if (t.smd) {
            {   // a dense part's pin may escape on the front past its neighbours' dots (further out, more candidates)
                bool dp = false; if (opt->front_escape > 0) for (int pi : t.pads) if (dense_refs.count(pad(pi).ref)) dp = true;
                t.dots = dp ? dot_cands(t.pads, net, false, 20, opt->front_escape) : dot_cands(t.pads, net);
            }
            if (!hub_spoke.empty()) {   // a pin whose place on the ring is free starts there: not from its pad on the front
                std::set<int> placed;
                for (auto &d : t.dots) { auto rd = ring_dot.find(d.pad); if (rd != ring_dot.end()) for (V q : rd->second) if (dist(q, d.q) < 1e-9) placed.insert(d.pad); }
                for (int sp : soft_place) placed.erase(sp);
                if (!placed.empty()) t.use.erase(std::remove_if(t.use.begin(), t.use.end(), [&](const Access &a) { return a.pad >= 0 && placed.count(a.pad); }), t.use.end());
            }
            for (size_t i = 0; i < t.dots.size(); ++i) { Access a; a.xy = t.dots[i].q; a.on = 7; a.dot = (int)i; t.use.push_back(a); }
        }
        for (auto &a : t.use) g->fwd(a.xy, a.u, a.v);
    }

    int plan_net(int net) {
        auto pi = pins.find(net);
        if (pi != pins.end()) {   // a band net: its spine is its own pinned lane
            const Grid *g0 = g; g = pi->second; pin_mode = true;
            int got = plan_net_(net);
            g = g0; pin_mode = false; return got;
        }
        return plan_net_(net);
    }
    int plan_net_(int net) {
        auto &T = terms[net];
        for (auto &t : T) refresh_use(t, net);
        std::vector<Term *> live; for (auto &t : T) if (!t.use.empty()) live.push_back(&t);
        int got = 0;
        if (live.size() >= 2) {
            std::vector<Term *> r = spine(net, live, nullptr);
            if (!r.empty()) {
                std::vector<Term *> doneT = r; got = (int)r.size() - 1; int nb = 0;
                while (opt->tree && doneT.size() < live.size() && nb < 8) {
                    std::vector<Term *> rest;
                    for (Term *t : live) if (std::find(doneT.begin(), doneT.end(), t) == doneT.end()) rest.push_back(t);
                    for (Term *t : rest) refresh_use(*t, net);
                    std::vector<Term *> rest2; for (Term *t : rest) if (!t->use.empty()) rest2.push_back(t);
                    Term T0; T0.use = tree_access(net); T0.tree = true;
                    for (auto &a : T0.use) g->fwd(a.xy, a.u, a.v);
                    if (rest2.empty() || T0.use.empty()) break;
                    std::vector<Term *> all = {&T0}; for (Term *t : rest2) all.push_back(t);
                    auto r2 = spine(net, all, &T0);
                    if (r2.empty()) break;
                    for (Term *t : r2) if (t != &T0) { doneT.push_back(t); got += 1; }
                    nb += 1; trees[net] = nb;
                }
            }
        }
        release(net);
        return got;
    }

    std::vector<Term *> spine(int net, std::vector<Term *> &terms_, Term *must) {
        double w = wid(net); double per = g->periodic;
        if (per > 0) {
            std::vector<double> us; for (Term *t : terms_) us.push_back(dm::pymod(t->use[0].u, per));
            std::stable_sort(us.begin(), us.end());
            size_t n = us.size(); size_t bi = 0; double bg = -1;
            for (size_t i = 0; i < n; ++i) {
                double gp = dm::pymod(us[(i + 1) % n] - us[i], per); if (gp == 0) gp = per;
                if (gp > bg) { bg = gp; bi = i; }
            }
            double ref = us[bi] + bg / 2;
            for (Term *t : terms_) for (auto &a : t->use) a.u = ref + dm::pymod(a.u - ref, per);
        }
        jmemo.clear(); hmemo.clear(); smemo.clear();
        const double vmin = ch && ch->has_vmin ? ch->vmin * ch->scale : -1e300; const double lmin = g->lane_min();
        struct BestS { int n = 0; double cost = 0, vt = 0; std::vector<Att> att; Path pts; bool sw = false; int TL = 0; bool set = false; } best;
        std::vector<bool> sws = {false}; if (opt->either && !pin_mode) sws.push_back(true);
        for (bool sw : sws) {
            // a field: spines on hops only when spines on lanes did not reach every terminal (the swapped view builds
            // a lane at every access's own level, two thirds of a field's planning time)
            // quick: a field, or a warm re-plan while dragging
            bool quick = (!ch || hint_bonus > 0 || quick_rounds) && !full_search;
            if (sw && quick && opt->lazy_either && best.set && best.n == (int)terms_.size()) break;
            // a field's tree branch: spines on hops only when no spine on a lane joined it at all (its accesses along
            // the tree's copper each want a lane of their own level in this view: most of a big rail's time); a
            // terminal across a band needs it, since no lane crosses the band
            if (sw && quick && opt->lazy_either && must && best.set) break;
            View vw{g, sw}; int TL = sw ? HOP : LANE, HL = sw ? LANE : HOP;
            for (Term *t : terms_) for (auto &a : t->use) vw.ab(a.u, a.v, a.a, a.b);
            std::vector<double> bs; double bmin = 1e300, bmax = -1e300;
            for (Term *t : terms_) for (auto &a : t->use) { bs.push_back(a.b); bmin = std::min(bmin, a.b); bmax = std::max(bmax, a.b); }
            std::vector<double> cv; if (!pin_mode) for (double b : bs) cv.push_back(round4(b));
            // (lanes tried 0.75 pitch apart on the board: in a weak shape's well, where every terminal of the net is, the
            // level climbs faster and the step in level with it)
            double lr = 1e300; if (!sw && !ch) for (Term *t : terms_) for (auto &a : t->use) lr = std::min(lr, g->rate_at(a.xy));
            if (!(lr < 1e300) || lr < 1) lr = 1;
            if (pin_mode) cv.push_back(0.0);
            else if (ch || !sw) for (double x : arange(bmin - 2.0 * lr + phase * lr, bmax + 2.0 * lr, K.PITCH * 0.75 * lr)) cv.push_back(x);
            else {   // a field's hop coordinates run round every shape: only between hops that are near each other
                std::vector<double> sb = bs; std::stable_sort(sb.begin(), sb.end());
                size_t i0 = 0;
                for (size_t i = 1; i <= sb.size(); ++i) if (i == sb.size() || sb[i] - sb[i - 1] > 20.0) {
                    for (double x : arange(sb[i0] - 2.0 + phase, sb[i - 1] + 2.0, K.PITCH * 0.75)) cv.push_back(x);
                    i0 = i;
                }
            }
            std::stable_sort(cv.begin(), cv.end()); cv.erase(std::unique(cv.begin(), cv.end()), cv.end());
            auto lbf = [&](double v) { double s = 0; for (Term *t : terms_) { double m = 1e300; for (auto &a : t->use) m = std::min(m, std::fabs(a.b - v)); s += m; } return s; };
            std::vector<std::pair<double, double>> cands; for (double v : cv) cands.push_back({lbf(v), v});
            std::stable_sort(cands.begin(), cands.end());
            // warm start: the net's lane from before is tried first (it sets the bar the rest must beat)
            double hint_vt = 0; bool has_hint = false;
            if (!pin_mode && must == nullptr && hints) { auto h = hints->find(net); if (h != hints->end() && h->second.sw == sw) { has_hint = true; hint_vt = h->second.vt; cands.insert(cands.begin(), {lbf(hint_vt), hint_vt}); } }
            for (size_t ci = 0; ci < cands.size(); ++ci) {
                double lb = cands[ci].first, vt = cands[ci].second;
                bool is_hint = has_hint && ci == 0;
                if (has_hint && ci > 0 && vt == hint_vt) continue;
                // a field: once a spine is found, a budget of lanes tried (by count: deterministic)
                if (quick && opt->spine_budget > 0 && best.set && (int)ci >= opt->spine_budget) break;
                if (per > 0 && !sw && vt < 0.6) continue;
                if (ch && ch->has_vmin && !sw && vt < vmin) continue;
                if (!sw && std::fabs(vt) < lmin) continue;
                if (best.set && best.n == (int)terms_.size() && lb > best.cost) break;
                std::vector<Att> att; int nt = (int)terms_.size(); bool hopeless = false;
                int need = std::max(2, best.set ? best.n : 0);
                for (int ti = 0; ti < nt; ++ti) {
                    // this lane is skipped below unless `need` terminals attach: stop as soon as they cannot
                    if ((int)att.size() + (nt - ti) < need) { hopeless = true; break; }
                    if (must && ti > 0 && terms_[0] == must && att.empty()) { hopeless = true; break; }   // the tree must attach
                    Att o; if (attach(net, *terms_[ti], vt, vw, TL, HL, o)) { o.t = ti; att.push_back(std::move(o)); }
                }
                if (dbg_net(net)) { fprintf(stderr, "net %s sw %d vt %.3f: %zu of %d attach%s terms", bd->net_names[net].c_str(), (int)sw, vt, att.size(), nt, hopeless ? " (hopeless)" : ""); for (auto &o : att) fprintf(stderr, " %d", o.t); fprintf(stderr, " | uses"); for (int ti = 0; ti < nt; ++ti) fprintf(stderr, " %zu", terms_[ti]->use.size()); fprintf(stderr, "\n"); }
                if (pin_mode && dbg_on()) { fprintf(stderr, "pinned %s vt %g: %zu of %d attach%s\n", bd->net_names[net].c_str(), vt, att.size(), nt, hopeless ? " (hopeless)" : ""); for (int ti = 0; ti < nt; ++ti) { fprintf(stderr, "   term %d: %zu accesses", ti, terms_[ti]->use.size()); for (auto &a : terms_[ti]->use) fprintf(stderr, " (%.2f,%.2f u%.2f v%.2f on%d)", a.xy.x, a.xy.y, a.u, a.v, a.on); fprintf(stderr, "\n"); } }
                if (hopeless) continue;
                bool has_must = must == nullptr; if (must) for (auto &o : att) if (terms_[o.t] == must) has_must = true;
                if (!has_must) continue;
                if (att.size() < 2 || (best.set && (int)att.size() < best.n)) continue;
                // attachments chosen apart may put vias too close: keep the cheaper (and the tree's)
                std::stable_sort(att.begin(), att.end(), [&](const Att &a, const Att &b) {
                    bool am = terms_[a.t] != must, bm = terms_[b.t] != must;
                    if (am != bm) return am < bm;
                    return a.cost < b.cost;
                });
                std::vector<Att> keep;
                for (auto &o : att) {
                    bool ok = true;
                    for (auto &k : keep) { for (V a : k.vias) { for (V b : o.vias) if (dm::hypot(a.x - b.x, a.y - b.y) < K.VV) { ok = false; break; } if (!ok) break; } if (!ok) break; }
                    if (ok) keep.push_back(o);
                }
                att = std::move(keep);
                if (att.size() < 2 || (best.set && (int)att.size() < best.n)) continue;
                {   // where on the spine's line each attachment lands (found now: only for lanes worth trying)
                    std::vector<Att> ok;
                    for (auto &o : att) { o.col = vw.col(o.cu, vt); if (o.col == o.col) ok.push_back(std::move(o)); }
                    att.swap(ok);
                    if (att.size() < 2 || (best.set && (int)att.size() < best.n)) continue;
                }
                if (!sw && !ch) { std::vector<double> cs; for (auto &o : att) cs.push_back(o.col); g->unwrap(cs, vt); for (size_t i = 0; i < att.size(); ++i) att[i].col = cs[i]; }
                std::stable_sort(att.begin(), att.end(), [](const Att &a, const Att &b) { return a.col < b.col; });
                // the lane between neighbouring attachments, piece by piece; a blocked piece splits the spine
                std::vector<std::vector<int>> runs = {{0}}; std::vector<std::vector<Path>> segs = {{}};
                for (size_t i = 0; i + 1 < att.size(); ++i) {
                    Path seg; bool sok = vw.along(att[i].col, att[i + 1].col, vt, seg);
                    if (sok) { pin_start(seg, att[i].P); pin_end(seg, att[i + 1].P); }
                    if (pin_mode && sok && dbg_on() && !trk_ok(TL, seg, net, w)) for (auto &q : seg.p) if (!trk_ok(TL, Path{{q}}, net, w)) { fprintf(stderr, "   blocked at (%.2f,%.2f)-(%.2f,%.2f) arc %d", q.a.x, q.a.y, q.b.x, q.b.y, (int)q.arc); Shape ts = Shape::track(Path{{q}}, w / 2); for (size_t k = 0; k < st.l[st.map[TL]].s.size(); ++k) if (st.l[st.map[TL]].alive[k] && st.l[st.map[TL]].net[k] != net && d_shape(ts, st.l[st.map[TL]].s[k]) < K.CLR) fprintf(stderr, " [%s]", st.l[st.map[TL]].net[k] >= 0 && st.l[st.map[TL]].net[k] < (int)bd->net_names.size() ? bd->net_names[st.l[st.map[TL]].net[k]].c_str() : "?"); if (!bd->region.holds(ts)) fprintf(stderr, " [edge]"); fprintf(stderr, "\n"); break; }
                    if (dbg_net(net)) {
                        std::set<std::string> by; if (sok) { Shape ts = Shape::track(seg, w / 2); for (size_t k = 0; k < st.l[st.map[TL]].s.size(); ++k) if (st.l[st.map[TL]].alive[k] && st.l[st.map[TL]].net[k] != net && d_shape(ts, st.l[st.map[TL]].s[k]) < K.CLR) by.insert(st.l[st.map[TL]].net[k] >= 0 && st.l[st.map[TL]].net[k] < (int)bd->net_names.size() ? bd->net_names[st.l[st.map[TL]].net[k]] : "?"); if (!bd->region.holds(ts)) by.insert("edge"); }
                        fprintf(stderr, "   seg %zu sok %d len %.2f:", i, (int)sok, sok ? seg.length() : 0.0); for (auto &b : by) fprintf(stderr, " [%s]", b.c_str()); fprintf(stderr, "\n"); }
                    if (sok && trk_ok(TL, seg, net, w)) { runs.back().push_back((int)i + 1); segs.back().push_back(seg); }
                    else { runs.push_back({(int)i + 1}); segs.push_back({}); }
                }
                int bi = -1;
                for (size_t k = 0; k < runs.size(); ++k) {
                    if (runs[k].size() < 2) continue;
                    if (must) { bool hm = false; for (int i : runs[k]) if (terms_[att[i].t] == must) hm = true; if (!hm) continue; }
                    if (bi < 0 || runs[k].size() > runs[bi].size()) bi = (int)k;
                }
                if (bi < 0) continue;
                if (best.set && (int)runs[bi].size() < best.n) continue;
                std::vector<Att> sel; for (int i : runs[bi]) sel.push_back(att[i]);
                Path pts; for (auto &sg : segs[bi]) pts.append(sg);
                if (pts.p.empty()) pts = Path::seg(sel[0].P, sel[0].P);
                double cost = pts.length(); for (auto &o : sel) cost += o.cost;
                if (hist && !hist->empty()) cost += hist_cost(pts, TL);   // (history: room that left nets out before costs more)
                if (is_hint) cost -= hint_bonus;   // (steadiness: the lane it had is kept unless another is clearly better)
                if (opt->tail_bias != 0 && !sw && ch && ch->kind == Chart::KEYHOLE && tail_nets.count(net)) {
                    double cap = ch->cap * ch->scale, c0 = sel.front().col, c1 = sel.back().col;
                    double tl = std::max(0.0, c1 - std::max(c0, cap)) + std::max(0.0, std::min(c1, -cap) - c0);
                    cost -= opt->tail_bias * tl;
                }
                int n = (int)sel.size();
                if (!best.set || n > best.n || (n == best.n && cost < best.cost)) {
                    best.set = true; best.n = n; best.cost = cost; best.vt = vt; best.att = sel; best.pts = pts; best.sw = sw; best.TL = TL;
                }
            }
        }
        if (!best.set) return {};
        add_trk(best.TL, best.pts, net, w);
        lanes.push_back({net, best.sw, best.vt, best.att.front().col, best.att.back().col});
        for (auto &o : best.att) {
            if (o.dot >= 0) { const Dot &d = terms_[o.t]->dots[o.dot]; add_trk(F, d.path, net, d.w); add_via(d.q, net, 0); }
            for (auto &[L, p, ww] : o.trk) add_trk(L, p, net, ww);
            for (V q : o.corners) add_via(q, net, 1);
            if (o.has_r && o.r != NONE) corner_r.push_back(o.r);
        }
        auto &lg = netlog[net];
        if (lg.spines == 0) { lg.v = best.vt; lg.of = (int)terms[net].size(); lg.sw = best.sw; }
        lg.att += best.n - (must ? 1 : 0); lg.spines += 1;
        for (auto &o : best.att) if (o.corners.size() > 1) lg.dog += 1;
        std::vector<Term *> out; for (auto &o : best.att) out.push_back(terms_[o.t]);
        return out;
    }

    bool attach(int net, const Term &t, double vt, const View &vw, int TL, int HL, Att &best) const {
        bool have = false; double w = wid(net);
        std::vector<int> tht; for (int pi : t.pads) if (pad(pi).tht) tht.push_back(pi);
        for (const Access &a : t.use) {
            double u = a.a, v = a.b; const Dot *d = a.dot >= 0 ? &t.dots[a.dot] : nullptr;
            double c0 = d ? d->cost + K.VIA_COST : 0.0; std::vector<V> dv; if (d) dv.push_back(d->q);
            auto apart = [&](V q) { return !d || dist(q, d->q) >= K.VD - 1e-9; };   // (a corner via a drill and the 0.25 mm hole-to-hole rule from its own dot)
            if (have && c0 + std::fabs(v - vt) >= best.cost) continue;
            if (std::fabs(v - vt) < 1e-6) {
                if (a.on & (1 << TL)) { { best = Att(); best.cu = u; best.P = a.xy; best.vias = dv; best.cost = c0; best.dot = a.dot; have = true; } }
                continue;
            }
            int bits = 0; for (int L = 0; L < 3; ++L) if (a.on & (1 << L)) ++bits;
            if (std::fabs(v - vt) < K.VV + 0.05 && bits > 1) continue;
            int H = (a.on & (1 << HL)) ? HL : ((opt->front_hops && (a.on & (1 << F))) ? F : -1);
            V P;
            if (pin_mode && H == HL && (a.on & (1 << HL))) {   // a band net: a spoke straight out from its hub's centre to its lane
                auto ph = pin_hub.find(net);
                if (ph != pin_hub.end()) {
                    V d = a.xy - ph->second; double dl = norm(d);
                    if (dl > 1e-6) {
                        Prim ray = Prim::line(a.xy, a.xy + d * (60.0 / dl)); double bt = 1e300; V X; double xs = 0;
                        const Curve &cv = g->chart->cv;
                        for (size_t i = 0; i < cv.pc.size(); ++i) {
                            std::vector<V> xx; if (cv.pc[i].arc) { if (d_pt_arc(a.xy, cv.pc[i]) > 60) continue; }
                            spoke_x(ray, cv.pc[i], xx);
                            for (V x : xx) { double t = dot(x - a.xy, d) / dl; if (t > 0.3 && t < bt) { bt = t; X = x; double s0 = cv.s0[i], L = cv.pc[i].length(); xs = s0 + L * std::max(0.0, std::min(1.0, cv.pc[i].arc ? std::fabs(dm::pymod((dm::atan2(x.y - cv.pc[i].c.y, x.x - cv.pc[i].c.x) - cv.pc[i].a0) * (cv.pc[i].sw >= 0 ? 1 : -1), dm::TWO_PI)) / std::fabs(cv.pc[i].sw) : dist(x, cv.pc[i].a) / std::max(L, 1e-12))); } }
                        }
                        if (bt < 1e300 && (!have || c0 + bt + K.VIA_COST < best.cost)) {
                            Path sp = Path::seg(a.xy, X); std::vector<int> own = a.pad >= 0 ? std::vector<int>{a.pad} : tht;
                            if (via_ok(X, net, own) && apart(X) && trk_ok(HL, sp, net, w)) {
                                best = Att(); best.cu = xs; best.P = X; best.vias = dv; best.vias.push_back(X); best.corners = {X};
                                best.trk.push_back({HL, sp, w}); best.cost = c0 + bt + K.VIA_COST; best.dot = a.dot; have = true;
                            }
                        }
                    }
                }
            }
            // a gathered pin's dot on the shared ring hops on its spoke alone: a hop square to its own lane would cross
            // its neighbours' spokes
            if (pin_mode && d && !hub_spoke.empty() && pin_hub.count(net) && ring_dot.count(d->pad)) continue;
            if (!pin_mode && !vw.sw && d && !hub_spoke.empty() && (a.on & (1 << HL))) {   // a hub pin's dot: the spoke
                auto hs = hub_spoke.find(d->pad), hp = hub_place.find(d->pad);
                if (hs != hub_spoke.end() && hp != hub_place.end() && dist(hp->second, d->q) < 1e-6) {
                    double uu, len; V X;
                    bool hit = spoke_hit(a, hs->second, vt, X, uu, len);
                    if (dbg_net(net)) {
                        fprintf(stderr, "   spoke vt %.2f hit %d", vt, (int)hit);
                        if (hit) { std::vector<int> own = a.pad >= 0 ? std::vector<int>{a.pad} : tht; Path sp = Path::seg(a.xy, X); fprintf(stderr, " at (%.2f,%.2f) len %.1f via %d trk %d", X.x, X.y, len, (int)via_ok(X, net, own) && apart(X), (int)trk_ok(HL, sp, net, w));
                            std::set<std::string> by; Shape ts = Shape::track(sp, w / 2); for (size_t k = 0; k < st.l[st.map[HL]].s.size(); ++k) if (st.l[st.map[HL]].alive[k] && st.l[st.map[HL]].net[k] != net && d_shape(ts, st.l[st.map[HL]].s[k]) < K.CLR) by.insert(st.l[st.map[HL]].net[k] >= 0 && st.l[st.map[HL]].net[k] < (int)bd->net_names.size() ? bd->net_names[st.l[st.map[HL]].net[k]] : "?"); for (auto &b : by) fprintf(stderr, " [%s]", b.c_str()); }
                        fprintf(stderr, "\n"); }
                    if (hit && (!have || c0 + len + K.VIA_COST < best.cost)) {
                        Path sp = Path::seg(a.xy, X); std::vector<int> own = a.pad >= 0 ? std::vector<int>{a.pad} : tht;
                        if (via_ok(X, net, own) && apart(X) && trk_ok(HL, sp, net, w)) {
                            best = Att(); best.cu = uu; best.P = X; best.vias = dv; best.vias.push_back(X); best.corners = {X};
                            best.trk.push_back({HL, sp, w}); best.cost = c0 + len + K.VIA_COST; best.dot = a.dot; have = true;
                        }
                    }
                    if (!soft_place.count(d->pad)) continue;   // the spoke or nothing: any other hop from the ring would cross its neighbours' spokes
                }
            }
            if (H >= 0 && vw.pt(u, vt, P)) {   // (a hop that ends before the lane: no hop, but a dogleg may still reach it)
                std::vector<int> own = a.pad >= 0 ? std::vector<int>{a.pad} : tht;
                Path hop; bool hop_ok = vw.across(a.xy, u, v, vt, hop); if (hop_ok) pin_start(hop, a.xy);
                double hw = w;
                if (H == F && a.pad >= 0) {
                    const Pad &pp = pad(a.pad); hw = stub_w(net, &pp);
                    if (pp.elong >= 1.25) {
                        if (!(via_ok(P, net, own) && apart(P))) continue;
                        double r; if (!leave_ok(pp, P, net, hw, hop, r)) continue;
                        best = Att(); best.cu = u; best.P = P; best.vias = dv; best.vias.push_back(P); best.corners = {P};
                        best.trk.push_back({H, hop, hw}); best.cost = c0 + hop.length() + K.VIA_COST; best.dot = a.dot; best.r = r; best.has_r = true; have = true;
                        continue;
                    }
                }
                JKey hk{&a, 100 + H * 2 + (vt > v ? 1 : 0), (int)(hw * 1e4), vw.sw ? 1 : 0};
                if (hop_known_blocked(hk, std::fabs(vt - v)) || !hop_ok) { /* blocked nearer: no hop */ }
                else if (via_ok(P, net, own) && apart(P)) {
                    if (!trk_ok(H, hop, net, hw)) hop_blocked(hk, std::fabs(vt - v));
                    else {
                    best = Att(); best.cu = u; best.P = P; best.vias = dv; best.vias.push_back(P); best.corners = {P};
                    best.trk.push_back({H, hop, hw}); best.cost = c0 + hop.length() + K.VIA_COST; best.dot = a.dot; have = true;
                    continue;
                    }
                }
            }
            if (opt->dogleg && (a.on & (1 << TL))) {
                std::vector<int> own2 = a.pad >= 0 ? std::vector<int>{a.pad} : tht;
                for (int k = 2; k < 12; ++k) for (double sg : {1.0, -1.0}) {
                    double u2 = u + sg * k * 0.3;
                    if (have && c0 + std::fabs(v - vt) + k * 0.3 + 2 * K.VIA_COST >= best.cost) continue;
                    V J, P2;
                    if (!vw.pt(u2, v, J) || !vw.pt(u2, vt, P2)) continue;
                    JKey key{&a, k, (int)sg, vw.sw ? 1 : 0};
                    auto it = jmemo.find(key); int8_t jok;
                    if (it != jmemo.end()) jok = it->second;
                    else {
                        jok = 0;
                        if (via_ok(J, net, own2) && apart(J)) { Path jg; if (vw.jog(u, u2, v, jg)) { pin_start(jg, a.xy); jok = trk_ok(TL, jg, net, w) ? 1 : 0; } }
                        jmemo[key] = jok;
                    }
                    if (!jok || !via_ok(P2, net) || !apart(P2) || dist(J, P2) < K.VD - 1e-9) continue;
                    Path jog; if (!vw.jog(u, u2, v, jog)) continue; pin_start(jog, a.xy);
                    JKey ak{&a, 200 + k, (int)sg * 2 + (vt > v ? 1 : 0), vw.sw ? 1 : 0};
                    if (hop_known_blocked(ak, std::fabs(vt - v))) continue;
                    Path acr; if (!vw.across(J, u2, v, vt, acr)) continue;
                    if (!trk_ok(HL, acr, net, w)) { hop_blocked(ak, std::fabs(vt - v)); continue; }
                    best = Att(); best.cu = u2; best.P = P2; best.vias = dv; best.vias.push_back(J); best.vias.push_back(P2); best.corners = {J, P2};
                    best.trk.push_back({TL, jog, w}); best.trk.push_back({HL, acr, w});
                    best.cost = c0 + jog.length() + std::fabs(v - vt) + 2 * K.VIA_COST; best.dot = a.dot; have = true;
                }
            }
        }
        return have;
    }

    // -- marked nets: the front alone (field2.front_route, pull)
    Path pull(const std::vector<V> &pts, int net, double w, int L = F) const {
        std::vector<V> out = {pts[0]}; size_t i = 0, n = pts.size();
        while (i < n - 1) {
            size_t k = n - 1;
            while (k > i + 1) {
                if (trk_ok(L, Path::seg(pts[i], pts[k]), net, w)) break;
                k -= std::max<size_t>(1, (k - i) / 8);
            }
            size_t j = std::max(k, i + 1);
            out.push_back(pts[j]); i = j;
        }
        Path P; for (size_t q = 0; q + 1 < out.size(); ++q) P.p.push_back(Prim::line(out[q], out[q + 1]));
        if (P.p.empty()) P = Path::seg(out[0], out[0]);
        return P;
    }
    static V nearest_on(const Prim &q, V p) {
        if (!q.arc) { V ab = q.b - q.a; double L2 = dot(ab, ab); double t = L2 > 0 ? dot(p - q.a, ab) / L2 : 0; t = t < 0 ? 0 : t > 1 ? 1 : t; return q.a + ab * t; }
        V d = p - q.c; if (norm(d) > 0 && q.has_dir(d)) return q.c + unit(d) * q.r;
        return dist(p, q.a) <= dist(p, q.b) ? q.a : q.b;
    }
    bool front_route(int net, double res = 0.05) {
        const auto &pads = bd->byn[net]; double w = wid(net), infl = K.CLR + w / 2 - 0.005;
        Box ob = bd->box; double x0 = ob.x0 + K.EDGE, y0 = ob.y0 + K.EDGE, x1 = ob.x1 - K.EDGE, y1 = ob.y1 - K.EDGE;
        int nx = (int)((x1 - x0) / res) + 1, ny = (int)((y1 - y0) / res) + 1;
        std::vector<char> ok((size_t)nx * ny, 0);
        auto xy = [&](int iy, int ix) { return V(x0 + ix * res, y0 + iy * res); };
        for (int iy = 0; iy < ny; ++iy) for (int ix = 0; ix < nx; ++ix) ok[(size_t)iy * nx + ix] = bd->region.point_free(xy(iy, ix), K.EDGE + w / 2) ? 1 : 0;
        const auto &Lf = st.l[st.map[F]];
        for (size_t i = 0; i < Lf.s.size(); ++i) {
            if (!Lf.alive[i] || Lf.net[i] == net) continue;
            Box b = Lf.s[i].bb.grown(infl);
            int ix0 = std::max(0, (int)std::ceil((b.x0 - x0) / res)), ix1 = std::min(nx - 1, (int)std::floor((b.x1 - x0) / res));
            int iy0 = std::max(0, (int)std::ceil((b.y0 - y0) / res)), iy1 = std::min(ny - 1, (int)std::floor((b.y1 - y0) / res));
            for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) {
                char &c = ok[(size_t)iy * nx + ix]; if (!c) continue;
                if (d_pt_shape(xy(iy, ix), Lf.s[i]) <= infl) c = 0;
            }
        }
        auto cell = [&](V q) { return std::make_pair((int)dm::pyround((q.y - y0) / res), (int)dm::pyround((q.x - x0) / res)); };
        std::vector<std::set<std::pair<int, int>>> padcells;
        for (int pi : pads) {
            const Pad &p = pad(pi); Box b = p.shape.bb; std::set<std::pair<int, int>> s;
            for (int iy = (int)((b.y0 - y0) / res); iy < (int)((b.y1 - y0) / res) + 2; ++iy)
                for (int ix = (int)((b.x0 - x0) / res); ix < (int)((b.x1 - x0) / res) + 2; ++ix)
                    if (iy >= 0 && iy < ny && ix >= 0 && ix < nx && d_pt_shape(xy(iy, ix), p.shape) == 0 && (p.kind != PadIn::POLY || pt_in_poly(xy(iy, ix), p.poly))) { s.insert({iy, ix}); ok[(size_t)iy * nx + ix] = 1; }
            s.insert(cell(p.c())); padcells.push_back(s);
        }
        std::set<std::pair<int, int>> tree = padcells[0]; std::vector<int> todo; for (size_t k = 1; k < pads.size(); ++k) todo.push_back((int)k);
        std::vector<Path> laid;
        std::vector<double> g((size_t)nx * ny); std::vector<int> prev((size_t)nx * ny);
        while (!todo.empty()) {
            int j = -1; double bj = 1e300;
            for (int k : todo) {
                double m = 1e300; for (auto &c : tree) { V q = xy(c.first, c.second); m = std::min(m, dm::hypot(q.x - pad(pads[k]).x, q.y - pad(pads[k]).y)); }
                if (m < bj) { bj = m; j = k; }
            }
            const auto &goal = padcells[j]; double gx = pad(pads[j]).x, gy = pad(pads[j]).y;
            std::fill(g.begin(), g.end(), 1e18); std::fill(prev.begin(), prev.end(), -1);
            typedef std::tuple<double, double, int, int> QE;
            std::priority_queue<QE, std::vector<QE>, std::greater<QE>> hq;
            for (auto &c : tree) { g[(size_t)c.first * nx + c.second] = 0; V q = xy(c.first, c.second); hq.push({dm::hypot(q.x - gx, q.y - gy) / res, 0.0, c.first, c.second}); }
            int hit = -1; long nexp = 0;
            static const int DY[8] = {0, 1, 0, -1, 1, 1, -1, -1}, DX[8] = {1, 0, -1, 0, 1, -1, 1, -1};
            static const double CST[8] = {1, 1, 1, 1, 1.4142, 1.4142, 1.4142, 1.4142};
            while (!hq.empty()) {
                auto [f, gc, cy, cx] = hq.top(); hq.pop();
                size_t ci = (size_t)cy * nx + cx;
                if (gc > g[ci]) continue;
                if (goal.count({cy, cx})) { hit = (int)ci; break; }
                if (++nexp > 1500000) break;
                for (int d = 0; d < 8; ++d) {
                    int ny2 = cy + DY[d], nx2 = cx + DX[d];
                    if (ny2 < 0 || ny2 >= ny || nx2 < 0 || nx2 >= nx) continue;
                    size_t ni = (size_t)ny2 * nx + nx2; if (!ok[ni]) continue;
                    double ng = gc + CST[d];
                    if (ng < g[ni]) { g[ni] = ng; prev[ni] = (int)ci; V q = xy(ny2, nx2); hq.push({ng + dm::hypot(q.x - gx, q.y - gy) / res, ng, ny2, nx2}); }
                }
            }
            if (hit < 0) return false;
            std::vector<int> path = {hit};
            while (prev[path.back()] >= 0 && g[path.back()] > 0) path.push_back(prev[path.back()]);
            std::reverse(path.begin(), path.end());
            std::vector<V> pts; for (int c : path) pts.push_back(xy(c / nx, c % nx));
            todo.erase(std::find(todo.begin(), todo.end(), j));
            int sp_pad = -1; std::pair<int, int> c0 = {path[0] / nx, path[0] % nx};
            for (size_t k = 0; k < pads.size(); ++k) if (padcells[k].count(c0)) { sp_pad = pads[k]; break; }
            if (sp_pad >= 0) pts[0] = pad(sp_pad).c();
            else if (!laid.empty()) {
                double bd2 = 1e300; V bq = pts[0];
                for (auto &L : laid) for (auto &q : L.p) { V n = nearest_on(q, pts[0]); double dd = dist(n, pts[0]); if (dd < bd2) { bd2 = dd; bq = n; } }
                pts[0] = bq;
            }
            pts.back() = V(gx, gy);
            Path sp = pull(pts, net, w);
            for (int end = 0; end < 2; ++end) {
                int ppi = end == 0 ? sp_pad : pads[j];
                if (ppi < 0) continue;
                const Pad &p = pad(ppi);
                if (p.elong < 1.25 || sp.p.size() < 1) continue;
                std::vector<V> nodes; nodes.push_back(sp.p[0].a); for (auto &q : sp.p) nodes.push_back(q.b);
                if (nodes.size() < 2) continue;
                V nb = end == 0 ? nodes[1] : nodes[nodes.size() - 2];
                Path lp; double r;
                if (leave(p, nb, opt->radius, lp, r) && trk_ok(F, lp, net, w)) {
                    Path ns;
                    if (end == 0) { ns = lp; for (size_t q = 1; q < sp.p.size(); ++q) ns.p.push_back(sp.p[q]); }
                    else { for (size_t q = 0; q + 1 < sp.p.size(); ++q) ns.p.push_back(sp.p[q]); ns.append(lp.reversed()); }
                    sp = ns;
                }
            }
            Path done_pts = sp;
            for (double R : {opt->radius * 2, opt->radius, opt->radius / 2, opt->radius / 4}) {
                double r; Path fpth = fillet_path(sp, R, r);
                if (trk_ok(F, fpth, net, w)) { done_pts = fpth; break; }
            }
            laid.push_back(done_pts);
            double L = done_pts.length();
            for (double s : arange(0, L, res / 2)) { V q = done_pts.at_len(s); tree.insert(cell(q)); }
            for (auto &c : goal) tree.insert(c);
        }
        for (auto &L : laid) add_trk(F, L, net, w);
        return true;
    }

    // -- the last stage: a net still left out is routed by an ordinary grid maze (A*) on the front, lane and hop
    // layers with vias between them, against all copper planned so far.  Terms are joined one by one into a tree;
    // each layer's run is pulled straight where it can be and checked; nothing is kept unless every piece fits.
    // (count-bounded: at most `budget` cells expanded per term)
    bool maze_route(int net, double res, double grow, long budget, double soft = 0, std::set<int> *crossed = nullptr) {
        // soft > 0: other signal nets' planned copper may be crossed at that extra cost per cell; nothing is laid,
        // and the nets the way crosses are returned (to be taken up and planned again after it)
        if (!has_terms[net] || terms[net].size() < 2) return false;
        double w = wid(net), infl = K.CLR + w / 2 + res * 0.3;
        Box wb; for (auto &t : terms[net]) for (int pi : t.pads) wb.add(pad(pi).c());
        wb = wb.grown(grow);
        Box ob = bd->box; double x0 = std::max(wb.x0, ob.x0 + K.EDGE), y0 = std::max(wb.y0, ob.y0 + K.EDGE), x1 = std::min(wb.x1, ob.x1 - K.EDGE), y1 = std::min(wb.y1, ob.y1 - K.EDGE);
        if (x1 <= x0 || y1 <= y0) return false;
        if (opt->maze_cells > 0 && (x1 - x0) * (y1 - y0) / (res * res) > opt->maze_cells) res = std::sqrt((x1 - x0) * (y1 - y0) / opt->maze_cells);   // (a big window: a coarser grid)
        infl = K.CLR + w / 2 + res * 0.3;
        int nx = (int)((x1 - x0) / res) + 1, ny = (int)((y1 - y0) / res) + 1; size_t NC = (size_t)nx * ny;
        auto xy = [&](size_t c) { return V(x0 + (double)(c % nx) * res, y0 + (double)(c / nx) * res); };
        auto cell = [&](V q) -> long { long ix = (long)dm::pyround((q.x - x0) / res), iy = (long)dm::pyround((q.y - y0) / res); if (ix < 0 || iy < 0 || ix >= nx || iy >= ny) return -1; return iy * nx + ix; };
        std::vector<char> ok[NLAYERS];
        std::vector<char> vfree(NC, 1);   // a prefilter for vias: no other copper within a via's clearance on any layer
        const double vinf = K.CLR + K.VD / 2 - res;
        std::vector<char> rip_s[NLAYERS];   // shapes that may be crossed (soft): other signal nets' planned copper
        if (soft > 0) {
            for (int L = 0; L < NLAYERS; ++L) rip_s[L].assign(st.l[st.map[L]].s.size(), 0);
            auto can = [&](int n) { return n >= 0 && n != net && bd->is_signal[n] && (opt->maze_cross_rails || !bd->is_rail[n]) && !pins.count(n) && !marked.count(n) && !maze_keep.count(n); };
            for (auto &t : tracks) if (t.stage == 1 && t.si >= 0 && can(t.net)) for (int L = 0; L < NLAYERS; ++L) if (st.map[L] == st.map[t.L]) rip_s[L][t.si] = 1;
            for (auto &v : vias) if (v.stage == 1 && can(v.net)) for (int L = 0; L < NLAYERS; ++L) if (v.si[L] >= 0) for (int L2 = 0; L2 < NLAYERS; ++L2) if (st.map[L2] == st.map[L]) rip_s[L2][v.si[L]] = 1;
            if (opt->maze_plane_vias) {   // a plane via (and its stub) may be lifted and seated again elsewhere
                for (auto &v : vias) if (v.stage == 1 && v.kind == 2 && v.net != net && !bd->is_signal[v.net]) for (int L = 0; L < NLAYERS; ++L) if (v.si[L] >= 0) for (int L2 = 0; L2 < NLAYERS; ++L2) if (st.map[L2] == st.map[L]) rip_s[L2][v.si[L]] = 2;
                for (auto &t : tracks) if (t.stage == 1 && t.L == F && t.si >= 0 && t.net != net && !bd->is_signal[t.net] && t.path.length() < 3.0) for (int L2 = 0; L2 < NLAYERS; ++L2) if (st.map[L2] == F) rip_s[L2][t.si] = 2;
            }
        }
        double tm0 = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        std::vector<char> inside(NC, 0); for (size_t c = 0; c < NC; ++c) inside[c] = bd->region.point_free(xy(c), K.EDGE + w / 2) ? 1 : 0;
        for (int L = 0; L < NLAYERS; ++L) {
            ok[L] = inside;
            const auto &Ls = st.l[st.map[L]];
            for (size_t i = 0; i < Ls.s.size(); ++i) {
                if (!Ls.alive[i] || Ls.net[i] == net) continue;
                bool sf = soft > 0 && rip_s[L][i];
                const double cx = st.pair_clr(K.CLR, net, Ls.net[i]) - K.CLR;   // (a net class's larger clearance)
                const double infl_i = infl + cx, vinf_i = vinf + cx;
                Box b = Ls.s[i].bb.grown(std::max(infl_i, vinf_i));
                int ix0 = std::max(0, (int)std::ceil((b.x0 - x0) / res)), ix1 = std::min(nx - 1, (int)std::floor((b.x1 - x0) / res));
                int iy0 = std::max(0, (int)std::ceil((b.y0 - y0) / res)), iy1 = std::min(ny - 1, (int)std::floor((b.y1 - y0) / res));
                for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) {
                    size_t c = (size_t)iy * nx + ix; if ((!ok[L][c] || (sf && ok[L][c] == 2)) && !vfree[c]) continue;
                    double dd = d_pt_shape(xy(c), Ls.s[i]);
                    if (dd < vinf_i) vfree[c] = 0;
                    if (ok[L][c] && !(sf && ok[L][c] == 2) && dd <= infl_i) ok[L][c] = sf ? 2 : 0;
                }
            }
        }
        if (getenv("FIELD_MAZE")) fprintf(stderr, "  maze %d cells x %d, masks %.2f s\n", (int)NC, NLAYERS, std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count() - tm0);
        // the ways out of other nets' pins still to be laid: a stub's room along each pad's axis, kept clear
        for (int pi : maze_escapes) { const Pad &p = pad(pi); if (p.net == net) continue;
            V e0 = p.c(), e1 = p.c() + p.ax * (p.half + opt->maze_escape_len); Path sp = Path::seg(e0, e1); double r = K.W / 2 + K.CLR + w / 2;
            Box b; b.add(e0); b.add(e1); b = b.grown(r);
            int ix0 = std::max(0, (int)std::ceil((b.x0 - x0) / res)), ix1 = std::min(nx - 1, (int)std::floor((b.x1 - x0) / res));
            int iy0 = std::max(0, (int)std::ceil((b.y0 - y0) / res)), iy1 = std::min(ny - 1, (int)std::floor((b.y1 - y0) / res));
            for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) { size_t c = (size_t)iy * nx + ix; if (d_pt_prim(xy(c), sp.p[0]) < r) { ok[F][c] = 0; vfree[c] = 0; } } }
        // each term's cells (its pads: the front, or every layer for a through-hole pad)
        std::vector<std::vector<std::pair<int, size_t>>> tcells; std::vector<std::vector<int>> tpads;
        std::vector<int> own; for (auto &t : terms[net]) for (int pi : t.pads) own.push_back(pi);
        for (auto &t : terms[net]) {
            std::vector<std::pair<int, size_t>> cs;
            for (int pi : t.pads) {
                const Pad &p = pad(pi); Box b = p.shape.bb;
                for (double yy = b.y0; yy <= b.y1 + res; yy += res) for (double xx = b.x0; xx <= b.x1 + res; xx += res) {
                    long c = cell(V(xx, yy)); if (c < 0) continue;
                    if (d_pt_shape(xy((size_t)c), p.shape) > 1e-9) continue;
                    for (int L = 0; L < NLAYERS; ++L) if (p.tht || (p.back && back_L >= 0 ? st.map[L] == st.map[back_L] : st.map[L] == st.map[F])) { ok[L][(size_t)c] = 1; cs.push_back({L, (size_t)c}); }
                }
                long c = cell(p.c()); if (c >= 0) for (int L = 0; L < NLAYERS; ++L) if (p.tht || (p.back && back_L >= 0 ? st.map[L] == st.map[back_L] : st.map[L] == st.map[F])) { ok[L][(size_t)c] = 1; cs.push_back({L, (size_t)c}); }
            }
            if (cs.empty()) return false;
            tcells.push_back(cs); tpads.push_back(t.pads);
        }
        // the room by other nets' fine-pitch pads (their way out) costs more to pass
        std::vector<char> halo(NC, 0); double hr = opt->maze_halo;
        if (hr > 0) for (auto &p : bd->pads) {
            if (p.net == net || p.tht || p.mind >= 1.0) continue;
            Box b = p.shape.bb.grown(hr); if (b.x1 < x0 || b.x0 > x1 || b.y1 < y0 || b.y0 > y1) continue;
            int ix0 = std::max(0, (int)std::ceil((b.x0 - x0) / res)), ix1 = std::min(nx - 1, (int)std::floor((b.x1 - x0) / res));
            int iy0 = std::max(0, (int)std::ceil((b.y0 - y0) / res)), iy1 = std::min(ny - 1, (int)std::floor((b.y1 - y0) / res));
            for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) { size_t c = (size_t)iy * nx + ix; if (!halo[c] && d_pt_shape(xy(c), p.shape) <= hr) halo[c] = 1; }
        }
        std::vector<char> vok(NC, 0);   // 0 unknown, 1 a via fits, 2 not
        auto via_at = [&](size_t c) { if (!vfree[c]) return false; if (!vok[c]) vok[c] = via_ok(xy(c), net, own) ? 1 : 2; return vok[c] == 1; };
        double vc = std::max(0.5, K.VIA_COST) / res;
        // the tree: term 0's cells; the others joined nearest first
        std::vector<std::vector<char>> intree(NLAYERS, std::vector<char>(NC, 0));
        std::vector<std::vector<int>> padof(NLAYERS);   // which pad a cell belongs to (for the run's first point)
        for (int L = 0; L < NLAYERS; ++L) padof[L].assign(NC, -1);
        for (size_t k = 0; k < tcells.size(); ++k) for (auto &[L, c] : tcells[k]) for (int pi : tpads[k]) if (d_pt_shape(xy(c), pad(pi).shape) <= 1e-9 || cell(pad(pi).c()) == (long)c) padof[L][c] = pi;
        for (auto &[L, c] : tcells[0]) intree[L][c] = 1;
        std::vector<size_t> todo; for (size_t k = 1; k < tcells.size(); ++k) todo.push_back(k);
        struct Run { int L; std::vector<V> pts; };
        std::vector<V> junctions;
        std::vector<Run> runs; std::vector<V> vias_at;
        std::vector<double> g((size_t)NLAYERS * NC); std::vector<int> prev((size_t)NLAYERS * NC);
        while (!todo.empty()) {
            // the term nearest the tree's pads
            size_t j = todo[0]; double bj = 1e300;
            for (size_t k : todo) { V a = pad(tpads[k][0]).c(); double m = 1e300; for (int pi : tpads[0]) m = std::min(m, dist(a, pad(pi).c())); if (m < bj) { bj = m; j = k; } }
            V gc = pad(tpads[j][0]).c();
            std::vector<char> goal((size_t)NLAYERS * NC, 0); for (auto &[L, c] : tcells[j]) goal[(size_t)L * NC + c] = 1;
            std::fill(g.begin(), g.end(), 1e30); std::fill(prev.begin(), prev.end(), -1);
            std::vector<char> closed((size_t)NLAYERS * NC, 0);
            {   // a quick test first: the goal's side flooded over the open cells (and vias where they fit); when it is
                // shut in (it meets no cell of the tree) the search would only find so after many more cells
                static const int FY[8] = {0, 1, 0, -1, 1, 1, -1, -1}, FX[8] = {1, 0, -1, 0, 1, -1, 1, -1};
                std::vector<char> vis((size_t)NLAYERS * NC, 0); std::vector<int> stk; bool meets = false;
                for (auto &[L, c] : tcells[j]) { size_t sx = (size_t)L * NC + c; if (!vis[sx]) { vis[sx] = 1; stk.push_back((int)sx); } }
                while (!stk.empty() && !meets) { int sx = stk.back(); stk.pop_back(); int L = sx / (int)NC; size_t c = (size_t)sx % NC;
                    if (intree[L][c]) { meets = true; break; }
                    int cy = (int)(c / nx), cx = (int)(c % nx);
                    for (int d = 0; d < 8; ++d) { int y2 = cy + FY[d], x2 = cx + FX[d]; if (y2 < 0 || y2 >= ny || x2 < 0 || x2 >= nx) continue;
                        size_t c2 = (size_t)y2 * nx + x2; size_t s2 = (size_t)L * NC + c2; if (!vis[s2] && ok[L][c2]) { vis[s2] = 1; stk.push_back((int)s2); } }
                    if ((padof[L][c] < 0 || pad(padof[L][c]).tht) && ok[L][c] == 1) for (int L2 = 0; L2 < NLAYERS; ++L2) { size_t s2 = (size_t)L2 * NC + c; if (!vis[s2] && ok[L2][c] == 1 && vfree[c] && via_at(c)) { vis[s2] = 1; stk.push_back((int)s2); } } }
                if (!meets && !getenv("FIELD_NOFLOOD")) { if (getenv("FIELD_ROUNDS")) fprintf(stderr, "  maze: term %d shut in (flood)\n", (int)j); return false; }
            }
            typedef std::pair<double, int> QE; std::priority_queue<QE, std::vector<QE>, std::greater<QE>> hq;
            const double hw = soft > 0 ? opt->maze_weight * opt->maze_soft_weight : opt->maze_weight;   // (weighted A*: >1 searches greedily toward the goal, far fewer cells)
            auto h = [&](size_t c) { V q = xy(c); return hw * dm::hypot(q.x - gc.x, q.y - gc.y) / res; };
            for (int L = 0; L < NLAYERS; ++L) for (size_t c = 0; c < NC; ++c) if (intree[L][c]) { int s = (int)((size_t)L * NC + c); g[s] = 0; hq.push({h(c), s}); }
            static const int DY[8] = {0, 1, 0, -1, 1, 1, -1, -1}, DX[8] = {1, 0, -1, 0, 1, -1, 1, -1};
            static const double CST[8] = {1, 1, 1, 1, 1.4142, 1.4142, 1.4142, 1.4142};
            int hit = -1; long nexp = 0;
            while (!hq.empty()) {
                auto [fq, s] = hq.top(); hq.pop();
                int L = s / (int)NC; size_t c = (size_t)s % NC; double gs = g[s];
                if (fq > gs + h(c) + 1e-9) continue;   // (a stale entry)
                if (closed[s]) continue; closed[s] = 1;   // (weighted A* without reopening: each state expanded once)
                if (goal[s]) { hit = s; break; }
                if (++nexp > budget) break;
                int cy = (int)(c / nx), cx = (int)(c % nx);
                for (int d = 0; d < 8; ++d) {
                    int y2 = cy + DY[d], x2 = cx + DX[d]; if (y2 < 0 || y2 >= ny || x2 < 0 || x2 >= nx) continue;
                    size_t c2 = (size_t)y2 * nx + x2; if (!ok[L][c2]) continue;
                    int s2 = (int)((size_t)L * NC + c2); double ng = gs + CST[d] * (halo[c2] ? 1.0 + opt->maze_halo_cost : 1.0) + (ok[L][c2] == 2 ? soft : 0.0);
                    if (ng < g[s2] - 1e-6) { g[s2] = ng; prev[s2] = s; hq.push({ng + h(c2), s2}); }
                }
                if (padof[L][c] < 0) for (int L2 = 0; L2 < NLAYERS; ++L2) {   // a via here (not inside a pad: a through-hole pad's cells are on every layer already)
                    if (L2 == L || ok[L2][c] != 1 || ok[L][c] != 1) continue;
                    int s2 = (int)((size_t)L2 * NC + c); double ng = gs + vc;
                    if (ng < g[s2] - 1e-6 && via_at(c)) { g[s2] = ng; prev[s2] = s; hq.push({ng + h(c), s2}); }
                }
            }
            if (hit < 0 && getenv("FIELD_MAZE")) {   // what is round where the search stopped: the term-0 side's reach
                long seen = 0; for (size_t q = 0; q < g.size(); ++q) if (g[q] < 1e29) ++seen;
                fprintf(stderr, "  maze %s: reached %ld states of %zu; term 0 at", bd->net_names[net].c_str(), seen, g.size());
                for (int pi : tpads[0]) fprintf(stderr, " %s.%s", pad(pi).ref.c_str(), pad(pi).num.c_str());
                fprintf(stderr, " -> term %d", (int)j); for (int pi : tpads[j]) fprintf(stderr, " %s.%s", pad(pi).ref.c_str(), pad(pi).num.c_str()); fprintf(stderr, "\n");
                if (true) { std::map<int, int> who; int edge = 0; for (int L = 0; L < NLAYERS; ++L) { const auto &Ls = st.l[st.map[L]];
                    for (size_t q = 0; q < g.size() / NLAYERS; ++q) if (g[(size_t)L * NC + q] < 1e29) { V p0 = xy(q);
                        for (int d = 0; d < 8; ++d) { V p1 = p0 + V(DX[d], DY[d]) * res;
                            { long c1 = cell(p1); if (c1 < 0) { ++edge; continue; } if (g[(size_t)L * NC + c1] < 1e29 || ok[L][c1]) continue; if (!inside[c1]) { ++edge; continue; } }
                            for (size_t i = 0; i < Ls.s.size(); ++i) if (Ls.alive[i] && Ls.net[i] != net && d_pt_shape(p1, Ls.s[i]) <= infl) { if (soft > 0 && rip_s[L].size() > i && rip_s[L][i]) continue; who[Ls.net[i] * 4 + L] += 1; } } } }
                    fprintf(stderr, "    window/outline edge: %d\n", edge);
                    {   // the goal side: a flood from its cells over open (or crossable) cells, and what bounds it
                        std::vector<char> vis((size_t)NLAYERS * NC, 0); std::vector<size_t> st2; std::map<std::string, int> wb;
                        for (auto &[L, c] : tcells[j]) { vis[(size_t)L * NC + c] = 1; st2.push_back((size_t)L * NC + c); }
                        while (!st2.empty() && st2.size() < 5000000) { size_t sx = st2.back(); st2.pop_back(); int L = (int)(sx / NC); size_t c = sx % NC; int cy = (int)(c / nx), cx = (int)(c % nx);
                            for (int d = 0; d < 8; ++d) { int y2 = cy + DY[d], x2 = cx + DX[d]; if (y2 < 0 || y2 >= ny || x2 < 0 || x2 >= nx) continue; size_t c2 = (size_t)y2 * nx + x2; size_t s2 = (size_t)L * NC + c2;
                                if (vis[s2]) continue; if (ok[L][c2]) { vis[s2] = 1; st2.push_back(s2); continue; }
                                V p1 = xy(c2); const auto &Ls = st.l[st.map[L]]; for (size_t i = 0; i < Ls.s.size(); ++i) if (Ls.alive[i] && Ls.net[i] != net && d_pt_shape(p1, Ls.s[i]) <= infl) { char kb[300]; snprintf(kb, sizeof kb, "%s L%d %s shape#%zu bb %.2f,%.2f..%.2f,%.2f", bd->net_names[Ls.net[i]].c_str(), L, (soft > 0 && rip_s[L].size() > i && rip_s[L][i]) ? "soft" : "hard", i, Ls.s[i].bb.x0, Ls.s[i].bb.y0, Ls.s[i].bb.x1, Ls.s[i].bb.y1); wb[kb]++; break; } }
                            if (padof[L][c] < 0 || pad(padof[L][c]).tht) for (int L2 = 0; L2 < NLAYERS; ++L2) { size_t s2 = (size_t)L2 * NC + c; if (!vis[s2] && ok[L2][c] && vfree[c]) { vis[s2] = 1; st2.push_back(s2); } } }
                        long nv = 0; for (char v : vis) nv += v; fprintf(stderr, "    goal side: %ld states open\n", nv);
                        for (auto &[k, c] : wb) fprintf(stderr, "      goal bounded by %s: %d\n", k.c_str(), c);
                    }
                    for (auto &[k, c] : who) fprintf(stderr, "    blocked by %s on layer %d: %d\n", k / 4 >= 0 ? bd->net_names[k / 4].c_str() : "?", k % 4, c); }
            }
            if (hit < 0) { if (getenv("FIELD_ROUNDS")) fprintf(stderr, "  maze: no path to term %d (%ld expanded)\n", (int)j, nexp); return false; }
            std::vector<int> path = {hit}; while (prev[path.back()] >= 0) path.push_back(prev[path.back()]);
            std::reverse(path.begin(), path.end());
            if (soft > 0) {   // the nets the way crosses
                for (int sx : path) { int L = sx / (int)NC; size_t c = (size_t)sx % NC; if (ok[L][c] != 2) continue; V q = xy(c);
                    const auto &Ls = st.l[st.map[L]];
                    for (size_t i = 0; i < Ls.s.size(); ++i) if (Ls.alive[i] && rip_s[L][i] && Ls.net[i] != net) { const Box &bb = Ls.s[i].bb;
                        if (q.x < bb.x0 - infl || q.x > bb.x1 + infl || q.y < bb.y0 - infl || q.y > bb.y1 + infl) continue;
                        if (d_pt_shape(q, Ls.s[i]) <= infl) {
                            if (rip_s[L][i] == 2) {   // a plane via or its stub: the via it belongs to
                                V vq; bool got = false;
                                for (auto &v : vias) if (v.kind == 2 && v.net == Ls.net[i] && (v.si[st.map[L] == st.map[F] ? F : L] == (int)i || d_pt_shape(v.p, Ls.s[i]) < 1e-6)) { vq = v.p; got = true; break; }
                                if (got) { bool have = false; for (V h : maze_plane_hits) if (dist(h, vq) < 1e-6) have = true; if (!have) maze_plane_hits.push_back(vq); }
                            } else crossed->insert(Ls.net[i]); } } }
            }
            junctions.push_back(xy((size_t)path[0] % NC));   // (where it joins the tree: kept as a corner when the runs are pulled)
            // runs per layer
            size_t i = 0; const size_t r0 = runs.size();
            while (i < path.size()) {
                int L = path[i] / (int)NC; Run r; r.L = L; size_t k = i;
                while (k < path.size() && path[k] / (int)NC == L) { r.pts.push_back(xy((size_t)path[k] % NC)); ++k; }
                if (k < path.size()) vias_at.push_back(r.pts.back());
                // a run that starts or ends in a pad: from or to its centre
                size_t c0 = (size_t)path[i] % NC, c1 = (size_t)path[k - 1] % NC;
                if (padof[L][c0] >= 0 && (i == 0)) r.pts[0] = pad(padof[L][c0]).c();
                if (padof[L][c1] >= 0 && k == path.size()) r.pts.back() = pad(padof[L][c1]).c();
                runs.push_back(r); i = k;
            }
            // two vias closer than a via pitch (a short run between two layer changes): one via, the short run's
            // layer dropped (the run after starts at the first via) -- vias are drilled holes, never that close
            for (bool again = true; again; ) { again = false;
                for (size_t k = runs.size() >= r0 + 3 ? runs.size() - 2 : 0; k >= r0 + 1 && k + 1 < runs.size(); --k) {
                    Run &mid = runs[k]; if (mid.pts.size() < 1) continue;
                    double len = 0; for (size_t q = 1; q < mid.pts.size(); ++q) len += dist(mid.pts[q - 1], mid.pts[q]);
                    if (len >= K.VD) continue;
                    V v1 = mid.pts.front(), v2 = mid.pts.back();
                    Run &nx2 = runs[k + 1]; nx2.pts.insert(nx2.pts.begin(), v1);
                    for (size_t q = 0; q < vias_at.size(); ++q) if (dist(vias_at[q], v2) < 1e-9) { vias_at.erase(vias_at.begin() + q); break; }
                    runs.erase(runs.begin() + k); again = true; break;
                }
            }
            for (int s : path) intree[s / (int)NC][(size_t)s % NC] = 1;
            for (auto &[L, c] : tcells[j]) intree[L][c] = 1;
            for (V q : vias_at) { long c = cell(q); if (c >= 0) for (int L = 0; L < NLAYERS; ++L) intree[L][(size_t)c] = 1; }
            todo.erase(std::find(todo.begin(), todo.end(), j));
        }
        if (soft > 0) return true;
        // pulled straight where it fits, then every piece checked before any is kept
        std::vector<std::pair<int, Path>> laid;
        for (auto &r : runs) {
            if (r.pts.size() < 2) continue;
            // a later term's way joins this run at a point of it: the run pulled in pieces that keep that point
            std::vector<size_t> cut = {0};
            for (size_t k = 1; k + 1 < r.pts.size(); ++k) for (V jq : junctions) if (dist(r.pts[k], jq) < 1e-9) { cut.push_back(k); break; }
            cut.push_back(r.pts.size() - 1);
            for (size_t c = 0; c + 1 < cut.size(); ++c) {
                std::vector<V> seg(r.pts.begin() + cut[c], r.pts.begin() + cut[c + 1] + 1);
                if (seg.size() < 2) continue;
                Path P = pull(seg, net, w, r.L);
                if (!trk_ok(r.L, P, net, w)) { if (getenv("FIELD_ROUNDS")) fprintf(stderr, "  maze: run on %d does not fit\n", r.L); return false; }
                laid.push_back({r.L, P});
            }
        }
        std::sort(vias_at.begin(), vias_at.end(), [](V a, V b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
        vias_at.erase(std::unique(vias_at.begin(), vias_at.end(), [](V a, V b) { return dist(a, b) < 1e-9; }), vias_at.end());
        for (V q : vias_at) if (!via_ok(q, net, own)) { if (getenv("FIELD_ROUNDS")) fprintf(stderr, "  maze: via does not fit\n"); return false; }
        for (auto &[L, P] : laid) add_trk(L, P, net, w);
        for (V q : vias_at) add_via(q, net, 1);
        return true;
    }

    // a ground pad with no place for its via: the nearest place one fits, found by a maze on the front from the
    // pad (out to `reach`), and a front track to it.  True when laid.
    bool maze_ground(int net, int pi, double res, double reach, long budget) {
        const Pad &p = pad(pi); const int GL = p.back && back_L >= 0 ? back_L : F;   // (a back pad: its via found on the back)
        double w = stub_w(net, &p), infl = K.CLR + w / 2 + res * 0.3;
        Box wb = p.shape.bb.grown(reach), ob = bd->box;
        double x0 = std::max(wb.x0, ob.x0 + K.EDGE), y0 = std::max(wb.y0, ob.y0 + K.EDGE), x1 = std::min(wb.x1, ob.x1 - K.EDGE), y1 = std::min(wb.y1, ob.y1 - K.EDGE);
        if (x1 <= x0 || y1 <= y0) return false;
        int nx = (int)((x1 - x0) / res) + 1, ny = (int)((y1 - y0) / res) + 1; size_t NC = (size_t)nx * ny;
        auto xy = [&](size_t c) { return V(x0 + (double)(c % nx) * res, y0 + (double)(c / nx) * res); };
        std::vector<char> ok(NC, 0);
        for (size_t c = 0; c < NC; ++c) ok[c] = bd->region.point_free(xy(c), K.EDGE + w / 2) ? 1 : 0;
        const auto &Ls = st.l[st.map[GL]];
        for (size_t i = 0; i < Ls.s.size(); ++i) {
            if (!Ls.alive[i] || Ls.net[i] == net) continue;
            const double infl_i = infl + st.pair_clr(K.CLR, net, Ls.net[i]) - K.CLR;
            Box b = Ls.s[i].bb.grown(infl_i);
            int ix0 = std::max(0, (int)std::ceil((b.x0 - x0) / res)), ix1 = std::min(nx - 1, (int)std::floor((b.x1 - x0) / res));
            int iy0 = std::max(0, (int)std::ceil((b.y0 - y0) / res)), iy1 = std::min(ny - 1, (int)std::floor((b.y1 - y0) / res));
            for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) { size_t c = (size_t)iy * nx + ix; if (ok[c] && d_pt_shape(xy(c), Ls.s[i]) <= infl_i) ok[c] = 0; }
        }
        std::vector<double> g(NC, 1e300); std::vector<long> prev(NC, -1);
        typedef std::pair<double, long> QE; std::priority_queue<QE, std::vector<QE>, std::greater<QE>> hq;
        for (size_t c = 0; c < NC; ++c) if (d_pt_shape(xy(c), p.shape) <= 1e-9) { ok[c] = 1; g[c] = 0; hq.push({0, (long)c}); }
        static const int DY[8] = {0, 1, 0, -1, 1, 1, -1, -1}, DX[8] = {1, 0, -1, 0, 1, -1, 1, -1};
        static const double CST[8] = {1, 1, 1, 1, 1.4142, 1.4142, 1.4142, 1.4142};
        long hit = -1, nexp = 0;
        while (!hq.empty()) {
            auto [gc, c] = hq.top(); hq.pop(); if (gc > g[c]) continue;
            V q = xy((size_t)c);
            if (d_pt_shape(q, p.shape) > K.VD / 2 - 1e-6 && via_ok(q, net, pi)) { hit = c; break; }
            if (++nexp > budget) break;
            int cy = (int)(c / nx), cx = (int)(c % nx);
            for (int d = 0; d < 8; ++d) { int y2 = cy + DY[d], x2 = cx + DX[d]; if (y2 < 0 || y2 >= ny || x2 < 0 || x2 >= nx) continue;
                size_t c2 = (size_t)y2 * nx + x2; if (!ok[c2]) continue; double ng = gc + CST[d];
                if (ng < g[c2] - 1e-9) { g[c2] = ng; prev[c2] = c; hq.push({ng, (long)c2}); } }
        }
        if (hit < 0) return false;
        std::vector<V> pts; for (long c = hit; c >= 0; c = prev[c]) pts.push_back(xy((size_t)c));
        std::reverse(pts.begin(), pts.end()); pts[0] = p.c();
        V vq = pts.back();
        if (pts.size() < 2) return false;
        Path P = pull(pts, net, w, GL);
        if (!trk_ok(GL, P, net, w)) return false;
        add_trk(GL, P, net, w); add_via(vq, net, 2);
        return true;
    }

    // marked nets, then the chart-independent stage (Field.run up to the planning loop)
    void prepare(const std::vector<std::string> &marked_order) {
        std::vector<int> mk;
        for (auto &n : marked_order) { auto it = bd->net_id.find(n); if (it != bd->net_id.end() && !bd->byn[it->second].empty()) mk.push_back(it->second); }
        std::stable_sort(mk.begin(), mk.end(), [&](int a, int b) { return bd->byn[a].size() > bd->byn[b].size(); });
        for (int net : mk) {
            bool ok = front_route(net); marked_ok[net] = ok;
            if (ok && bd->is_signal[net]) done += (int)bd->byn[net].size() - 1;   // (a marked rail's joins count too)
            // a wide rail sent to the front first that found no front path: planned as any rail after (at its width,
            // on the layers that work; the maze last), never left out for being wide
            if (!ok && front_auto.count(net)) { marked.erase(net); marked_ok.erase(net); }
        }
        if (front_ways && opt->front_way > 0)   // hops or lanes share the front: each surface pad's way out (a stub's room
            for (auto &p : bd->pads) {           // along its axis) kept for its net until that net plans
                if (p.tht || p.net < 0 || p.net == bd->nc_net || marked.count(p.net) || p.elong < 1.2) continue;
                if (bd->is_signal[p.net] && !opt->front_way_signals) continue;   // (the plane pads': their vias come last)
                Path sp = Path::seg(p.c(), p.c() + p.ax * (p.half + opt->front_way));
                resv[p.net].push_back({F, st.add(F, Shape::track(sp, K.W / 2), p.net)});
            }
        fanout();
    }

    void plan_all() {
        auto span = [&](int n) {
            double xa = 1e300, xb = -1e300, ya = 1e300, yb = -1e300;
            for (int pi : bd->byn[n]) { xa = std::min(xa, pad(pi).x); xb = std::max(xb, pad(pi).x); ya = std::min(ya, pad(pi).y); yb = std::max(yb, pad(pi).y); }
            return (xb - xa) + (yb - ya);
        };
        auto key1 = [&](int n) { double m = 9; bool any = false; for (int pi : bd->byn[n]) if (!pad(pi).tht) { m = any ? std::min(m, pad(pi).mind) : pad(pi).mind; any = true; } return m; };
        std::vector<int> sig, rails;
        for (int n : term_order) (bd->is_rail[n] ? rails : sig).push_back(n);
        std::stable_sort(sig.begin(), sig.end(), [&](int a, int b) { double ka = key1(a), kb = key1(b); if (ka != kb) return ka < kb; return span(a) < span(b); });
        std::stable_sort(rails.begin(), rails.end(), [&](int a, int b) { return span(a) < span(b); });
        std::vector<int> base = sig; base.insert(base.end(), rails.begin(), rails.end());
        std::vector<int> order;
        for (int n : first) if (has_terms[n] && pins.count(n)) order.push_back(n);   // a band net that failed goes first among them
        for (int n : pinned_order) if (has_terms[n] && std::find(order.begin(), order.end(), n) == order.end()) order.push_back(n);
        for (int n : first) if (has_terms[n] && !pins.count(n)) order.push_back(n);   // then the other failed nets
        for (int n : base) if (std::find(first.begin(), first.end(), n) == first.end() && !pins.count(n)) order.push_back(n);
        stage = 1; planned_order = order;
        plan_list(order);
        power();
    }
    // ---- egress guard: the pads not yet planned keep a matching to via sites; a net's dot is taken only if that
    // matching re-solves around it (sites are swapped, not owned)
    struct Eg { std::vector<V> sites; std::vector<std::vector<int>> cand, dpads; std::vector<int> dnet; std::vector<char> done;
                std::vector<std::vector<int>> valid; int base = 0; int net = -1; } eg; bool eg_on = false;
    int eg_match(const std::set<int> &ban) const {
        std::vector<int> owner(eg.sites.size(), -1); std::vector<int> seen(eg.sites.size(), -1); int stamp = 0, n = 0;
        std::function<bool(int)> aug = [&](int d) {
            for (int si : eg.valid[d]) { if (seen[si] == stamp || ban.count(si)) continue; seen[si] = stamp;
                if (owner[si] < 0 || aug(owner[si])) { owner[si] = d; return true; } }
            return false;
        };
        for (size_t d = 0; d < eg.dpads.size(); ++d) { if (eg.done[d] || eg.dnet[d] == eg.net) continue; ++stamp; if (aug((int)d)) ++n; }
        return n;
    }
    void eg_prepare(int net) {   // the sites each pad not yet planned can use now, and how many pads they match
        eg.net = net; eg.valid.assign(eg.dpads.size(), {});
        for (size_t d = 0; d < eg.dpads.size(); ++d) { if (eg.done[d] || eg.dnet[d] == net) continue;
            for (int si : eg.cand[d]) if (via_ok(eg.sites[si], eg.dnet[d], eg.dpads[d])) eg.valid[d].push_back(si); }
        eg.base = eg_match({});
    }
    bool eg_allows(V q) const {
        std::set<int> ban; for (size_t si = 0; si < eg.sites.size(); ++si) if (dist(eg.sites[si], q) < K.VV - 1e-9) ban.insert((int)si);
        if (ban.empty()) return true;
        return eg_match(ban) >= eg.base;
    }
    void plan_list(const std::vector<int> &order) {
        for (int net : order) {
            int nt = (int)terms[net].size();
            if (nt < 2) { release(net); continue; }
            if (eg_on) eg_prepare(net);
            int got = plan_net(net); done += got; got_by[net] = got;
            if (eg_on) for (size_t d = 0; d < eg.dnet.size(); ++d) if (eg.dnet[d] == net) eg.done[d] = 1;
            if (got < nt - 1) failed.push_back({net, nt - 1 - got});
        }
    }

    // the hints a plan leaves for the next: each net's first spine (view and lane) and its dots
    std::map<int, Hint> make_hints() const {
        std::map<int, Hint> h;
        for (auto &l : lanes) { int n = std::get<0>(l); if (!h.count(n)) { Hint x; x.sw = std::get<1>(l); x.vt = std::get<2>(l); h[n] = x; } }
        for (auto &v : vias) if (v.kind == 0 && h.count(v.net)) h[v.net].dots.push_back(v.p);
        return h;
    }
    // ---- rounded joins: where a hop (or a front stub) meets the next copper at a via, the via moves back along the
    // straight by the fillet's tangent length and the next layer's copper turns in on one arc of the fillet radius
    // (a via joins every layer, so seen from above the copper turns a curve, not a corner).  Kept only where every
    // clearance holds.  Returns (joins, filleted).
    std::pair<int, int> round_joins(double rad) {
        int joins = 0, done_n = 0;
        auto ends_at = [&](const Path &p, V q) -> int { if (p.p.empty()) return 0; if (dist(p.p.front().a, q) < 1e-6) return 1; if (dist(p.p.back().b, q) < 1e-6) return 2; return 0; };
        for (size_t vi = 0; vi < vias.size(); ++vi) {
            ViaRec &v = vias[vi]; if (v.kind > 1) continue;
            std::vector<size_t> at; for (size_t ti = 0; ti < tracks.size(); ++ti) if (tracks[ti].net == v.net && tracks[ti].path.length() > 1e-6 && ends_at(tracks[ti].path, v.p)) at.push_back(ti);
            if (at.size() != 2 || tracks[at[0]].L == tracks[at[1]].L) continue;
            // A: the straight the via moves back along (a hop or a stub: one line); B: the copper that turns
            auto dir_in = [&](const TrackRec &t) { const Path &p = t.path; return ends_at(p, v.p) == 2 ? std::make_pair(p.p.back(), true) : std::make_pair(p.p.front(), false); };
            size_t ia = at[0], ib = at[1];
            auto pa = dir_in(tracks[ia]), pb = dir_in(tracks[ib]);
            bool la = !pa.first.arc, lb = !pb.first.arc;
            if (!la && !lb) continue;
            if (!la || (lb && tracks[ib].L == HOP && tracks[ia].L == LANE) || (lb && tracks[ib].L == F && tracks[ia].L != F)) { std::swap(ia, ib); std::swap(pa, pb); }
            if (pa.first.arc) continue;
            const Prim qa = pa.first, qb = pb.first;
            V dA = pa.second ? unit(qa.b - qa.a) : unit(qa.a - qa.b);                      // into the via along A
            V dB = pb.second ? -qb.tangent(1) : qb.tangent(0);                              // out of the via along B
            double cr = cross(dA, dB), th = dm::atan2(std::fabs(cr), dot(dA, dB));
            if (th < dm::radians(10) || th > dm::radians(170)) continue;
            ++joins;
            for (double rr : {rad, rad / 2}) {
                double t = rr * dm::tan(th / 2);
                // A made to end at the via, B to start there (each reversed if need be, and back after)
                Path A2 = pa.second ? tracks[ia].path : tracks[ib == ia ? ia : ia].path.reversed();
                Path B2 = pb.second ? tracks[ib].path.reversed() : tracks[ib].path;
                if (!pa.second) A2 = tracks[ia].path.reversed(); else A2 = tracks[ia].path;
                const Prim la = A2.p.back();
                if (la.arc || la.length() < t + 0.05 || B2.length() < t + 0.05) continue;
                V Vn = v.p - dA * t; A2.p.back().b = Vn;
                // B cut back by t along itself (over as many of its pieces as that takes); the fillet a biarc from Vn
                V Q, tq; Path rest; double acc = 0; size_t k0 = 0;
                while (k0 < B2.p.size() && acc + B2.p[k0].length() < t) { acc += B2.p[k0].length(); ++k0; }
                if (k0 >= B2.p.size()) continue;
                { const Prim &q = B2.p[k0]; double f = (t - acc) / std::max(q.length(), 1e-12); Prim r2;
                  if (!q.arc) { r2 = Prim::line(q.a + (q.b - q.a) * f, q.b); }
                  else { r2 = Prim::arc_ang(q.c, q.r, q.a0 + q.sw * f, q.sw * (1 - f)); r2.b = q.b; }
                  Q = r2.a; tq = r2.tangent(0); if (r2.length() > 1e-6) rest.p.push_back(r2); }
                for (size_t k = k0 + 1; k < B2.p.size(); ++k) rest.p.push_back(B2.p[k]);
                std::vector<Prim> bi; if (!biarc(Vn, dA, Q, tq, bi)) continue;
                Path B3; for (auto &q : bi) B3.p.push_back(q); B3.p.back().b = Q; for (auto &q : rest.p) B3.p.push_back(q);
                if (!pa.second) A2 = A2.reversed();
                if (pb.second) B3 = B3.reversed();
                // take the old copper out, test the new, put back whichever holds
                TrackRec &A = tracks[ia], &B = tracks[ib];
                st.kill(A.L, A.si); st.kill(B.L, B.si); for (int L = 0; L < NLAYERS; ++L) st.kill(L, v.si[L]);
                auto &cell = vgrid[vcell(v.p)]; for (size_t i2 = 0; i2 < cell.size(); ++i2) if (cell[i2].second == v.net && cell[i2].first == v.p) { cell.erase(cell.begin() + i2); break; }
                bool ok = via_ok(Vn, v.net, bd->byn[v.net]) && trk_ok(A.L, A2, v.net, A.w) && trk_ok(B.L, B3, v.net, B.w);
                if (ok) { A.path = A2; B.path = B3; v.p = Vn; }
                A.si = st.add(A.L, Shape::track(A.path, A.w / 2), v.net); B.si = st.add(B.L, Shape::track(B.path, B.w / 2), v.net);
                Shape d = Shape::disk(v.p, K.VD / 2); for (int L = 0; L < NLAYERS; ++L) v.si[L] = st.add(L, d, v.net);
                vgrid[vcell(v.p)].push_back({v.p, v.net});
                if (ok) { ++done_n; break; }
            }
        }
        return {joins, done_n};
    }

    // ---- incremental retries: rip up what was planned for some nets and plan them again
    void rip(const std::set<int> &nets, bool ground_dots) {
        auto gone_v = [&](const ViaRec &v) { return v.stage == 1 && (nets.count(v.net) || (ground_dots && v.kind == 2)); };
        auto gone_t = [&](const TrackRec &t) { return t.stage == 1 && (nets.count(t.net) || (ground_dots && !bd->is_signal[t.net])); };
        for (auto &t : tracks) if (gone_t(t) && t.si >= 0) st.kill(t.L, t.si);
        for (auto &v : vias) if (gone_v(v)) {
            for (int L = 0; L < NLAYERS; ++L) if (v.si[L] >= 0) st.kill(L, v.si[L]);
            auto &cell = vgrid[vcell(v.p)];
            for (size_t i = 0; i < cell.size(); ++i) if (cell[i].second == v.net && cell[i].first == v.p) { cell.erase(cell.begin() + i); break; }
        }
        tracks.erase(std::remove_if(tracks.begin(), tracks.end(), gone_t), tracks.end());
        vias.erase(std::remove_if(vias.begin(), vias.end(), gone_v), vias.end());
        for (int n : nets) {
            done -= got_by[n]; got_by.erase(n); netlog.erase(n); trees.erase(n);
            failed.erase(std::remove_if(failed.begin(), failed.end(), [&](const std::pair<int, int> &x) { return x.first == n; }), failed.end());
            lanes.erase(std::remove_if(lanes.begin(), lanes.end(), [&](const std::tuple<int, bool, double, double, double> &l) { return std::get<0>(l) == n; }), lanes.end());
            // its places on the ring of dots kept for it again
            for (int pi : bd->byn[n]) { auto rd = ring_dot.find(pi); if (rd == ring_dot.end()) continue;
                auto &r = resv[n];
                for (V q : rd->second) { for (int L = 0; L < NLAYERS; ++L) r.push_back({L, st.add(L, Shape::disk(q, K.VD / 2), n)}); rvias[vcell(q)].push_back({q, n}); } }
        }
        if (ground_dots) nodot.clear();
    }
    // nets whose planned copper lies within one of the boxes (in planning order)
    std::vector<int> nets_in(const std::vector<Box> &bs, const std::set<int> &skip) const {
        std::set<int> hit;
        auto meets = [&](const Box &q) { for (auto &b : bs) if (b.meets(q)) return true; return false; };
        for (auto &t : tracks) if (t.stage == 1 && bd->is_signal[t.net] && !skip.count(t.net) && !hit.count(t.net) && meets(Shape::track(t.path, t.w / 2).bb)) hit.insert(t.net);
        for (auto &v : vias) if (v.stage == 1 && bd->is_signal[v.net] && !skip.count(v.net) && !hit.count(v.net)) { Box vb; vb.add(v.p - V(K.VD / 2, K.VD / 2)); vb.add(v.p + V(K.VD / 2, K.VD / 2)); if (meets(vb)) hit.insert(v.net); }
        std::vector<int> out; for (int n : planned_order) if (hit.count(n)) out.push_back(n);
        return out;
    }
    // one incremental round: the nets in `first` (the failed ones, in the order they failed) plan first, after
    // ripping up the nets planned near their pads (a box round each net's pads, grown by the margin); then those nets
    // again, in their order; then the ground dots (a ground pad without a via gets its via before the signals)
    void retry_incremental(double margin, const std::vector<int> &first_nets) {
        std::set<int> fail(first_nets.begin(), first_nets.end());
        std::vector<Box> bs;
        for (int n : first_nets) { Box b; for (int pi : bd->byn[n]) b.add(pad(pi).c()); if (!b.empty()) bs.push_back(b.grown(margin)); }
        std::vector<std::pair<int, int>> nd; for (auto &x : nodot) nd.push_back({std::get<0>(x), std::get<1>(x)});
        for (auto &[n, pi] : nd) { Box b; b.add(pad(pi).c()); bs.push_back(b.grown(margin)); }
        if (bs.empty()) return;
        std::set<int> skip = fail; for (auto &[n, g] : pins) skip.insert(n); for (int n : marked) skip.insert(n);
        std::vector<int> near = nets_in(bs, skip);
        std::set<int> all = fail; for (int n : near) all.insert(n);
        rip(all, true);
        for (auto &[n, pi] : nd) for (auto &[gn, c] : power_want) if (gn == n && std::find(c.begin(), c.end(), pi) != c.end()) { if (place_dot(c, n, 2)) placed_first.insert(c[0]); }
        std::vector<int> order = first_nets;
        for (int n : near) order.push_back(n);
        plan_list(order);
        power();
    }
    // ---- negotiation: a net that found no lane between its terminals names the nets holding the room there; it
    // and they are ripped up and planned again together, it first.  Kept only if the board gains; a net ripped
    // twice keeps its copper after (the history: no endless swapping).  Only the group, never the board.
    std::map<int, int> ripped_times;
    std::vector<int> holders(int n, int k) const { return holders(n, k, opt->negotiate_near); }
    std::vector<int> holders(int n, int k, bool near) const {
        Box b; for (int pi : bd->byn[n]) b.add(pad(pi).c()); b = b.grown(1.0);
        std::map<int, double> len;
        for (auto &t : tracks) { if (t.stage != 1 || t.net == n || !bd->is_signal[t.net] || pins.count(t.net) || marked.count(t.net)) continue;
            for (auto &q : t.path.p) { V m = q.at(0.5); if (m.x >= b.x0 && m.x <= b.x1 && m.y >= b.y0 && m.y <= b.y1) len[t.net] += q.length(); } }
        for (auto &v : vias) if (v.stage == 1 && v.net != n && bd->is_signal[v.net] && !pins.count(v.net) && v.p.x >= b.x0 && v.p.x <= b.x1 && v.p.y >= b.y0 && v.p.y <= b.y1) len[v.net] += 0.5;
        // the nets holding the room round its pads come first: there its pin's way out (its dots) is taken
        // (a fine-pitch pin loses every dot to its neighbours' stubs, vias and hops planned before it)
        double R = opt->egress_reach;
        for (int pi : bd->byn[n]) { if (!near) break;
            const Pad &p = pad(pi); Box pb; pb.add(p.c()); pb = pb.grown(std::max(p.w, p.h) / 2 + R);
            for (auto &t : tracks) { if (t.stage != 1 || t.net == n || !bd->is_signal[t.net] || pins.count(t.net) || marked.count(t.net)) continue;
                for (auto &q : t.path.p) { V m = q.at(0.5); if (dist(m, p.c()) < std::max(p.w, p.h) / 2 + R || (q.length() > 0.5 && d_pt_prim(p.c(), q) < std::max(p.w, p.h) / 2 + R)) len[t.net] += 100; } }
            for (auto &v : vias) if (v.stage == 1 && v.net != n && bd->is_signal[v.net] && !pins.count(v.net) && dist(v.p, p.c()) < std::max(p.w, p.h) / 2 + R) len[v.net] += 100;
        }
        std::vector<std::pair<double, int>> o; for (auto &[m, l] : len) { auto rt = ripped_times.find(m); if (rt == ripped_times.end() || rt->second < 2) o.push_back({-l, m}); }
        std::sort(o.begin(), o.end());
        std::vector<int> out; for (size_t i = 0; i < o.size() && (int)i < k; ++i) out.push_back(o[i].second);
        return out;
    }
    std::set<int> placed_first;   // ground pads whose via was placed before the signals (power() skips them)
};

// ============================================================================================ density

static void density(const Field &f, const Chart &ch, const Board &bd, Plan &out) {
    double us0 = 1e300, us1 = -1e300, vs0 = 1e300, vs1 = -1e300;
    for (auto &p : bd.pads) { double u, v; ch.fwd(p.c(), u, v); us0 = std::min(us0, u); us1 = std::max(us1, u); vs0 = std::min(vs0, v); vs1 = std::max(vs1, v); }
    double PITCH = f.K.PITCH, per = ch.periodic;
    auto cut_len = [&](const Path &cut) {   // the length of the cut inside the region, sampled every 0.05 mm
        double L = cut.length(); int n = std::max(1, (int)std::ceil(L / 0.05)); double step = L / n, in = 0;
        for (int i = 0; i < n; ++i) { V q = cut.at_len((i + 0.5) * step); if (bd.region.point_free(q, bd.region.edge)) in += step; }
        return in;
    };
    for (int fam = 0; fam < 2; ++fam) {
        int L = fam == 0 ? LANE : HOP;
        double lo = fam == 0 ? us0 : vs0, hi = fam == 0 ? us1 : vs1;
        double peak = 0; int used_at = 0; double cap_at = 0;
        for (int i = 1; i < 59; ++i) {
            double c = lo + i * ((hi - lo) / 59.0);
            Path cut;
            if (fam == 0) cut = per > 0 ? Path::seg(ch.inv(c, 0.5), ch.inv(c, 90)) : Path::seg(ch.inv(c, vs0 - 60), ch.inv(c, vs1 + 60));
            else cut = per > 0 ? ch.lane(0, per, c) : ch.lane(us0 - 60, us1 + 60, c);
            double len = cut_len(cut);
            if (len < 1) continue;
            double cap = len / PITCH; int used = 0; Shape cs = Shape::track(cut, 0);
            for (auto &t : f.tracks) {
                if (t.L != L || t.path.p.size() < 1) continue;
                Shape ts = Shape::track(t.path, 0);
                if (closer(cs, ts, 1e-9)) ++used;
            }
            if (used / cap > peak) { peak = used / cap; used_at = used; cap_at = cap; }
        }
        if (fam == 0) { out.lanes_busiest_cut = used_at; out.lanes_room_there = (int)dm::pyround(cap_at); }
        else { out.hops_busiest_cut = used_at; out.hops_room_there = (int)dm::pyround(cap_at); }
    }
}

// ============================================================================================ the planner

// the room report on a field: lanes counted across hops, hops across whole lanes
static void density_field(const Field &f, const FieldGrid &g, const Board &bd, Plan &out) {
    double vs0 = 1e300, vs1 = -1e300;
    for (auto &p : bd.pads) { double v = g.level(p.c()); vs0 = std::min(vs0, v); vs1 = std::max(vs1, v); }
    double PITCH = f.K.PITCH;
    auto cut_len = [&](const Path &cut) {
        double L = cut.length(); int n = std::max(1, (int)std::ceil(L / 0.05)); double step = L / n, in = 0;
        for (int i = 0; i < n; ++i) { V q = cut.at_len((i + 0.5) * step); if (bd.region.point_free(q, bd.region.edge)) in += step; }
        return in;
    };
    auto count = [&](const Path &cut, int L, int &used, double &cap) {
        cap = cut_len(cut) / PITCH; used = 0; if (cap * PITCH < 1) return false;
        Shape cs = Shape::track(cut, 0);
        for (auto &t : f.tracks) { if (t.L != L || t.path.p.empty()) continue; if (closer(cs, Shape::track(t.path, 0), 1e-9)) ++used; }
        return true;
    };
    double peak = 0; int ua = 0; double ca = 0;
    for (int k = 0; k < g.nshapes(); ++k) {
        double u0, u1; g.shape_range(k, u0, u1);
        for (int i = 1; i < 40; ++i) {
            double u = u0 + (u1 - u0) * i / 40.0; V F0, n; int s;
            if (!g.hop_ray(u, F0, n, s)) continue;
            double e = std::min(g.hop_end(u), 90.0); if (e < 1) continue;
            int used; double cap; if (!count(Path::seg(F0, F0 + n * e), LANE, used, cap)) continue;
            if (used / cap > peak) { peak = used / cap; ua = used; ca = cap; }
        }
    }
    out.lanes_busiest_cut = ua; out.lanes_room_there = (int)dm::pyround(ca);
    peak = 0; ua = 0; ca = 0;
    for (int i = 1; i < 30; ++i) {
        double v = vs0 + (vs1 - vs0) * i / 30.0;
        const LaneSet &L = g.lanes(v);
        for (auto &c : L.comps) {
            Path P; P.p = c.p; int used; double cap;
            if (!count(P, HOP, used, cap)) continue;
            if (used / cap > peak) { peak = used / cap; ua = used; ca = cap; }
        }
    }
    out.hops_busiest_cut = ua; out.hops_room_there = (int)dm::pyround(ca);
}

// a field moved, turned and scaled as a whole (scale applies to the shapes, never the pitch)
FieldSpec place_field(const FieldSpec &f, V at, double rot_deg, double scale) {
    FieldSpec o = f; double a = dm::radians(rot_deg), c = dm::cos(a), s = dm::sin(a);
    auto P = [&](V p) { return at + V(p.x * c - p.y * s, p.x * s + p.y * c) * scale; };
    for (auto &sh : o.shapes) {
        sh.at = P(sh.at);
        for (auto &q : sh.points) q = P(q);
        for (auto &q : sh.polyline) q = P(q);
        sh.radius *= scale;
        for (auto &q : sh.pieces) {
            if (!q.arc) q = Prim::line(P(q.a), P(q.b));
            else q = Prim::arc_cse(P(q.c), P(q.a), P(q.b), q.sw > 0);
        }
    }
    return o;
}

// the self-check: a net's copper joined by geometry alone.  Items are its pads (front, or every layer for a
// through-hole pad), its tracks (on their layer) and its vias (every layer); two join when they share a layer and
// their copper touches.  Per net: how many of its pads' joins the copper really makes (pads - groups).
static std::map<std::string, int> joins_by_copper(const Board &bd, const Plan &pl, double via_d) {
    struct It { int lay; Shape s; Box bb; };
    std::map<std::string, std::vector<It>> by; std::map<std::string, int> npads;
    for (auto &p : bd.pads) {
        if (p.net < 0 || p.net >= (int)bd.net_names.size() || bd.byn[p.net].empty()) continue;
        const std::string &nm = bd.net_names[p.net];
        by[nm].push_back({bd.pad_bits(p), p.shape, p.shape.bb}); npads[nm] += 1;
    }
    for (auto &n : pl.nets) {
        for (auto &t : n.tracks) { if (t.layer < 0 || t.layer >= NLAYERS) continue; Shape s = Shape::track(t.path, t.width / 2); by[n.name].push_back({bd.bit(t.layer), s, s.bb}); }
        for (auto &v : n.vias) { Shape s = Shape::disk(v.at, via_d / 2); by[n.name].push_back({7, s, s.bb}); }
    }
    std::map<std::string, int> out;
    for (auto &[net, items] : by) {
        int n = (int)items.size(); std::vector<int> par(n); for (int i = 0; i < n; ++i) par[i] = i;
        auto find = [&](int i) { while (par[i] != i) { par[i] = par[par[i]]; i = par[i]; } return i; };
        for (int i = 0; i < n; ++i) for (int j = i + 1; j < n; ++j) {
            if (!(items[i].lay & items[j].lay)) continue;
            if (!items[i].bb.grown(1e-3).meets(items[j].bb)) continue;
            if (find(i) == find(j)) continue;
            if (d_shape(items[i].s, items[j].s) <= 1e-3) par[find(i)] = find(j);
        }
        int np = npads[net]; std::set<int> groups; for (int i = 0; i < np; ++i) groups.insert(find(i));
        out[net] = np - (int)groups.size();
    }
    return out;
}

// ground: a pad reaches the plane when its copper (front tracks, as joined above) holds a via or a through-hole pad
// of the net (both pass through the plane layer).  Returns the pads that do not, as indices into bd.pads.
static std::vector<int> ground_unreached(const Board &bd, const Plan &pl, double via_d, int gnd) {
    std::vector<int> out; if (gnd < 0 || gnd >= (int)bd.byn.size()) return out;
    const std::string &nm = bd.net_names[gnd];
    struct It { int lay; Shape s; Box bb; bool plane; int pad; };
    std::vector<It> items;
    for (int pi : bd.byn[gnd]) { const Pad &p = bd.pads[pi]; items.push_back({bd.pad_bits(p), p.shape, p.shape.bb, p.tht, pi}); }
    for (auto &n : pl.nets) if (n.name == nm) {
        for (auto &t : n.tracks) { if (t.layer < 0 || t.layer >= NLAYERS) continue; Shape sh = Shape::track(t.path, t.width / 2); items.push_back({bd.bit(t.layer), sh, sh.bb, false, -1}); }
        for (auto &v : n.vias) { Shape sh = Shape::disk(v.at, via_d / 2); items.push_back({7, sh, sh.bb, true, -1}); }
    }
    int n = (int)items.size(); std::vector<int> par(n); for (int i = 0; i < n; ++i) par[i] = i;
    auto find = [&](int i) { while (par[i] != i) { par[i] = par[par[i]]; i = par[i]; } return i; };
    for (int i = 0; i < n; ++i) for (int j = i + 1; j < n; ++j) {
        if (!(items[i].lay & items[j].lay) || !items[i].bb.grown(1e-3).meets(items[j].bb) || find(i) == find(j)) continue;
        if (d_shape(items[i].s, items[j].s) <= 1e-3) par[find(i)] = find(j);
    }
    std::set<int> reach; for (int i = 0; i < n; ++i) if (items[i].plane) reach.insert(find(i));
    for (int i = 0; i < n; ++i) if (items[i].pad >= 0 && !reach.count(find(i))) out.push_back(items[i].pad);
    return out;
}

std::vector<std::pair<std::string, std::string>> ground_unreached(const Scene &sc, const Plan &pl) {
    Board bd; bd.build(sc); std::vector<std::pair<std::string, std::string>> out;
    for (auto &n : sc.nets) if (n.cls == NetIn::GROUND) { auto it = bd.net_id.find(n.name); if (it == bd.net_id.end()) continue;
        for (int pi : ground_unreached(bd, pl, sc.rules.via, it->second)) out.push_back({bd.pads[pi].ref, bd.pads[pi].num}); }
    return out;
}

std::map<std::string, int> copper_joins(const Scene &sc, const Plan &pl) { Board bd; bd.build(sc); return joins_by_copper(bd, pl, sc.rules.via); }

// the ground plane: antipads (a via or through-hole pad of another net, grown by the clearance) cut it; the share
// of the board's plane they remove (sampled on a 0.1 mm grid inside the outline) and the longest slot of antipads
// that touch (its extent end to end, the antipads' radii included)
static Plan::PlaneReport plane_report(const Board &bd, const Plan &pl, const Consts &K, int ground) {
    Plan::PlaneReport r;
    struct D { V c; double rad; };
    std::vector<D> ds;
    for (auto &n : pl.nets) { auto it = bd.net_id.find(n.name); if (it != bd.net_id.end() && it->second == ground) continue;
        for (auto &v : n.vias) ds.push_back({v.at, K.VD / 2 + K.CLR}); }
    for (auto &p : bd.pads) if (p.tht && p.net != ground) ds.push_back({p.c(), std::max(p.w, p.h) / 2 + K.CLR});
    for (size_t i = 0; i < bd.hole_at.size(); ++i) ds.push_back({bd.hole_at[i], bd.hole_d[i] / 2 + K.HOLE_CLR});
    r.antipads = (int)ds.size();
    if (ds.empty()) return r;
    // area: a grid of cells, each antipad marking the cells whose centre it covers
    const double h = 0.1; Box bb = bd.box; int nx = (int)std::ceil((bb.x1 - bb.x0) / h), ny = (int)std::ceil((bb.y1 - bb.y0) / h);
    std::vector<char> cut((size_t)nx * ny, 0);
    for (auto &d : ds) {
        int ix0 = std::max(0, (int)std::floor((d.c.x - d.rad - bb.x0) / h)), ix1 = std::min(nx - 1, (int)std::ceil((d.c.x + d.rad - bb.x0) / h));
        int iy0 = std::max(0, (int)std::floor((d.c.y - d.rad - bb.y0) / h)), iy1 = std::min(ny - 1, (int)std::ceil((d.c.y + d.rad - bb.y0) / h));
        for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) {
            V q(bb.x0 + (ix + 0.5) * h, bb.y0 + (iy + 0.5) * h);
            if (dist2(q, d.c) <= d.rad * d.rad) cut[(size_t)iy * nx + ix] = 1;
        }
    }
    long inside = 0, removed = 0;
    for (int iy = 0; iy < ny; ++iy) for (int ix = 0; ix < nx; ++ix) {
        V q(bb.x0 + (ix + 0.5) * h, bb.y0 + (iy + 0.5) * h);
        if (!bd.region.inside(q)) continue;
        ++inside; if (cut[(size_t)iy * nx + ix]) ++removed;
    }
    r.removed_pct = inside ? 100.0 * removed / inside : 0;
    // slots: antipads that touch, joined; each group's extent
    int n = (int)ds.size(); std::vector<int> par(n); for (int i = 0; i < n; ++i) par[i] = i;
    auto find = [&](int i) { while (par[i] != i) { par[i] = par[par[i]]; i = par[i]; } return i; };
    std::vector<int> order(n); for (int i = 0; i < n; ++i) order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return ds[a].c.x < ds[b].c.x; });
    double rmax = 0; for (auto &d : ds) rmax = std::max(rmax, d.rad);
    for (int a = 0; a < n; ++a) for (int b = a + 1; b < n; ++b) {
        const D &p = ds[order[a]], &q = ds[order[b]];
        if (q.c.x - p.c.x > 2 * rmax) break;
        if (dist(p.c, q.c) < p.rad + q.rad) par[find(order[a])] = find(order[b]);
    }
    std::map<int, std::vector<int>> groups; for (int i = 0; i < n; ++i) groups[find(i)].push_back(i);
    for (auto &[g, m] : groups) {
        if (m.size() < 2) continue;
        r.merged_groups += 1;
        for (size_t i = 0; i < m.size(); ++i) for (size_t j = i + 1; j < m.size(); ++j) {
            double L = dist(ds[m[i]].c, ds[m[j]].c) + ds[m[i]].rad + ds[m[j]].rad;
            if (L > r.longest_run_mm) { r.longest_run_mm = L; r.run_from = ds[m[i]].c; r.run_to = ds[m[j]].c; }
        }
    }
    return r;
}

static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

struct Planner::Impl {
    Scene sc, sc0; Board bd; Consts K; Chart ch; bool have_chart = false; ChartSpec chart_spec; std::string plane_net;   // sc0: the scene as given
    std::vector<std::pair<std::string, double>> region_nets;   // rails with a region of the power layer (and their widths)
    struct Regions { double x0 = 0, y0 = 0, res = 0.25; int nx = 0, ny = 0; std::vector<int> owner; std::map<int, std::vector<std::vector<V>>> loops; std::map<int, std::string> note; };
    std::unique_ptr<Regions> regions;
    std::vector<std::string> regions_tracks;   // rails the planning phase wanted on the plane but routed as tracks (no joined region at their width)
    std::function<void(const std::string &, int, int)> progress;
    std::vector<std::string> front_auto;   // wide rails sent to the front first (front_rails), not marked by the user
    std::unique_ptr<Field> base, base_reserve;
    double prep_secs = 0;
    std::unique_ptr<Grid> grid;
    FieldSpec field; bool use_field = false; V f_at; double f_rot = 0, f_scale = 1;
    std::vector<PinnedLane> pinned; std::vector<BandReport> bands; std::string pin_key;
    std::vector<HubDot> hub_dots;   // the hub's other pins: their places on the ring of dots
    bool warm = false; std::map<int, Field::Hint> last_hints;
    bool have_board_egress = false; EgressReport board_egress_memo;   // the board's own egress: the same for every chart
    bool have_last_egress = false; EgressReport last_egress;          // the last cold (or first warm) plan's egress
    bool opt_hub_escape = false, opt_centre_ring = false;
    bool opt_ring_inner = true;   // Options::hub_inner_to_part, kept here for make_grid   // warm start (dragging): the last plan's lanes and dots
    std::vector<std::unique_ptr<Chart>> pin_charts; std::map<int, std::unique_ptr<Grid>> pin_grids;
    // a hub whose centre is on a part: every pin of that part with a net gets its place on one ring of dots round the
    // hub, in pin order, far enough out that neighbouring pins' spokes (straight out from the centre) keep a via and
    // a clearance apart (the Keys rule, for every hub on a part, gathered or not)
    void centre_ring(V at, const std::set<std::string> &skip_refs) {
        std::map<std::string, int> cnt; std::map<std::string, V> fpc;
        for (auto &pd : sc.pads) { cnt[pd.ref] += 1; fpc[pd.ref] = V(pd.fx, pd.fy); }
        std::string ref; double b = 1.0;
        for (auto &[r, c] : cnt) if (c >= 4 && !skip_refs.count(r) && dist(fpc[r], at) < b) { b = dist(fpc[r], at); ref = r; }
        if (ref.empty()) return;
        double gap = K.VV + 0.06;
        std::vector<std::pair<double, const PadIn *>> ps; double rpin = 0, pitch = 1e300;
        for (auto &q : sc.pads) {
            if (q.ref != ref || q.net.empty() || q.net.rfind("unconnected", 0) == 0) continue;
            V d = V(q.x, q.y) - at; double dn = norm(d); if (dn < 0.3) continue;
            bool routed = false; for (auto &nn : sc.nets) if (nn.name == q.net) routed = true;
            if (!routed) continue;
            ps.push_back({dm::atan2(d.y, d.x), &q}); rpin = std::max(rpin, dn);
        }
        if (ps.size() < 4) return;
        std::sort(ps.begin(), ps.end(), [](auto &a, auto &c) { return a.first < c.first; });
        double RD = std::max(rpin + gap * 0.6, ps.size() * gap / dm::TWO_PI);
        size_t m = ps.size(), cut = 0; double wg = -1;
        for (size_t i = 0; i < m; ++i) { double g = dm::pymod(ps[(i + 1) % m].first - ps[i].first, dm::TWO_PI); if (g > wg) { wg = g; cut = (i + 1) % m; } }
        std::vector<double> arc; double a0 = ps[cut].first;
        for (size_t i = 0; i < m; ++i) arc.push_back(dm::pymod(ps[(cut + i) % m].first - a0, dm::TWO_PI) * RD);
        std::vector<double> sp = isotonic_spread(arc, gap);
        for (size_t i = 0; i < m; ++i) { const PadIn *q = ps[(cut + i) % m].second; HubDot h; h.ref = q->ref; h.num = q->num; h.net = q->net; h.hub = at; h.dot = at + polar(a0 + sp[i] / RD) * RD; h.soft = true; hub_dots.push_back(h); }
    }
    void make_grid() {
        pinned.clear(); bands.clear(); pin_grids.clear(); pin_charts.clear();
        if (!use_field) {
            grid.reset(new ChartGrid(&ch));
            hub_dots.clear();
            if (opt_centre_ring && ch.kind == Chart::HUB) centre_ring(ch.to_board(ch.hub), {});
            std::string key = "#"; for (auto &h : hub_dots) key += h.ref + "." + h.num + "|";
            if (key != pin_key) { pin_key = key; base.reset(); base_reserve.reset(); }
            return;
        }
        FieldSpec fs = place_field(field, f_at, f_rot, f_scale);
        BandOptions bo; bo.swappable = sc.swappable; for (auto &n : sc.nets) if (n.cls == NetIn::GROUND) bo.skip_nets.push_back(n.name);
        hub_dots.clear();
        pinned = build_bands(fs, sc.pads, K.PITCH, K.VV + 0.06, bands, bo, hub_dots);
        if (opt_centre_ring) {   // hubs on a part that no band gathers
            std::set<std::string> done_refs; for (auto &pl : pinned) if (!pl.pin_ref.empty()) done_refs.insert(pl.pin_ref);
            for (auto &h : hub_dots) done_refs.insert(h.ref);
            for (auto &sh : fs.shapes) if (sh.type == "hub") centre_ring(sh.at, done_refs);
        }
        std::string key; for (auto &pl : pinned) key += pl.net + "|";
        key += "#"; for (auto &h : hub_dots) key += h.ref + "." + h.num + "|";
        if (key != pin_key) { pin_key = key; base.reset(); base_reserve.reset(); }   // which nets fan depends on it
        // a hub whose pins a band gathers keeps field lanes off its part (its pins' centres and a dot beyond),
        // not off its rings: those are the band's own copper, planned first, and keep their ground themselves.  An
        // inner zone out to the first ring took every lane within it all round the hub, also where no ring runs, so
        // the part's other pins could leave only by long hops (G474: its east pins through the rings, its west row
        // at blend 6)
        for (auto &s : fs.shapes) if (s.type == "hub" && opt_ring_inner) {
            std::string ref; for (auto &pl : pinned) if (pl.has_dot && dist(pl.hub, s.at) < 1e-6) { ref = pl.pin_ref; break; }
            if (ref.empty()) continue;
            double reach = 0; for (auto &pd : sc.pads) if (pd.ref == ref) reach = std::max(reach, dist(V(pd.x, pd.y), s.at));
            double cap = reach + K.VD / 2 + K.CLR + K.W / 2;   // (the pins' centres, a dot's half and a clearance: the pads themselves keep lanes off them)
            if (s.inner < 0 || s.inner > cap) { s.inner = cap; }
        }
        // a hub whose centre is on a part (no inner zone given): its lanes start at the part's escape ring, the pins'
        // centres and a dot beyond; inside it there is no room for lanes, only for the pins' stubs out to their dots
        for (auto &s : fs.shapes) if (s.type == "hub" && s.inner < 0 && opt_hub_escape) {
            std::map<std::string, int> cnt; std::map<std::string, V> fpc;
            for (auto &pd : sc.pads) { cnt[pd.ref] += 1; fpc[pd.ref] = V(pd.fx, pd.fy); }
            std::string ref; double bd2 = 1.0;
            for (auto &[r, c] : cnt) if (c >= 4 && dist(fpc[r], s.at) < bd2) { bd2 = dist(fpc[r], s.at); ref = r; }
            if (ref.empty()) continue;
            double reach = 0; for (auto &pd : sc.pads) if (pd.ref == ref) reach = std::max(reach, dist(V(pd.x, pd.y), s.at));
            s.inner = reach + K.VD / 2 + K.CLR + K.W / 2;
        }
        for (auto &s : fs.shapes) if (s.band.on && s.inner < 0) {   // the band owns its corridor: the stroke's inner zone
            for (auto &b : bands) if (b.band == s.id && b.lanes > 0) s.inner = (b.lanes - 1) / 2.0 * b.pitch + b.pitch / 2 + K.PITCH;
        }
        grid.reset(new FieldGrid(fs, bd.box, K.PITCH));
        for (auto &pl : pinned) {
            auto it = bd.net_id.find(pl.net); if (it == bd.net_id.end() || pl.path.p.empty()) continue;
            ChartSpec cs; cs.type = "stroke"; cs.pieces = pl.path.p;
            pin_charts.emplace_back(new Chart(make_chart(cs, bd.box)));
            pin_grids[it->second].reset(new PinGrid(pin_charts.back().get()));
        }
    }
    struct PinGrid : public ChartGrid {   // a pinned lane: its own arclength and signed distance; nothing past its ends
        explicit PinGrid(const Chart *c) : ChartGrid(c) {}
        bool in(double u) const { return u >= -1e-6 && u <= chart->cv.S + 1e-6; }
        bool inv(double u, double v, V &p) const override { if (!in(u)) return false; p = chart->inv(u, v); return true; }
        bool jog(double u, double u2, double v, Path &out) const override { if (!in(u) || !in(u2)) return false; out = chart->lane(u, u2, v); return true; }
    };
};

// the power layer's regions: each region rail's pads grown into disks and joined by corridors (nearest pads of its
// clusters, a minimum spanning tree), at least its width; the rest of the layer is the background's.  Cells claimed in
// width order (the widest first); a corridor that would cross another region stops there and is said.
static void build_regions(Planner::Impl &I);
Planner::Planner(const Scene &s) : m(new Impl) {
    m->sc = s; m->sc0 = s;
    if (!s.power_layer.empty()) {
        // the power planning phase, before any routing: which rails get the power layer.  The background: power_net (or
        // the rail with the most pads); a region each for the wide rails (what front_rails would send to the front) and
        // the rails with many pads; the scene may pin a rail either way.  Each is then planned as the ground is: a via
        // to its region from each pad (cluster).
        std::map<std::string, int> cnt; for (auto &p : s.pads) cnt[p.net] += 1;
        std::string pn = s.power_net;
        if (pn.empty()) { int best = 0; for (auto &n : s.nets) if (n.cls == NetIn::RAIL && cnt[n.name] > best) { best = cnt[n.name]; pn = n.name; } }
        double wide = 4 * (s.rules.track + s.rules.clearance);
        auto pinned_track = [&](const std::string &n) { return std::find(s.track_nets.begin(), s.track_nets.end(), n) != s.track_nets.end(); };
        auto pinned_plane = [&](const std::string &n) { return std::find(s.plane_nets.begin(), s.plane_nets.end(), n) != s.plane_nets.end(); };
        for (auto &n : m->sc.nets) {
            if (n.cls != NetIn::RAIL) continue;
            bool want = n.name == pn || pinned_plane(n.name) || ((n.width >= wide || cnt[n.name] >= s.opt.plane_min_pads) && !pinned_track(n.name));
            if (!want) continue;
            if (n.name == pn) m->plane_net = pn; else m->region_nets.push_back({n.name, std::max(n.width, s.rules.track)});
            n.cls = NetIn::GROUND;
        }
    }
    m->bd.build(m->sc);
    const Rules &r = s.rules;
    m->K.W = r.track; m->K.CLR = r.clearance; m->K.VD = r.via; m->K.EDGE = r.edge; m->K.PITCH = r.track + r.clearance;
    m->K.VV = r.via + r.clearance; m->K.SH = r.via / 2 + r.clearance + r.track / 2 + 0.02; m->K.VIA_COST = s.opt.via_cost; m->K.HOLE_CLR = r.hole_clearance;
    // rails this wide or wider (default: four lane pitches) on the front alone, first: kept off the lane and hop layers,
    // where one would take the room of several lanes
    double fr = s.opt.front_rails > 0 ? s.opt.front_rails : s.opt.front_rails < 0 ? 1e300 : 4 * (s.rules.track + s.rules.clearance);
    if (!s.field.empty() || true)
        for (auto &n : m->sc.nets) if (n.cls == NetIn::RAIL && n.width >= fr && std::find(m->sc.marked.begin(), m->sc.marked.end(), n.name) == m->sc.marked.end()) { m->sc.marked.push_back(n.name); m->front_auto.push_back(n.name); }   // (a rail given a plane region is not one)
    if (!m->region_nets.empty()) {
        build_regions(*m);
        // a region its pads cannot join at its width (in pieces): that rail routed as tracks instead, and said
        std::vector<std::string> back;
        for (auto &[net, note] : m->regions->note) back.push_back(m->bd.net_names[net]);
        if (!back.empty()) {
            for (auto &n : m->sc.nets) if (std::find(back.begin(), back.end(), n.name) != back.end()) n.cls = NetIn::RAIL;
            std::vector<std::pair<std::string, double>> keep; for (auto &rn : m->region_nets) if (std::find(back.begin(), back.end(), rn.first) == back.end()) keep.push_back(rn);
            m->region_nets = keep; m->regions_tracks = back;
            m->bd.build(m->sc);
            if (!m->region_nets.empty()) build_regions(*m); else m->regions.reset();
        }
    }
    m->opt_ring_inner = s.opt.hub_inner_to_part; m->opt_hub_escape = s.opt.hub_escape; m->opt_centre_ring = s.opt.centre_ring;
    if (!s.field.empty()) set_field(s.field); else set_chart(s.chart);
}
Planner::~Planner() {}
void Planner::set_progress(std::function<void(const std::string &stage, int landed, int of)> f) { m->progress = std::move(f); }
void Planner::set_chart(const ChartSpec &spec) { m->chart_spec = spec; m->ch = make_chart(spec, m->bd.box); m->have_chart = true; m->use_field = false; m->make_grid(); }
void Planner::set_placement(V at, double rot, double sc) {
    if (m->use_field) { m->f_at = at; m->f_rot = rot; m->f_scale = sc > 0 ? sc : 1; m->make_grid(); }
    else { m->ch.set_placement(at, rot, sc); m->make_grid(); }
}
void Planner::set_field(const FieldSpec &f) { m->field = f; m->use_field = true; m->f_at = V(); m->f_rot = 0; m->f_scale = 1; m->make_grid(); }
const Grid *Planner::grid() const { return m->grid.get(); }
void Planner::set_warm(bool on) { m->warm = on; if (!on) m->last_hints.clear(); }


// ============================================================================================ egress
// The via sites: points of the planner's own grid, lanes a via pitch apart in level, points a via pitch apart along
// each lane, so no two sites conflict and pads to sites is a plain bipartite matching.  A pad's candidates are the
// sites a short front stub reaches (its own net's pads allowed under the via only where the pad is big).
struct EgressData { std::vector<V> sites; std::vector<std::vector<int>> cand, dem; std::vector<int> dnet; };
static EgressReport compute_egress(const Board &bd, const Scene &sc, const Consts &K, const Grid &g, EgressData *data = nullptr) {
    double t0 = now();
    EgressReport rep; Field fe; fe.init(bd, sc.opt, K, sc.marked, sc);
    double sp = K.VV * 1.02; rep.site_pitch = sp;
    // levels over the board
    double vlo = 1e300, vhi = -1e300, ulo = 1e300, uhi = -1e300;
    for (double x = bd.box.x0; x <= bd.box.x1; x += 1.0) for (double y = bd.box.y0; y <= bd.box.y1; y += 1.0) {
        double u, v; g.fwd(V(x, y), u, v); vlo = std::min(vlo, v); vhi = std::max(vhi, v); ulo = std::min(ulo, u); uhi = std::max(uhi, u);
    }
    std::vector<V> sites;
    const FieldGrid *fg = g.chart ? nullptr : static_cast<const FieldGrid *>(&g);
    double lmin = g.lane_min();
    for (long k = (long)std::floor(vlo / sp); k <= (long)std::ceil(vhi / sp); ++k) {
        double v = k * sp; if (std::fabs(v) < lmin || (g.periodic > 0 && v < 0.3)) continue;
        std::vector<Path> paths;
        if (fg) { const LaneSet &L = fg->lanes(v); for (auto &c : L.comps) { Path P; P.p = c.p; paths.push_back(P); } }
        else { double a = g.periodic > 0 ? 0 : ulo - 2, b = g.periodic > 0 ? g.periodic : uhi + 2; paths.push_back(g.chart->lane(a, b, v)); }
        for (auto &P : paths) { double L = P.length(); for (double s0 = sp / 2; s0 < L; s0 += sp) { V q = P.at_len(s0); if (bd.box.grown(0.5).meets(Box{q.x, q.y, q.x, q.y}) && bd.region.holds_disk(q, K.VD / 2)) sites.push_back(q); } }
    }
    rep.sites = (int)sites.size();
    std::map<std::pair<int, int>, std::vector<int>> cell;
    for (size_t i = 0; i < sites.size(); ++i) cell[{(int)std::floor(sites[i].x), (int)std::floor(sites[i].y)}].push_back((int)i);
    // demands: per net, its surface pads grouped where a front join is short; a group with a through-hole pad needs none
    std::vector<std::vector<int>> dem; std::vector<int> dnet; std::vector<char> dgnd;
    std::set<std::string> marked(sc.marked.begin(), sc.marked.end());
    for (auto &nn : sc.nets) {
        auto it = bd.net_id.find(nn.name); if (it == bd.net_id.end() || marked.count(nn.name)) continue;
        const auto &ps = bd.byn[it->second]; if (ps.empty()) continue;
        bool gnd = nn.cls == NetIn::GROUND; if (!gnd && ps.size() < 2) continue;
        int n = (int)ps.size(); std::vector<int> par(n); for (int i = 0; i < n; ++i) par[i] = i;
        auto find = [&](int i) { while (par[i] != i) { par[i] = par[par[i]]; i = par[i]; } return i; };
        for (int i = 0; i < n; ++i) for (int j = i + 1; j < n; ++j) if (dist(bd.pads[ps[i]].c(), bd.pads[ps[j]].c()) <= sc.opt.front_join) par[find(i)] = find(j);
        std::map<int, std::vector<int>> grp; for (int i = 0; i < n; ++i) grp[find(i)].push_back(ps[i]);
        if (!gnd && grp.size() < 2) continue;
        for (auto &[r, c] : grp) { bool tht = false; for (int pi : c) if (bd.pads[pi].tht) tht = true; if (tht) continue; dem.push_back(c); dnet.push_back(it->second); dgnd.push_back(gnd); }
    }
    rep.demands = (int)dem.size();
    // candidates
    std::vector<std::vector<int>> cand(dem.size()); std::vector<std::string> why(dem.size());
    for (size_t d = 0; d < dem.size(); ++d) {
        int edge = 0, near = 0, stub = 0; std::set<int> got;
        for (int pi : dem[d]) {
            const Pad &p = bd.pads[pi]; double R = std::max(p.w, p.h) / 2 + sc.opt.egress_reach;
            for (int cx = (int)std::floor(p.x - R); cx <= (int)std::floor(p.x + R); ++cx) for (int cy = (int)std::floor(p.y - R); cy <= (int)std::floor(p.y + R); ++cy) {
                auto ci = cell.find({cx, cy}); if (ci == cell.end()) continue;
                for (int si : ci->second) {
                    if (got.count(si)) continue;
                    V q = sites[si]; if (dist(q, p.c()) > R) continue;
                    if (!bd.region.holds_disk(q, K.VD / 2)) { ++edge; continue; }
                    if (!fe.via_ok(q, dnet[d], dem[d])) { ++near; continue; }
                    Path pts; double rr; bool inside = d_pt_shape(q, p.shape) == 0;
                    if (!inside && !fe.leave_ok(p, q, dnet[d], fe.stub_w(dnet[d], &p), pts, rr)) { ++stub; continue; }
                    got.insert(si);
                }
            }
        }
        cand[d].assign(got.begin(), got.end());
        char b[160]; snprintf(b, sizeof b, "%d sites in reach blocked: %d by neighbour pads or holes, %d by the board edge, %d with no stub past neighbours", edge + near + stub, near, edge, stub);
        why[d] = b;
    }
    // the matching (Kuhn): ground first, then the pads with the fewest sites
    std::vector<int> order(dem.size()); for (size_t i = 0; i < dem.size(); ++i) order[i] = (int)i;
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { if (dgnd[a] != dgnd[b]) return dgnd[a] > dgnd[b]; return cand[a].size() < cand[b].size(); });
    std::vector<int> owner(sites.size(), -1), mate(dem.size(), -1);
    std::vector<int> seen(sites.size(), -1); int stamp = 0;
    std::function<bool(int)> aug = [&](int d) {
        for (int si : cand[d]) { if (seen[si] == stamp) continue; seen[si] = stamp;
            if (owner[si] < 0 || aug(owner[si])) { owner[si] = d; mate[d] = si; return true; } }
        return false;
    };
    for (int d : order) { ++stamp; aug(d); }
    for (size_t d = 0; d < dem.size(); ++d) if (mate[d] >= 0) { rep.matched += 1; if (dgnd[d]) rep.ground_matched += 1; for (int pi : dem[d]) rep.match.push_back({pi, sites[mate[d]]}); }
    for (size_t d = 0; d < dem.size(); ++d) if (dgnd[d]) rep.ground_demands += 1;
    // the reasons: pads with no site or one; and for each unmatched pad the tight set (Hall: the pads its alternating
    // paths reach share fewer sites than they are)
    auto name = [&](int d) { const Pad &p = bd.pads[dem[d][0]]; return p.ref + "." + p.num + " " + bd.net_names[dnet[d]]; };
    for (size_t d = 0; d < dem.size(); ++d) if (cand[d].size() <= 1) {
        EgressPad e; const Pad &p = bd.pads[dem[d][0]]; e.ref = p.ref; e.num = p.num; e.net = bd.net_names[dnet[d]]; e.at = p.c(); e.sites = (int)cand[d].size(); e.why = why[d]; e.ground = dgnd[d];
        rep.tight.push_back(e);
    }
    for (size_t d = 0; d < dem.size(); ++d) if (mate[d] < 0 && !cand[d].empty()) {
        std::set<int> U = {(int)d}, N; std::vector<int> q = {(int)d};
        while (!q.empty()) { int x = q.back(); q.pop_back(); for (int si : cand[x]) if (N.insert(si).second && owner[si] >= 0 && U.insert(owner[si]).second) q.push_back(owner[si]); }
        EgressSet es; for (int x : U) es.pads.push_back(name(x)); for (int si : N) es.sites.push_back(sites[si]); es.at = bd.pads[dem[d][0]].c();
        rep.tight_sets.push_back(es);
    }
    if (data) { data->sites = sites; data->cand = cand; data->dem = dem; data->dnet = dnet; }
    rep.secs = now() - t0;
    return rep;
}

EgressReport Planner::egress() { return compute_egress(m->bd, m->sc, m->K, *m->grid); }
static EgressReport board_egress(const Board &bd, const Scene &sc, const Consts &K) {
    ChartSpec cs; cs.type = "straight"; cs.angle = 0; Chart c = make_chart(cs, bd.box); ChartGrid g(&c);
    return compute_egress(bd, sc, K, g);
}
EgressReport Planner::egress_board() { return board_egress(m->bd, m->sc, m->K); }

// ============================================================================================ moving parts

// polygons meet: an edge of one crosses an edge of the other, or one holds a corner of the other
static bool polys_meet(const std::vector<V> &a, const std::vector<V> &b) {
    if (a.size() < 3 || b.size() < 3) return false;
    auto inside = [](const std::vector<V> &P, V q) { bool in = false; for (size_t i = 0, j = P.size() - 1; i < P.size(); j = i++) {
        if (((P[i].y > q.y) != (P[j].y > q.y)) && (q.x < (P[j].x - P[i].x) * (q.y - P[i].y) / (P[j].y - P[i].y) + P[i].x)) in = !in; } return in; };
    auto cross_seg = [](V p1, V p2, V q1, V q2) { auto o = [](V a, V b, V c) { double v = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); return (v > 1e-12) - (v < -1e-12); };
        int a1 = o(p1, p2, q1), a2 = o(p1, p2, q2), b1 = o(q1, q2, p1), b2 = o(q1, q2, p2); return a1 * a2 < 0 && b1 * b2 < 0; };
    for (size_t i = 0; i < a.size(); ++i) for (size_t k = 0; k < b.size(); ++k) if (cross_seg(a[i], a[(i + 1) % a.size()], b[k], b[(k + 1) % b.size()])) return true;
    return inside(a, b[0]) || inside(b, a[0]);
}
static std::vector<V> pad_corners(const PadIn &p) {
    if (p.kind == PadIn::POLY) return p.poly;
    std::vector<V> o; V c0 = p.a, c1 = p.kind == PadIn::OVAL ? p.b : p.a; double r = p.r;
    o.push_back(V(std::min(c0.x, c1.x) - r, std::min(c0.y, c1.y) - r)); o.push_back(V(std::max(c0.x, c1.x) + r, std::min(c0.y, c1.y) - r));
    o.push_back(V(std::max(c0.x, c1.x) + r, std::max(c0.y, c1.y) + r)); o.push_back(V(std::min(c0.x, c1.x) - r, std::max(c0.y, c1.y) + r));
    return o;
}
static void move_pad(PadIn &p, V d) { p.x += d.x; p.y += d.y; p.fx += d.x; p.fy += d.y; p.a = p.a + d; p.b = p.b + d; for (auto &q : p.poly) q = q + d; }

Plan Planner::plan() {
    Plan out = plan_fixed();
    Impl &I = *m;
    if (I.warm || !I.sc.opt.moves) return out;
    if (!out.left_out.empty() && I.sc.opt.budget_s > 0) { double tot = 0; for (auto &[k, v] : out.timing) if (k == "total" || k == "plan") tot = std::max(tot, v);
        if (tot > I.sc.opt.budget_s) { out.skipped.push_back("part moves"); return out; } }
    if (!out.left_out.empty() && I.progress) { int all_conn = 0; for (int n : I.bd.signal) all_conn += std::max(0, (int)I.bd.byn[n].size() - 1); I.progress("part moves", out.done + out.joined, all_conn); }
    if (out.left_out.empty()) return out;   // (a net left out, or a plane's pad that reaches no via)
    double t0 = now();
    // the parts, their courtyards and whether they may move
    std::map<std::string, std::vector<int>> padsof; for (size_t i = 0; i < I.sc.pads.size(); ++i) padsof[I.sc.pads[i].ref].push_back((int)i);
    std::map<std::string, const PartIn *> given; for (auto &p : I.sc.parts) given[p.ref] = &p;
    auto courtyard = [&](const Scene &sc, const std::string &ref) {
        auto g = given.find(ref);
        if (g != given.end() && !g->second->courtyard.empty()) return g->second->courtyard;
        Box b; for (int i : padsof[ref]) for (V q : pad_corners(sc.pads[i])) b.add(q);
        b = b.grown(0.25); return std::vector<V>{V(b.x0, b.y0), V(b.x1, b.y0), V(b.x1, b.y1), V(b.x0, b.y1)};
    };
    auto movable = [&](const std::string &ref) {
        auto g = given.find(ref); if (g != given.end() && g->second->fixed >= 0) return g->second->fixed == 0;
        const auto &ps = padsof[ref]; if (ps.empty() || ps.size() > 3) return false;
        for (int i : ps) if (I.sc.pads[i].tht) return false;
        return true;
    };
    // each try is a whole cold re-plan: fewer on a bigger board (a count: 2000 connections' worth of re-planning)
    int all_c = 0; for (int n : I.bd.signal) all_c += std::max(0, (int)I.bd.byn[n].size() - 1);
    const int max_trials = std::min(I.sc.opt.move_trials, 600 / std::max(1, all_c));
    if (max_trials < 1) { out.skipped.push_back("part moves (each would re-plan the whole board)"); return out; }
    Scene cur = I.sc0; cur.opt.moves = false; if (!I.plane_net.empty()) cur.power_net = I.plane_net;   // (as given: each try plans its own power layer)
    std::vector<Move> done_moves; Plan best = out; int trials = 0;
    auto left = [](const Plan &p) { int n = 0; for (auto &l : p.left_out) n += std::max(1, l.missing); return n; };
    for (int step = 0; step < I.sc.opt.move_parts && left(best) > 0 && trials < max_trials; ++step) {
        std::set<std::string> lnets; for (auto &l : best.left_out) if (l.ref.empty()) lnets.insert(l.net);
        // candidate parts: movable ones with a pad near a left-out net's pads (or the plane pad left without a via),
        // nearest first
        std::vector<V> lp; for (auto &p : cur.pads) if (lnets.count(p.net)) lp.push_back(V(p.x, p.y));
        std::set<std::pair<std::string, std::string>> lpads; for (auto &l : best.left_out) if (!l.ref.empty()) lpads.insert({l.ref, l.pad});
        for (auto &p : cur.pads) if (lpads.count({p.ref, p.num})) lp.push_back(V(p.x, p.y));
        if (lp.empty()) break;
        std::vector<std::pair<double, std::string>> cand;
        for (auto &[ref, ps] : padsof) {
            if (!movable(ref)) continue; bool done = false; for (auto &mv : done_moves) if (mv.ref == ref) done = true; if (done) continue;
            double dm = 1e300; for (int i : ps) for (V q : lp) dm = std::min(dm, dist(V(cur.pads[i].x, cur.pads[i].y), q));
            if (dm < I.sc.opt.move_reach) cand.push_back({dm, ref});
        }
        std::sort(cand.begin(), cand.end()); if (cand.size() > 3) cand.resize(3);
        // the moves: smallest first; each direction ordered away from the nearest left-out pad
        struct Try { double d; int rank; std::string ref; V dv; };
        std::vector<Try> tries;
        for (size_t ci = 0; ci < cand.size(); ++ci) {
            const std::string &ref = cand[ci].second; V c; for (int i : padsof[ref]) c = c + V(cur.pads[i].x, cur.pads[i].y); c = c * (1.0 / padsof[ref].size());
            V nq = lp[0]; for (V q : lp) if (dist(q, c) < dist(nq, c)) nq = q; V away = c - nq; if (norm(away) > 0) away = unit(away);
            std::vector<V> dirs = {V(1, 0), V(-1, 0), V(0, 1), V(0, -1)};
            std::stable_sort(dirs.begin(), dirs.end(), [&](V a, V b) { return dot(a, away) > dot(b, away) + 1e-12; });
            auto g = given.find(ref); double mm = g != given.end() && g->second->max_move >= 0 ? g->second->max_move : I.sc.opt.move_max;
            for (double d : {0.5, 1.0, 1.5, 2.0}) { if (d > mm + 1e-9) break; for (size_t k = 0; k < dirs.size(); ++k) tries.push_back({d, (int)(ci * 4 + k), ref, dirs[k] * d}); }
        }
        // each move scored by how much farther it takes the part from the left-out pins' ways out (a stub's room
        // along each pad's axis, 3 mm): the moves that clear them first
        std::vector<Prim> ways;
        for (auto &bp : I.bd.pads) if (bp.net >= 0 && (lnets.count(I.bd.net_names[bp.net]) || lpads.count({bp.ref, bp.num})) && !bp.tht) ways.push_back(Prim::line(bp.c(), bp.c() + bp.ax * (bp.half + 3.0)));
        auto clear_of = [&](const std::vector<V> &cy) { double m = 1e300; for (auto &w : ways) { for (V q : cy) m = std::min(m, d_pt_prim(q, w));
            for (size_t i = 0; i < cy.size(); ++i) { Prim e = Prim::line(cy[i], cy[(i + 1) % cy.size()]); m = std::min(m, std::min(d_pt_prim(w.a, e), d_pt_prim(w.b, e))); } } return m; };
        std::map<std::string, double> base_clear; for (auto &c : cand) base_clear[c.second] = clear_of(courtyard(cur, c.second));
        std::vector<double> gain(tries.size());
        for (size_t i = 0; i < tries.size(); ++i) { auto cy = courtyard(cur, tries[i].ref); for (auto &q : cy) q = q + tries[i].dv; gain[i] = clear_of(cy) - base_clear[tries[i].ref]; }
        std::vector<size_t> ord(tries.size()); for (size_t i = 0; i < ord.size(); ++i) ord[i] = i;
        std::stable_sort(ord.begin(), ord.end(), [&](size_t a, size_t b) { const Try &x = tries[a], &y = tries[b];
            if (std::fabs(x.d - y.d) > 1e-12) return x.d < y.d;
            bool gx = gain[a] > 1e-6, gy = gain[b] > 1e-6; if (gx != gy) return gx;
            if (std::fabs(gain[a] - gain[b]) > 1e-9) return gain[a] > gain[b];
            return x.rank < y.rank; });
        { std::vector<Try> t2; for (size_t i : ord) t2.push_back(tries[i]); tries.swap(t2); }
        bool moved_one = false;
        for (auto &t : tries) {
            if (trials >= max_trials) break;
            // legal: the moved courtyard inside the board, off every other courtyard, hole and keepout
            std::vector<V> cy = courtyard(cur, t.ref); for (auto &q : cy) q = q + t.dv;
            bool ok = true;
            for (V q : cy) if (!I.bd.region.point_free(q, 0)) ok = false;
            for (int i : padsof[t.ref]) { const PadIn &p = cur.pads[i]; if (!I.bd.region.point_free(V(p.x, p.y) + t.dv, I.K.EDGE + std::max(p.w, p.h) / 2)) ok = false; }
            for (auto &[ref2, ps2] : padsof) { if (!ok) break; if (ref2 == t.ref) continue; if (polys_meet(cy, courtyard(cur, ref2))) ok = false; }
            for (size_t h = 0; ok && h < cur.hole_at.size(); ++h) { std::vector<V> hb; double r = cur.hole_d[h] / 2; V c = cur.hole_at[h];
                hb = {c + V(-r, -r), c + V(r, -r), c + V(r, r), c + V(-r, r)}; if (polys_meet(cy, hb)) ok = false; }
            for (auto &k : cur.keepouts) if (ok && (k.layers & 1) && polys_meet(cy, k.poly)) ok = false;
            if (!ok) continue;
            ++trials;
            Scene s2 = cur; for (int i : padsof[t.ref]) move_pad(s2.pads[i], t.dv);
            for (auto &pp : s2.parts) if (pp.ref == t.ref) for (auto &q : pp.courtyard) q = q + t.dv;
            Planner P2(s2);
            if (I.use_field) { P2.set_field(I.field); if (norm(I.f_at) > 0 || I.f_rot != 0 || I.f_scale != 1) P2.set_placement(I.f_at, I.f_rot, I.f_scale); }
            else P2.set_chart(I.chart_spec);
            Plan q = P2.plan_fixed();
            if (getenv("FIELD_ROUNDS")) fprintf(stderr, "move %s by %.2f,%.2f: %d left out (was %d)\n", t.ref.c_str(), t.dv.x, t.dv.y, left(q), left(best));
            if (left(q) < left(best)) {
                std::string why; for (auto &n : lnets) { bool still = false; for (auto &l : q.left_out) if (l.net == n) still = true; if (!still) why += (why.empty() ? "" : ", ") + n; }
                for (auto &[r, pn] : lpads) { bool still = false; for (auto &l : q.left_out) if (l.ref == r && l.pad == pn) still = true; if (!still) why += (why.empty() ? "" : ", ") + r + "." + pn + "'s via"; }
                Move mv; mv.ref = t.ref; mv.dx = t.dv.x; mv.dy = t.dv.y; mv.reason = "lands " + (why.empty() ? std::string("more joins") : why) + " (left out with it where it was)";
                done_moves.push_back(mv); best = q; cur = s2; moved_one = true; break;
            }
        }
        if (!moved_one) break;
    }
    if (done_moves.empty()) { out.timing.push_back({"moves", now() - t0}); return out; }
    best.moves = done_moves; best.timing.push_back({"moves", now() - t0});
    double tot = 0; for (auto &[k, v] : out.timing) if (k == "total") tot = v;
    for (auto &[k, v] : best.timing) if (k == "total") v += tot;
    return best;
}

Plan Planner::plan_fixed() {
    Impl &I = *m; Plan out; double t0 = now();
    bool reused = (bool)I.base;
    if (!I.base) {
        I.base.reset(new Field());
        I.base->init(I.bd, I.sc.opt, I.K, I.sc.marked, I.sc);
        for (auto &h : I.hub_dots) for (auto &pd : I.bd.pads) if (pd.ref == h.ref && pd.num == h.num) I.base->no_fan_pad.insert(pd.idx);
        // a gathered pin has its place on the ring of dots: no fan of its own
        for (auto &pl : I.pinned) if (pl.has_dot) for (auto &pd : I.bd.pads) if (pd.ref == pl.pin_ref && pd.num == pl.pin_num) I.base->no_fan_pad.insert(pd.idx);
        if (getenv("FIELD_NOFAN")) for (auto &pl : I.pinned) { auto it = I.bd.net_id.find(pl.net); if (it != I.bd.net_id.end()) I.base->no_fan.insert(it->second); }
        {   // every place on the ring of dots (and a band's far vias) kept for its pin's net until that net plans
            Field &b = *I.base; std::vector<std::pair<int, V>> pl;
            auto at = [&](const std::string &ref, const std::string &num, V q) { for (auto &pd : I.bd.pads) if (pd.ref == ref && pd.num == num && pd.net >= 0) pl.push_back({pd.net, q}); };
            for (auto &x : I.pinned) { if (x.has_dot) at(x.pin_ref, x.pin_num, x.dot); if (x.has_far) at(x.far_ref, x.far_num, x.far_dot); }
            for (auto &h : I.hub_dots) at(h.ref, h.num, h.dot);
            for (auto &[net, q] : pl) {
                auto &r = b.resv[net];
                for (int L = 0; L < NLAYERS; ++L) r.push_back({L, b.st.add(L, Shape::disk(q, I.K.VD / 2), net)});
                b.rvias[b.vcell(q)].push_back({q, net});
            }
        }
        for (auto &nm : I.front_auto) { auto it = I.bd.net_id.find(nm); if (it != I.bd.net_id.end()) I.base->front_auto.insert(it->second); }
        I.base->prepare(I.sc.marked);
        if (I.sc.opt.ground_matched) {   // ground pads take their matched sites (a standard via and a stub) before the signals
            EgressReport er = compute_egress(I.bd, I.sc, I.K, *I.grid);
            Field &b = *I.base; int gnd = -1; for (auto &nn : I.sc.nets) if (nn.cls == NetIn::GROUND) { auto it = I.bd.net_id.find(nn.name); if (it != I.bd.net_id.end()) gnd = it->second; }
            std::set<int> donec;
            for (auto &[pi, q] : er.match) {
                if (I.bd.pads[pi].net != gnd) continue;
                for (auto &[n2, c] : b.power_want) if (n2 == gnd && std::find(c.begin(), c.end(), pi) != c.end() && !donec.count(c[0])) {
                    const Pad &p = I.bd.pads[pi]; Path pts; double rr;
                    bool inside = d_pt_shape(q, p.shape) == 0;
                    if (!b.via_ok(q, gnd, c)) break;
                    if (!inside && !b.leave_ok(p, q, gnd, b.stub_w(gnd, &p), pts, rr)) break;
                    if (!inside && pts.length() > 1e-6) b.add_trk(F, pts, gnd, b.stub_w(gnd, &p));
                    b.add_via(q, gnd, 2); donec.insert(c[0]); b.placed_first.insert(c[0]);
                }
            }
        }
        // a field: every ground pad's via kept free before the signals plan (a ground pin between two signal pins of
        // a fine-pitch part is boxed in by their stubs and hops if it waits until after them; G474 U3.2, C3.2)
        if (I.use_field && I.sc.opt.ground_first) I.base->reserve_ground();
        I.prep_secs = now() - t0;
    }
    if (I.regions) {   // the power layer's regions (the planning phase)
        Field &b = *I.base; b.reg_owner = &I.regions->owner; b.reg_x0 = I.regions->x0; b.reg_y0 = I.regions->y0; b.reg_res = I.regions->res; b.reg_nx = I.regions->nx; b.reg_ny = I.regions->ny;
        b.reg_nets.clear(); for (auto &[nm, w] : I.region_nets) { auto it = I.bd.net_id.find(nm); if (it != I.bd.net_id.end()) b.reg_nets.insert(it->second); }
        auto it = I.bd.net_id.find(I.plane_net); b.reg_bg = it != I.bd.net_id.end() ? it->second : -1;
    }
    {   // the hubs' centres (this plan's: a drag moves them)
        I.base->hub_centres.clear();
        if (I.use_field) { FieldSpec fs = place_field(I.field, I.f_at, I.f_rot, I.f_scale); for (auto &sh : fs.shapes) if (sh.type == "hub") I.base->hub_centres.push_back(sh.at); }
        else if (I.ch.kind == Chart::HUB) I.base->hub_centres.push_back(I.ch.to_board(I.ch.hub));
    }
    // egress, before any lane: every pad that needs a via matched to the grid's via sites
    bool warm_now = I.warm && !I.last_hints.empty();
    if (I.sc.opt.egress && warm_now && !I.sc.opt.drag_egress && I.have_last_egress) {
        out.egress = I.last_egress; out.egress_board = I.have_board_egress ? I.board_egress_memo : I.last_egress; out.egress_stale = true;   // (a drag's step: the plan before the drag's)
    } else if (I.sc.opt.egress) {
        out.egress = compute_egress(I.bd, I.sc, I.K, *I.grid); I.last_egress = out.egress; I.have_last_egress = true;
        if (I.use_field || I.ch.kind != Chart::STRAIGHT) {
            if (!I.have_board_egress) { I.board_egress_memo = board_egress(I.bd, I.sc, I.K); I.have_board_egress = true; }
            out.egress_board = I.board_egress_memo;
        } else out.egress_board = out.egress;
        // the problems from the board's own egress (what placing parts and choosing the via decide)
        for (auto &e : out.egress_board.tight) {
            Problem p; p.kind = e.sites == 0 ? "no egress" : "tight egress"; p.at = e.at; p.count = e.sites;
            p.what = e.ref + "." + e.num + " (" + e.net + "): " + std::to_string(e.sites) + (e.sites == 1 ? " via site" : " via sites") + " in reach; " + e.why;
            out.problems.push_back(p);
        }
        for (auto &t : out.egress_board.tight_sets) {
            Problem p; p.kind = "egress"; p.at = t.at; p.count = (int)t.pads.size();
            p.what = std::to_string(t.pads.size()) + " pads share " + std::to_string(t.sites.size()) + " via sites:";
            for (auto &n : t.pads) p.what += " " + n;
            out.problems.push_back(p);
        }
    }
    double t1 = now();
    out.timing.push_back({reused ? "prepare (reused)" : "prepare", reused ? 0.0 : I.prep_secs});
    auto run = [&](Field &f, const std::vector<int> &first) {
        f.g = I.grid.get(); f.ch = I.use_field ? nullptr : &I.ch; f.first = first;
        f.pins.clear(); f.pinned_order.clear();
        for (auto &[n, pg] : I.pin_grids) f.pins[n] = pg.get();
        for (auto &pl : I.pinned) { auto it = I.bd.net_id.find(pl.net); if (it != I.bd.net_id.end() && I.pin_grids.count(it->second)) f.pinned_order.push_back(it->second); }
        f.ring_dot.clear(); f.pin_hub.clear();
        for (auto &pl : I.pinned) { auto it = I.bd.net_id.find(pl.net); if (it != I.bd.net_id.end() && pl.has_dot) f.pin_hub[it->second] = pl.hub; }
        for (auto &pl : I.pinned) if (pl.has_dot) for (auto &pd : I.bd.pads) if (pd.ref == pl.pin_ref && pd.num == pl.pin_num) f.ring_dot[pd.idx].push_back(pl.dot);
        for (auto &h : I.hub_dots) for (auto &pd : I.bd.pads) if (pd.ref == h.ref && pd.num == h.num) f.ring_dot[pd.idx].push_back(h.dot);
        for (auto &pl : I.pinned) if (pl.has_far) for (auto &pd : I.bd.pads) if (pd.ref == pl.far_ref && pd.num == pl.far_num) f.ring_dot[pd.idx].push_back(pl.far_dot);
        f.hub_spoke.clear(); f.hub_place.clear();
        f.eg_on = false;
        if (I.sc.opt.egress_guard) {
            EgressData ed; compute_egress(I.bd, I.sc, I.K, *I.grid, &ed);
            f.eg.sites = ed.sites; f.eg.cand = ed.cand; f.eg.dpads = ed.dem; f.eg.dnet = ed.dnet; f.eg.done.assign(ed.dem.size(), 0); f.eg_on = true;
        }
        f.esc_pad.clear();
        if (I.sc.opt.hub_escape_ring) {
            std::vector<V> hubs;
            if (!I.use_field) { if (I.ch.kind == Chart::HUB) hubs.push_back(I.ch.to_board(I.ch.hub)); }
            else { FieldSpec fs = place_field(I.field, I.f_at, I.f_rot, I.f_scale); for (auto &sh : fs.shapes) if (sh.type == "hub") hubs.push_back(sh.at); }
            for (V hb : hubs) {
                std::map<std::string, int> cnt; std::map<std::string, V> fpc;
                for (auto &pd : I.bd.pads) { cnt[pd.ref] += 1; fpc[pd.ref] = V(pd.fx, pd.fy); }
                std::string ref; double b = 1.0;
                for (auto &[r, c] : cnt) if (c >= 4 && dist(fpc[r], hb) < b) { b = dist(fpc[r], hb); ref = r; }
                if (ref.empty()) continue;
                // the escape ring: where neighbouring pins' spokes from the centre are a via, a clearance and a track apart
                double pitch = 1e300, rmin = 1e300;
                std::vector<int> ps; for (auto &pd : I.bd.pads) if (pd.ref == ref && dist(pd.c(), hb) > 0.3) ps.push_back(pd.idx);
                for (size_t i = 0; i < ps.size(); ++i) { rmin = std::min(rmin, dist(I.bd.pads[ps[i]].c(), hb)); for (size_t j = i + 1; j < ps.size(); ++j) pitch = std::min(pitch, dist(I.bd.pads[ps[i]].c(), I.bd.pads[ps[j]].c())); }
                if (ps.size() < 4 || pitch > 1e299) continue;
                double R = (I.K.VD + I.K.CLR + I.K.W / 2) * rmin / pitch;
                for (int pi : ps) if (dist(I.bd.pads[pi].c(), hb) < R) f.esc_pad[pi] = {hb, R};
            }
        }
        f.soft_place.clear();
        for (auto &h : I.hub_dots) for (auto &pd : I.bd.pads) if (pd.ref == h.ref && pd.num == h.num) { f.hub_spoke[pd.idx] = h.hub; f.hub_place[pd.idx] = h.dot; if (h.soft) f.soft_place.insert(pd.idx); }
        f.plan_all();
    };
    std::unique_ptr<Field> best; std::vector<int> first;
    // a wall-clock budget (a cold plan's): a stage that would start after it is skipped and named
    auto over = [&]() { return I.sc.opt.budget_s > 0 && !(I.warm && !I.last_hints.empty()) && now() - t0 > I.sc.opt.budget_s; };
    int all_conn = 0; for (int n : I.bd.signal) all_conn += std::max(0, (int)I.bd.byn[n].size() - 1);
    auto say = [&](const char *stage) { if (I.progress) I.progress(stage, best ? best->done + best->joined : 0, all_conn); };
    int stale = 0;          // rounds since the best last improved
    std::unordered_map<long long, double> history;   // negotiated congestion: cell -> extra cost (grows each failing round)
    std::set<int> gfirst;   // a field: ground pads that found no via in some round (their vias kept first after)
    // hints: a warm planner starts from its last plan (steadiness); otherwise each round after the first starts from
    // the round before (the same search, only faster: the old lane sets the bar)
    std::map<int, Field::Hint> round_hints;
    bool warm = I.warm && !I.last_hints.empty();
    bool incr = I.sc.opt.incremental > 0;
    std::vector<int> ifirst;   // incremental: every net that has failed, in the order it first failed
    // rounds: few, the maze lands what they leave (a chart's: chart_rounds; 0 keeps the old rule, opt.rounds raised to history_rounds)
    int nrounds = I.use_field && I.sc.opt.field_rounds > 0 ? I.sc.opt.field_rounds : I.sc.opt.chart_rounds > 0 ? I.sc.opt.chart_rounds : I.sc.opt.rounds;
    if (I.sc.opt.history > 0 && !I.use_field && I.sc.opt.chart_rounds <= 0) nrounds = std::max(nrounds, I.sc.opt.history_rounds);
    if (warm && I.sc.opt.drag_rounds > 0) nrounds = std::min(nrounds, I.sc.opt.drag_rounds);   // a re-plan while dragging
    // the room a failed net needed (its holders' copper near its pads), priced up for the plans after
    auto grow_hist = [&](Field &g, int fn) {
        Box b; for (int pi : I.bd.byn[fn]) b.add(I.bd.pads[pi].c()); b = b.grown(1.0);
        for (int hn : g.holders(fn, 6))
            for (auto &t : g.tracks) if (t.net == hn && t.stage == 1 && t.L != F) {
                double len = t.path.length(); int n = std::max(1, (int)std::ceil(len / 0.5));
                for (int i = 0; i <= n; ++i) { V q = t.path.at_len(len * i / n); if (q.x >= b.x0 && q.x <= b.x1 && q.y >= b.y0 && q.y <= b.y1) history[Field::hkey(q, t.L)] += I.sc.opt.history; }
            }
    };
    std::map<int, std::vector<V>> dmem; std::vector<int> evf;   // keep_escapes: each net's dots where it last routed; the nets that have failed
    auto keep_escapes = [&](Field &g, const std::vector<int> &lead) {
        if (!I.use_field || !I.sc.opt.keep_escapes || evf.empty()) return;
        std::vector<int> o = lead; for (int n : evf) if (std::find(o.begin(), o.end(), n) == o.end()) o.push_back(n);
        g.reserve_dots(o, dmem);
    };
    auto learn_escapes = [&](const Field &g) {
        std::set<int> fl; for (auto &x : g.failed) { fl.insert(x.first); if (std::find(evf.begin(), evf.end(), x.first) == evf.end()) evf.push_back(x.first); }
        std::map<int, std::vector<V>> d; for (auto &v : g.vias) if (v.kind == 0 && v.stage == 1 && !fl.count(v.net) && I.bd.is_signal[v.net]) d[v.net].push_back(v.p);
        for (auto &[n, q] : d) dmem[n] = q;
    };
    for (int r = 0; r < nrounds; ++r) {
        std::unique_ptr<Field> f;
        if (incr && best) {   // only the nets near the failed ones plan again: every net that failed so far first
            for (auto &x : best->failed) if (std::find(ifirst.begin(), ifirst.end(), x.first) == ifirst.end()) ifirst.push_back(x.first);
            std::vector<int> fl; for (int n : ifirst) if (best->has_terms[n] && !best->pins.count(n)) fl.push_back(n);
            f.reset(new Field(*best)); f->retry_incremental(I.sc.opt.retry_margin, fl); f->rounds = r + 1;
            for (auto &x : f->failed) if (std::find(ifirst.begin(), ifirst.end(), x.first) == ifirst.end()) ifirst.push_back(x.first);
        } else {
            f.reset(new Field(*I.base));
            if (!gfirst.empty()) f->reserve_ground(&gfirst);   // ground pads that found no via in a round before: theirs kept first
            if (warm) { f->hints = &I.last_hints; f->hint_bonus = I.sc.opt.steady; }
            else if (I.use_field && r > 0) { f->hints = &round_hints; f->hint_bonus = 0; }
            if (!history.empty()) f->hist = &history;
            f->quick_rounds = (r > 0 && I.sc.opt.quick_retries) || I.sc.opt.quick_first;
            if (!warm) keep_escapes(*f, first);
            run(*f, first); f->rounds = r + 1;
            if (!warm) learn_escapes(*f);
            if (I.use_field && !warm) round_hints = f->make_hints();
        }
        size_t g0 = gfirst.size();
        if (I.use_field) for (auto &nd : f->nodot) gfirst.insert(std::get<1>(nd));
        bool fail = !f->failed.empty() || (I.use_field && gfirst.size() > g0);
        if (getenv("FIELD_ROUNDS")) { fprintf(stderr, "round %d (%.2f s): %d connections, failed", r + 1, now() - t1, f->done + f->joined); for (auto &x : f->failed) fprintf(stderr, " %s", I.bd.net_names[x.first].c_str()); fprintf(stderr, "\n"); }
        std::vector<int> nf; for (auto &x : f->failed) nf.push_back(x.first);
        for (int n : first) if (std::find(nf.begin(), nf.end(), n) == nf.end()) nf.push_back(n);
        bool better = !best || f->done + f->joined > best->done + best->joined || ((incr || I.use_field) && f->done + f->joined == best->done + best->joined && f->nodot.size() < best->nodot.size());
        stale = better ? 0 : stale + 1;
        if (better) best = std::move(f);
        if (I.use_field && I.sc.opt.round_patience > 0 && stale >= I.sc.opt.round_patience) break;   // (rounds that gain nothing: stop, by count)
        say("rounds");
        if (!fail && !(incr && !best->nodot.empty())) break;
        if (incr && best->failed.empty() && best->nodot.empty()) break;
        if (over()) { out.skipped.push_back("rounds after " + std::to_string(r + 1)); break; }
        first = nf;
        if (I.sc.opt.history > 0 && !I.use_field && !best->failed.empty()) for (auto &x : best->failed) grow_hist(*best, x.first);   // (a chart's: on a field it costs more than it gains)
    }
    double t_res0 = now(); out.timing.push_back({"rounds", t_res0 - t1});
    // a rescue: rounds with the full search the quick rounds leave out, failed nets first, as long as nets fail
    // (the planner as it was before the quick rounds: from no order, each round's failed nets first in the next)
    std::vector<int> fl;
    for (int k = 0; I.use_field && !warm && k < I.sc.opt.rescue_rounds && !best->failed.empty(); ++k) {
        std::unique_ptr<Field> f(new Field(*I.base)); f->full_search = true;
        if (!gfirst.empty()) f->reserve_ground(&gfirst);
        run(*f, fl); f->rounds = best->rounds + 1; f->retried = "rescue (full search)";
        std::vector<int> nf; for (auto &x : f->failed) nf.push_back(x.first);
        for (int n : fl) if (std::find(nf.begin(), nf.end(), n) == nf.end()) nf.push_back(n);
        fl = nf;
        if (f->done + f->joined > best->done + best->joined || (f->done + f->joined == best->done + best->joined && f->nodot.size() < best->nodot.size())) best = std::move(f);
    }
    double t_neg0 = now(); out.timing.push_back({"rescue", t_neg0 - t_res0});
    // negotiation, round the nets still failed (counted passes; deterministic)
    int mazed = 0; (void)mazed;
    auto maze_stage = [&]() {
    if (I.sc.opt.maze_last && !warm && !best->failed.empty()) {
        const double res = I.sc.opt.maze_res, grow = I.sc.opt.maze_grow; const long bud = I.sc.opt.maze_budget;
        int calls = std::max(I.sc.opt.maze_calls, 8 * (int)best->failed.size());   // (a budget by count, more on a board with more nets left)   // (the whole stage's budget of maze searches, by count)
        auto mz = [&](Field &g, int n, double soft = 0, std::set<int> *cr = nullptr) { if (calls <= 0 || over()) return false; --calls; return g.maze_route(n, res, grow, bud, soft, cr); };
        auto laid = [&](Field &g, int n) { int nt = (int)g.terms[n].size(); g.done += nt - 1; g.got_by[n] = nt - 1; };
        // a net routed by the maze on g (its own copper taken up first); with depth left, across other nets' copper
        // at a price, those nets then planned again (the planner, then this, one level down), the nets laid so far
        // kept; true when every one of them routed
        std::function<bool(std::unique_ptr<Field> &, int, int, std::set<int>)> route = [&](std::unique_ptr<Field> &g, int n, int depth, std::set<int> keep) -> bool {
            { std::unique_ptr<Field> h(new Field(*g)); h->rip({n}, false);
              if (mz(*h, n)) { laid(*h, n); g = std::move(h); return true; } }
            if (depth <= 0 || I.sc.opt.maze_soft <= 0) return false;
            keep.insert(n);
            for (double pen : {I.sc.opt.maze_soft, I.sc.opt.maze_soft * 4}) {
                std::set<int> cr; std::unique_ptr<Field> h(new Field(*g)); h->rip({n}, false);
                for (int k : keep) h->maze_keep.insert(k);
                h->maze_plane_hits.clear();
                bool way = mz(*h, n, pen, &cr); h->maze_keep.clear();
                std::vector<V> hits = h->maze_plane_hits; h->maze_plane_hits.clear();
                if (!way || (cr.empty() && hits.empty())) continue;
                std::set<int> grp = cr; grp.insert(n); h->rip(grp, false);
                std::vector<std::pair<int, V>> lifted; for (V q : hits) { int pn = h->lift_plane_via(q); if (pn >= 0) lifted.push_back({pn, q}); }
                if (!mz(*h, n)) continue;
                laid(*h, n);
                std::vector<int> order(cr.begin(), cr.end()); h->plan_list(order);
                bool seated = true; for (auto &[pn, q] : lifted) if (!h->seat_plane_via(pn, q)) seated = false;
                if (!seated) continue;   // (a plane pad left without its via: not this way)
                std::vector<int> lost; for (auto &x : h->failed) if (cr.count(x.first)) lost.push_back(x.first);
                bool all = true;
                for (int m : lost) {
                    if (route(h, m, depth - 1, keep)) continue;
                    // the two the other way round: the lost one first, then this one, both by the maze
                    std::unique_ptr<Field> h2(new Field(*h)); h2->rip({n, m}, false);
                    std::set<int> k2 = keep; k2.erase(n);
                    if (route(h2, m, depth - 1, k2)) { k2.insert(m);
                        if (route(h2, n, depth - 1, k2)) { h = std::move(h2); continue; } }
                    all = false; break;
                }
                if (getenv("FIELD_ROUNDS")) { fprintf(stderr, "%*smaze %s across", 2 * (I.sc.opt.maze_depth - depth), "", I.bd.net_names[n].c_str()); for (int m : cr) fprintf(stderr, " %s", I.bd.net_names[m].c_str()); fprintf(stderr, ": %s\n", all ? "all routed" : "lost one"); }
                if (all) { g = std::move(h); return true; }
            }
            return false;
        };
        std::vector<int> fails; for (auto &x : best->failed) fails.push_back(x.first);
        for (int fnet : fails) {
            if ((best->pins.count(fnet) && !I.sc.opt.maze_bands) || best->marked.count(fnet) || (I.bd.is_rail[fnet] && !I.sc.opt.maze_rails) || best->clr_blocked.count(fnet)) continue;
            bool still = false; for (auto &x : best->failed) if (x.first == fnet) still = true;
            if (!still) continue;
            std::unique_ptr<Field> g(new Field(*best));
            bool ok = route(g, fnet, I.sc.opt.maze_depth, {});
            if (!ok && I.bd.is_rail[fnet] && I.sc.opt.neck_rails) {
                // a rail with no way at its width: laid narrower by the maze, then widened back wherever it fits (the
                // rest a neck, reported); never left out for being wide
                double w0 = g->wid(fnet);
                for (double fr : {0.7, 0.5, 0.35}) {
                    double wn = std::max(I.K.W, w0 * fr); if (wn >= w0 - 1e-9) continue;
                    std::unique_ptr<Field> h(new Field(*best)); h->width_override[fnet] = wn;
                    bool okn = route(h, fnet, I.sc.opt.maze_depth, {}); h->width_override.erase(fnet);   // (crossing others too, as any net)
                    if (!okn) { if (wn <= I.K.W + 1e-9) break; continue; }
                    h->widen_back(fnet, w0, wn); g = std::move(h); ok = true; break;
                }
            }
            if (getenv("FIELD_ROUNDS")) fprintf(stderr, "maze %s: %s\n", I.bd.net_names[fnet].c_str(), ok ? "routed" : "no way");
            if (ok && g->done + g->joined > best->done + best->joined) { g->retried = "maze"; best = std::move(g); ++mazed; }
            if (getenv("FIELD_ROUNDS")) fprintf(stderr, "maze searches left %d\n", calls);
        }
        // a second pass for the nets still left out (their own budget of searches)
        calls = std::max(I.sc.opt.maze_order_calls, 8 * (int)best->failed.size());
        std::vector<int> fails2; for (auto &x : best->failed) fails2.push_back(x.first);
        for (int fnet : fails2) {
            if (best->pins.count(fnet) || best->marked.count(fnet) || (I.bd.is_rail[fnet] && !I.sc.opt.maze_rails)) continue;
            bool ok = false; std::unique_ptr<Field> g;
            if (I.sc.opt.maze_orders > 0 && I.sc.opt.maze_soft > 0) {
                // the nets its way crosses and it compete for the same room (a pin row's way out): all taken up and
                // laid by the maze in every order, the first order that lays them all kept (counted)
                std::set<int> cr; std::unique_ptr<Field> h(new Field(*best)); h->rip({fnet}, false);
                bool way = mz(*h, fnet, I.sc.opt.maze_soft, &cr);
                // and the nets of the pins beside its own (a fine-pitch row's neighbours share its way out)
                for (int pi : I.bd.byn[fnet]) { const Pad &p = I.bd.pads[pi]; if (p.tht || p.mind >= 1.0) continue;
                    for (auto &q : I.bd.pads) if (q.ref == p.ref && q.idx != pi && q.net >= 0 && q.net != fnet && I.bd.is_signal[q.net] && !best->pins.count(q.net) && !best->marked.count(q.net) && dist(q.c(), p.c()) < 2.5 * p.mind + 1e-6) cr.insert(q.net); }
                if (way && !cr.empty() && cr.size() <= 5) {
                    std::vector<int> grp(cr.begin(), cr.end()); grp.push_back(fnet); std::sort(grp.begin(), grp.end());
                    std::set<int> gs(grp.begin(), grp.end()); int tries = 0;
                    do {
                        if (++tries > I.sc.opt.maze_orders || calls <= 0) break;
                        std::unique_ptr<Field> q(new Field(*best)); q->rip(gs, false);
                        bool all = true;
                        for (size_t k = 0; k < grp.size(); ++k) { int m = grp[k];
                            q->maze_escapes.clear();   // the ways out of the pins of the nets still to come kept clear
                            for (size_t k2 = k + 1; k2 < grp.size(); ++k2) for (int pi : I.bd.byn[grp[k2]]) if (!I.bd.pads[pi].tht && I.bd.pads[pi].mind < 1.0) q->maze_escapes.push_back(pi);
                            bool okm = mz(*q, m); q->maze_escapes.clear();
                            if (!okm) { all = false; break; } laid(*q, m); }
                        if (getenv("FIELD_ROUNDS")) { fprintf(stderr, "maze order"); for (int m : grp) fprintf(stderr, " %s", I.bd.net_names[m].c_str()); fprintf(stderr, ": %s\n", all ? "all laid" : "no"); }
                        if (all) { g = std::move(q); ok = true; break; }
                    } while (std::next_permutation(grp.begin(), grp.end()));
                }
            }
            if (ok && g->done + g->joined > best->done + best->joined) { g->retried = "maze orders"; best = std::move(g); ++mazed; }
        }
    }
    };
    double t_mf0 = now();
    if (I.sc.opt.maze_first && !best->failed.empty()) { if (over()) out.skipped.push_back("maze"); else { say("maze"); maze_stage(); say("maze"); } }   // the maze before negotiation: it lands most nets the lanes cannot, in a fraction of the time
    double t_mf1 = now();
    // (fewer on a bigger board: each try re-plans a group, which costs more there; a count)
    int negotiated = 0, tries_left = warm ? I.sc.opt.drag_negotiate_tries : std::max(std::min(2, I.sc.opt.negotiate_tries), std::min(I.sc.opt.negotiate_tries, I.sc.opt.negotiate_tries * 200 / std::max(1, I.bd.nconn)));   // (a budget of group re-plans, by count; a drag's step its own)
    if (!best->failed.empty() && I.sc.opt.negotiate > 0 && over()) out.skipped.push_back("negotiation");
    for (int pass = 0; I.sc.opt.negotiate > 0 && pass < 3 && !best->failed.empty() && !over(); ++pass) {
        say("negotiation");
        bool any = false;
        std::vector<int> fails; for (auto &x : best->failed) fails.push_back(x.first);
        for (int fnet : fails) {
            bool still = false; for (auto &x : best->failed) if (x.first == fnet) still = true;
            if (!still || best->pins.count(fnet) || best->clr_blocked.count(fnet)) continue;
            bool won = false;
            for (int mode = 0; mode < (warm ? 1 : 2) && !won; ++mode)   // the holders by copper in its box, then (cold) those round its pads
            for (int k : {I.sc.opt.negotiate, 2 * I.sc.opt.negotiate}) {
                if (tries_left <= 0) break;
                std::vector<int> h = best->holders(fnet, k, mode == 1); if (h.empty()) break;
                std::set<int> grp(h.begin(), h.end()); grp.insert(fnet);
                std::vector<int> order = {fnet}; for (int n : h) order.push_back(n);
                // the group planned again, the nets that failed in the try before first (a few tries, counted)
                for (int tri = 0; tri < 4 && !won && tries_left > 0 && !over(); ++tri) {
                    --tries_left;
                    std::unique_ptr<Field> f(new Field(*best));
                    if (I.sc.opt.negotiate_history && I.sc.opt.history > 0) f->hist = &history;
                    f->rip(grp, false); f->plan_list(order);
                    for (int n : h) f->ripped_times[n] += 1;
                    std::vector<int> lost; for (auto &x : f->failed) if (grp.count(x.first)) lost.push_back(x.first);
                    if (I.sc.opt.negotiate_history && I.sc.opt.history > 0) for (int n : lost) grow_hist(*f, n);
                    if (getenv("FIELD_ROUNDS")) { fprintf(stderr, "negotiate %s try %d:", I.bd.net_names[fnet].c_str(), tri); for (int n : order) fprintf(stderr, " %s", I.bd.net_names[n].c_str()); fprintf(stderr, ": %d -> %d, lost", best->done + best->joined, f->done + f->joined); for (int n : lost) fprintf(stderr, " %s", I.bd.net_names[n].c_str()); fprintf(stderr, "\n"); }
                    if (f->done + f->joined > best->done + best->joined) { best = std::move(f); any = true; won = true; ++negotiated; break; }
                    if (lost.empty()) break;
                    std::vector<int> o2 = lost; for (int n : order) if (std::find(lost.begin(), lost.end(), n) == lost.end()) o2.push_back(n);
                    if (o2 == order) break;
                    order = o2;
                }
                if (won) break;
            }
        }
        if (!any) break;
    }
    // the pin row: a net still left out whose pad sits among other nets' pads of a fine-pitch part competes with them
    // for the way out of that row; it and the nets of the pads beside it are planned again together in every order
    // of the neighbours (the left-out net first), the board's other copper kept (counted, deterministic)
    for (int pass = 0; pass < 2 && I.sc.opt.pin_orders > 0 && !best->failed.empty(); ++pass) {
        bool any = false; std::vector<int> fails; for (auto &x : best->failed) fails.push_back(x.first);
        for (int fnet : fails) {
            bool still = false; for (auto &x : best->failed) if (x.first == fnet) still = true;
            if (!still || best->pins.count(fnet)) continue;
            std::vector<int> nb;
            for (int pi : I.bd.byn[fnet]) { const Pad &p = I.bd.pads[pi];
                for (auto &q : I.bd.pads) if (q.ref == p.ref && q.idx != pi && q.net >= 0 && q.net != fnet && I.bd.is_signal[q.net] && !best->pins.count(q.net) && !best->marked.count(q.net)
                        && dist(q.c(), p.c()) < 1.6 && std::find(nb.begin(), nb.end(), q.net) == nb.end()) nb.push_back(q.net); }
            if (nb.empty()) continue;
            if (nb.size() > 4) nb.resize(4);
            std::sort(nb.begin(), nb.end());
            int tries = 0; bool won = false;
            do {
                if (++tries > I.sc.opt.pin_orders) break;
                std::unique_ptr<Field> f(new Field(*best));
                std::set<int> grp(nb.begin(), nb.end()); grp.insert(fnet);
                f->rip(grp, false);
                std::vector<int> order = {fnet}; for (int n : nb) order.push_back(n);
                f->plan_list(order);
                if (getenv("FIELD_ROUNDS")) { fprintf(stderr, "pin row %s:", I.bd.net_names[fnet].c_str()); for (int n : order) fprintf(stderr, " %s", I.bd.net_names[n].c_str()); fprintf(stderr, ": %d -> %d\n", best->done + best->joined, f->done + f->joined); }
                if (f->done + f->joined > best->done + best->joined) { best = std::move(f); won = true; any = true; break; }
            } while (std::next_permutation(nb.begin(), nb.end()));
            (void)won;
        }
        if (!any) break;
    }
    double t_rs0 = now(); out.timing.push_back({"negotiate", t_rs0 - t_neg0 - (t_mf1 - t_mf0)});
    // restarts: nets still left out are often a matter of phase (the scan of a hub over a millimetre lattice routes
    // each of them at a neighbouring position): plan again with the candidate lanes' lattice moved by a fraction of
    // its step, the left-out nets first, and negotiate there; keep the best (counted, deterministic)
    for (int k = 1; k <= I.sc.opt.restarts && !warm && !best->failed.empty(); ++k) {
        std::vector<int> fl; for (auto &x : best->failed) fl.push_back(x.first);
        for (int n : first) if (std::find(fl.begin(), fl.end(), n) == fl.end()) fl.push_back(n);
        std::unique_ptr<Field> f(new Field(*I.base)); f->phase = I.K.PITCH * 0.75 * k / (I.sc.opt.restarts + 1);
        if (I.sc.opt.restart_vias) { static const double vc[6] = {1.5, 0.67, 1.25, 0.8, 2.0, 0.5}; f->K.VIA_COST = I.K.VIA_COST * vc[(k - 1) % 6]; }   // (and the hop's price varied)
        if (!gfirst.empty()) f->reserve_ground(&gfirst);
        if (!history.empty()) f->hist = &history;
        f->quick_rounds = I.sc.opt.quick_retries;
        keep_escapes(*f, fl);
        run(*f, fl); f->rounds = best->rounds + 1; f->retried = "restart " + std::to_string(k);
        learn_escapes(*f);
        // a negotiation pass on it
        int tl = I.sc.opt.negotiate_tries / 2;
        std::vector<int> fails; for (auto &x : f->failed) fails.push_back(x.first);
        for (int fnet : fails) {
            bool still = false; for (auto &x : f->failed) if (x.first == fnet) still = true;
            if (!still || f->pins.count(fnet) || tl <= 0) continue;
            std::vector<int> h = f->holders(fnet, I.sc.opt.negotiate); if (h.empty()) continue;
            std::set<int> grp(h.begin(), h.end()); grp.insert(fnet);
            std::vector<int> order = {fnet}; for (int n : h) order.push_back(n);
            for (int tri = 0; tri < 3 && tl > 0; ++tri) {
                --tl; std::unique_ptr<Field> g2(new Field(*f)); g2->rip(grp, false); g2->plan_list(order);
                std::vector<int> lost; for (auto &x : g2->failed) if (grp.count(x.first)) lost.push_back(x.first);
                if (g2->done + g2->joined > f->done + f->joined) { f = std::move(g2); break; }
                if (lost.empty()) break;
                std::vector<int> o2 = lost; for (int n : order) if (std::find(lost.begin(), lost.end(), n) == lost.end()) o2.push_back(n);
                order = o2;
            }
        }
        if (getenv("FIELD_ROUNDS")) { fprintf(stderr, "restart %d: %d connections, failed", k, f->done + f->joined); for (auto &x : f->failed) fprintf(stderr, " %s", I.bd.net_names[x.first].c_str()); fprintf(stderr, "\n"); }
        if (f->done + f->joined > best->done + best->joined) best = std::move(f);
    }
    double t_mz0 = now(); out.timing.push_back({"restarts", t_mz0 - t_rs0});
    // the last stage: each net still left out, routed by the grid maze against everything planned (its own partial
    // copper taken up first); kept only when it adds connections
    if (!I.sc.opt.maze_first) maze_stage();
    double t_wide0 = now(); out.timing.push_back({"maze", t_wide0 - t_mz0 + (t_mf1 - t_mf0)});
    // a rail too wide for its lanes or hops: say so, and what width would fit (the rail planned alone on the board as
    // it is, narrower and narrower; nothing kept.  A cold plan's: a drag's step says nothing new here and it cost 0.5 s)
    for (auto &x : best->failed) {
        int n = x.first; if (!I.bd.is_rail[n] || warm || !I.sc.opt.wide_search) continue;
        double w0 = I.bd.rail_w[n]; std::string fit;
        for (double w : {w0 * 0.8, w0 * 0.6, w0 * 0.4, w0 * 0.3, w0 * 0.2, I.K.W * 2, I.K.W * 1.5, I.K.W}) {
            if (w >= w0 || w < I.K.W - 1e-9) continue;
            std::unique_ptr<Field> f(new Field(*best)); f->width_override[n] = w;
            std::set<int> one = {n}; f->rip(one, false); f->plan_list({n});
            bool ok = true; for (auto &y : f->failed) if (y.first == n) ok = false;
            if (ok) { char b[80]; snprintf(b, sizeof b, "%.2f mm", w); fit = b; break; }
        }
        char b[300]; snprintf(b, sizeof b, "%s (%.2f mm): too wide for the lanes or hops between its pads here", I.bd.net_names[n].c_str(), w0);
        std::string m = b; m += fit.empty() ? "; it does not route even at the track width (the room is taken, not too narrow)" : "; at " + fit + " it routes";
        out.wide.push_back(m);
    }
    out.timing.push_back({"wide rails", now() - t_wide0});
    if (negotiated) best->retried += (best->retried.empty() ? "" : "; ") + std::string("negotiated ") + std::to_string(negotiated);
    double t2 = now();
    out.timing.push_back({"plan", t2 - t1});
    if (I.sc.opt.maze_last && !best->nodot.empty() && I.sc.opt.ground_maze_first) {   // a ground pad with no via: the maze first (milliseconds), the re-plan only if that fails
        std::vector<std::tuple<int, int>> still;
        for (auto &[n, pi] : best->nodot) if (!best->maze_ground(n, pi, I.sc.opt.maze_res, I.sc.opt.maze_ground_reach, 400000)) still.push_back({n, pi});
        best->nodot = still;
        // still none: the signal copper crowding the pad taken up, the pad's via placed, those nets planned again
        // (the planner, then the maze); kept when no join is lost
        std::vector<std::tuple<int, int>> left2;
        for (auto &[n, pi] : best->nodot) {
            const Pad &pd = I.bd.pads[pi]; std::set<int> near;
            double R = std::max(pd.w, pd.h) / 2 + 1.0;
            for (auto &t : best->tracks) if (t.stage == 1 && I.bd.is_signal[t.net] && !best->pins.count(t.net) && !best->marked.count(t.net) && d_pt_prim(pd.c(), t.path.p.empty() ? Prim::line(pd.c(), pd.c()) : t.path.p[0]) < 1e9) {
                for (auto &q : t.path.p) if (d_pt_prim(pd.c(), q) < R) { near.insert(t.net); break; } }
            for (auto &v : best->vias) if (v.stage == 1 && I.bd.is_signal[v.net] && !best->pins.count(v.net) && dist(v.p, pd.c()) < R) near.insert(v.net);
            bool fixed = false;
            if (!near.empty() && near.size() <= 4) {
                std::unique_ptr<Field> g(new Field(*best)); int before = g->done + g->joined;
                g->rip(near, false);
                std::vector<std::tuple<int, int>> nd2; for (auto &x : g->nodot) if (std::get<1>(x) != pi) nd2.push_back(x); g->nodot = nd2;
                bool dotted = g->seat_plane_via(n, pd.c()) || g->maze_ground(n, pi, I.sc.opt.maze_res, I.sc.opt.maze_ground_reach, 400000);
                if (dotted) {
                    std::vector<int> order(near.begin(), near.end()); g->plan_list(order);
                    std::vector<int> lost; for (auto &x : g->failed) if (near.count(x.first)) lost.push_back(x.first);
                    for (int m : lost) { std::unique_ptr<Field> h(new Field(*g)); h->rip({m}, false);
                        if (h->maze_route(m, I.sc.opt.maze_res, I.sc.opt.maze_grow, I.sc.opt.maze_budget)) { int t2 = (int)h->terms[m].size(); h->done += t2 - 1; h->got_by[m] = t2 - 1; g = std::move(h); } }
                    if (g->done + g->joined >= before) { best = std::move(g); fixed = true; }
                }
            }
            if (!fixed) left2.push_back({n, pi});
        }
        best->nodot = left2;
    }
    if (!best->nodot.empty() && over()) out.skipped.push_back("ground re-plan");
    if (!best->nodot.empty() && !incr && !(I.use_field && I.sc.opt.ground_learned) && !over()) {   // a ground pad found no place for its via: plan again with every ground dot kept free first
        if (!I.base_reserve) { I.base_reserve.reset(new Field(*I.base)); I.base_reserve->reserve_ground(); }
        std::unique_ptr<Field> f(new Field(*I.base_reserve)); run(*f, best->first); f->rounds = best->rounds + 1; f->retried = "ground dots reserved";
        if (f->done + f->joined >= best->done + best->joined && f->nodot.size() < best->nodot.size()) best = std::move(f);
        out.timing.push_back({"ground retry", now() - t2});
    } else if (!best->nodot.empty() && I.use_field && I.sc.opt.ground_learned) {
        // learned from the plan: the ground pads that found no via get theirs first, and only the nets planned near
        // them are planned again (a field's planning is too slow to do every net again for a few vias)
        std::unique_ptr<Field> f(new Field(*best)); f->retry_incremental(I.sc.opt.retry_margin, {}); f->rounds = best->rounds + 1; f->retried = "ground dots placed first";
        if (f->done + f->joined >= best->done + best->joined && f->nodot.size() < best->nodot.size()) best = std::move(f);
        out.timing.push_back({"ground retry", now() - t2});
    }
    if (!warm && !best->failed.empty() && !over()) { double tm = now(); say("maze"); maze_stage(); out.timing.push_back({"maze after", now() - tm}); }   // (the ground retry's plan: its nets left out mazed too)
    if (I.sc.opt.maze_last && !best->nodot.empty()) {   // a ground pad still with no via: the maze finds the nearest place one fits
        std::vector<std::tuple<int, int>> still;
        for (auto &[n, pi] : best->nodot) if (!best->maze_ground(n, pi, I.sc.opt.maze_res, I.sc.opt.maze_ground_reach, 400000)) still.push_back({n, pi});
        best->nodot = still;
    }
    double t3 = now();
    Field &f = *best;
    if (I.warm) I.last_hints = f.make_hints();
    f.prune_dangling();   // (copper that joins nothing: no via on one layer, no dead stub)
    if (I.sc.opt.round_joins) { auto jr = f.round_joins(I.sc.opt.join_radius); out.joins = jr.first; out.joins_rounded = jr.second; }
    // the plan
    out.done = f.done; out.joined = f.joined; out.rounds = f.rounds; out.retried = f.retried; out.chart_name = I.use_field ? "field" : I.ch.name; out.signal_conn_of = I.bd.nconn;
    std::map<int, int> idx;
    auto netplan = [&](int n) -> NetPlan & {
        auto it = idx.find(n);
        if (it != idx.end()) return out.nets[it->second];
        NetPlan np; np.name = I.bd.net_names[n];
        np.cls = I.bd.is_true_signal[n] ? "signal" : I.bd.is_rail[n] ? "rail" : "ground";
        idx[n] = (int)out.nets.size(); out.nets.push_back(np); return out.nets.back();
    };
    for (int n : I.bd.signal) netplan(n);
    for (int n : I.bd.power) netplan(n);
    for (auto &t : f.tracks) netplan(t.net).tracks.push_back({t.L, t.path, t.w});
    static const char *KIND[3] = {"dot", "corner", "power"};
    for (auto &v : f.vias) netplan(v.net).vias.push_back({v.p, KIND[v.kind]});
    for (int n : I.bd.signal) {
        NetPlan &np = netplan(n); np.terminals = f.has_terms[n] ? (int)f.terms[n].size() : 0; np.joined = f.joined_by_net[n];
        auto it = f.netlog.find(n);
        if (it != f.netlog.end()) { np.attached = it->second.att; np.spines = it->second.spines; np.doglegs = it->second.dog; np.spine_view = it->second.sw ? 1 : 0; np.spine_level = it->second.v; }
        auto tr = f.trees.find(n); if (tr != f.trees.end()) np.branches = tr->second;
        if (f.marked.count(n)) { np.marked = true; np.marked_ok = f.marked_ok.count(n) && f.marked_ok.at(n); }
    }
    for (auto &w : out.wide) { Problem p; p.kind = "rail too wide"; p.what = w; out.problems.push_back(p); }
    if (I.sc.power_layer.empty()) {   // today's stack: the wide rails would rather be a power layer's regions
        std::string w; double wide = 4 * I.K.PITCH; for (auto &n : I.sc.nets) if (n.cls == NetIn::RAIL && n.width >= wide) w += (w.empty() ? "" : ", ") + n.name;
        if (!w.empty()) { Problem p; p.kind = "wide rails"; p.what = "these rails want a power layer (a region each, not copper across the front): " + w + "; a stack with layers.power plans them so"; out.problems.push_back(p); }
    }
    for (auto &nm : I.regions_tracks) { Problem p; p.kind = "power layer"; p.what = nm + ": wanted a region of the power layer, but its pads cannot be joined there at its width (another rail's region is in the way): routed as tracks"; out.problems.push_back(p); }
    for (auto &[n, w0, wn, len] : f.necks) {   // a rail landed only by necking down where its width did not fit
        NeckOut nk; nk.net = I.bd.net_names[n]; nk.width = w0; nk.neck = wn; nk.length = len; out.necks.push_back(nk);
        Problem p; p.kind = "neck"; char b[240]; snprintf(b, sizeof b, "%s (%.2f mm) necks to %.2f mm for %.1f mm where its width does not fit", nk.net.c_str(), w0, wn, len); p.what = b; out.problems.push_back(p);
    }
    for (auto &[n, miss] : f.failed) {
        LeftOut lo; lo.net = I.bd.net_names[n]; lo.missing = miss; lo.reason = "no spine reaches every terminal";
        { auto cb = f.clr_blocked.find(n); if (cb != f.clr_blocked.end()) lo.reason = cb->second; }
        for (auto &w : out.wide) if (w.rfind(lo.net + " (", 0) == 0) lo.reason = w;
        out.left_out.push_back(lo);
    }
    {   // ground: every ground pad must reach the plane (a via or a through-hole pad in its copper); one that does
        // not is counted, listed and marked, never silent
        for (auto &nn : I.sc.nets) if (nn.cls == NetIn::GROUND) { auto it = I.bd.net_id.find(nn.name); if (it == I.bd.net_id.end()) continue;
          int gnd = it->second; bool is_plane = nn.name == I.plane_net;
          bool is_region = false; double rw = 0; for (auto &[rn, w] : I.region_nets) if (rn == nn.name) { is_region = true; rw = w; }
          if (is_region) is_plane = true;
          PlaneOut po; po.net = nn.name; po.layer = is_plane ? I.sc.power_layer : I.sc.layer_names[3];
          if (is_region && I.regions) { po.outline = I.regions->loops[gnd]; po.priority = 1; po.width = rw; auto nt = I.regions->note.find(gnd); if (nt != I.regions->note.end()) po.note = nt->second; }
            po.pads = (int)I.bd.byn[gnd].size();
            auto miss = ground_unreached(I.bd, out, I.K.VD, gnd);
            po.unjoined = (int)miss.size(); out.planes.push_back(po);
            if (!is_plane) { out.ground_pads += po.pads; out.ground_unjoined += po.unjoined; out.ground_fronted = f.ground_fronted; }
            for (int pi : miss) {
                const Pad &pd = I.bd.pads[pi]; bool listed = false;
                for (auto &nd : f.nodot) if (std::get<1>(nd) == pi) listed = true;   // (listed below: no place for its via)
                if (!listed) { LeftOut lo; lo.net = I.bd.net_names[gnd]; lo.ref = pd.ref; lo.pad = pd.num; lo.missing = 1; lo.reason = "its copper reaches no via and no through-hole pad (self-check)"; out.left_out.push_back(lo); }
                Problem pr; pr.kind = "ground pad"; pr.at = pd.c();
                pr.what = pd.ref + "." + pd.num + " (" + I.bd.net_names[gnd] + ") reaches no plane: no room for its via, and no front track to a via or through-hole pad of its net fits";
                out.problems.push_back(pr);
            }
        }
    }
    {   // the self-check: a net counts only the joins its copper really makes
        auto real = joins_by_copper(I.bd, out, I.K.VD);
        std::map<int, int> miss; for (auto &[n, m] : f.failed) miss[n] += m;
        for (int n : I.bd.signal) {
            if (f.marked.count(n) && !(f.marked_ok.count(n) && f.marked_ok.at(n))) continue;
            int claimed = (int)I.bd.byn[n].size() - 1 - miss[n];
            int got = real.count(I.bd.net_names[n]) ? real[I.bd.net_names[n]] : 0;
            if (claimed <= 0 || got >= claimed) continue;
            int d = claimed - got; out.done -= d; out.copper_unjoined += d;
            LeftOut lo; lo.net = I.bd.net_names[n]; lo.missing = d; lo.reason = "planned, but its copper does not join (self-check)";
            out.left_out.push_back(lo);
        }
    }
    for (auto &[n, ok] : f.marked_ok) if (!ok) { LeftOut lo; lo.net = I.bd.net_names[n]; lo.missing = (int)I.bd.byn[n].size() - 1; lo.reason = "marked: no front path"; out.left_out.push_back(lo); }
    for (auto &[n, pi] : f.nodot) { LeftOut lo; lo.net = I.bd.net_names[n]; lo.ref = I.bd.pads[pi].ref; lo.pad = I.bd.pads[pi].num; lo.missing = 1; lo.reason = "no place for its via"; out.left_out.push_back(lo); }
    out.fans = f.fan_groups;
    if (I.use_field) {
        const FieldGrid &fg = *static_cast<const FieldGrid *>(I.grid.get());
        density_field(f, fg, I.bd, out);
        std::vector<V> pc; for (auto &p : I.bd.pads) pc.push_back(p.c());
        { auto fp2 = fg.problems(pc); out.problems.insert(out.problems.end(), fp2.begin(), fp2.end()); }
        // why each net left out failed, where a person can see it: a pin crowded at a hub's centre, a lane cut at a
        // saddle between two shapes, or the room between its terminals taken by copper planned before it
        FieldSpec fs = place_field(I.field, I.f_at, I.f_rot, I.f_scale);
        for (auto &lo : out.left_out) {
            if (lo.reason != "no spine reaches every terminal") continue;
            auto it = I.bd.net_id.find(lo.net); if (it == I.bd.net_id.end()) continue;
            const auto &pp = I.bd.byn[it->second]; if (pp.empty()) continue;
            Problem pr; pr.kind = "left out"; pr.at = I.bd.pads[pp[0]].c(); std::string why;
            for (auto &sh : fs.shapes) if (sh.type == "hub") for (int pi : pp) {
                double d = dist(I.bd.pads[pi].c(), sh.at);
                if (d < 3.0 && why.empty()) { char b[200]; snprintf(b, sizeof b, "crowded at hub %s: pin %s.%s is %.1f mm from its centre, where the hub's hops converge and its neighbours' dots take the room", sh.id.c_str(), I.bd.pads[pi].ref.c_str(), I.bd.pads[pi].num.c_str(), d); why = b; pr.at = I.bd.pads[pi].c(); }
            }
            if (why.empty()) for (auto &sh : fs.shapes) if (sh.band.on && why.empty()) {   // across a band (lanes cannot cross it)
                ChartSpec cs; cs.type = "stroke"; cs.points = sh.points; cs.polyline = sh.polyline; cs.radius = sh.radius; cs.pieces = sh.pieces;
                Chart sc_ = make_chart(cs, I.bd.box);
                for (size_t a = 0; a < pp.size() && why.empty(); ++a) for (size_t b2 = a + 1; b2 < pp.size() && why.empty(); ++b2) {
                    Prim seg = Prim::line(I.bd.pads[pp[a]].c(), I.bd.pads[pp[b2]].c()); std::vector<V> xx;
                    for (auto &q : sc_.cv.pc) spoke_x(seg, q, xx);
                    if (!xx.empty()) { why = "its terminals lie on both sides of band " + sh.id + ": lanes cannot cross it and no hop under it found room"; pr.at = xx[0]; }
                }
            }
            if (why.empty()) {
                Box b; for (int pi : pp) b.add(I.bd.pads[pi].c()); b = b.grown(2.0);
                for (auto &sd : fg.saddles()) if (why.empty() && sd.level > fg.lane_min() && sd.at.x >= b.x0 && sd.at.x <= b.x1 && sd.at.y >= b.y0 && sd.at.y <= b.y1) {
                    char t[200]; snprintf(t, sizeof t, "lane cut at the saddle between %s and %s (level %.1f): its terminals lie on both sides", fs.shapes[sd.a].id.c_str(), fs.shapes[sd.b].id.c_str(), sd.level); why = t; pr.at = sd.at; pr.level = sd.level; }
            }
            if (why.empty()) {   // name the nets whose lanes fill the box between its terminals
                Box b; for (int pi : pp) b.add(I.bd.pads[pi].c()); b = b.grown(1.0);
                std::map<std::string, double> len;
                for (auto &np : out.nets) { if (np.name == lo.net) continue; for (auto &t : np.tracks) if (t.layer == LANE) for (auto &q : t.path.p) { V m = q.at(0.5); if (m.x >= b.x0 && m.x <= b.x1 && m.y >= b.y0 && m.y <= b.y1) len[np.name] += q.length(); } }
                std::vector<std::pair<double, std::string>> v; for (auto &[n, l] : len) v.push_back({-l, n});
                std::sort(v.begin(), v.end());
                why = "the lanes between its terminals are taken by nets planned before it";
                for (size_t i = 0; i < v.size() && i < 3; ++i) why += (i ? ", " : " (most: ") + v[i].second;
                if (!v.empty()) why += ")";
            }
            lo.reason = why; pr.what = lo.net + ": " + why; out.problems.push_back(pr);
        }
        out.lanes_built = (int)fg.lanes_built(); out.lane_build_s = fg.build_secs();
        out.bands = I.bands;
        for (auto &b : I.bands) {
            if (b.hub_order_crossings) {
                Problem p; p.kind = "order crossings at the hub"; p.count = b.hub_order_crossings;
                p.what = "band " + b.band + ": " + std::to_string(b.hub_order_crossings) + " spokes pass under another band net's ring (pin order round the hub against the band's order)";
                if (!b.swap_plan.empty()) p.what += "; " + std::to_string(b.swap_plan.size()) + " pin swaps would leave " + std::to_string(b.crossings_after_plan);
                if (!b.crossings.empty()) p.at = b.crossings[0].at;
                out.problems.push_back(p);
            }
            if (b.fan_order_crossings) { Problem p; p.kind = "order crossings at the fan"; p.count = b.fan_order_crossings; p.what = "band " + b.band + ": the pads' order against the band's"; out.problems.push_back(p); }
            for (auto &nt : b.notes) { Problem p; p.kind = "band"; p.what = b.band + ": " + nt; out.problems.push_back(p); }
        }
    } else density(f, I.ch, I.bd, out);
    { int gnd = -1; for (auto &nn : I.sc.nets) if (nn.cls == NetIn::GROUND && nn.name != I.plane_net) { auto it = I.bd.net_id.find(nn.name); if (it != I.bd.net_id.end()) gnd = it->second; }
      out.plane = plane_report(I.bd, out, I.K, gnd);
      if (out.plane.longest_run_mm >= 4.0) {   // a slot in the plane long enough that a return current must go round it
          Problem p; p.kind = "plane slot"; p.at = (out.plane.run_from + out.plane.run_to) * 0.5;
          char b[200]; snprintf(b, sizeof b, "antipads merge into a %.1f mm slot in the ground plane (%s); %.1f %% of the plane is cut", out.plane.longest_run_mm, I.sc.layer_names[3].c_str(), out.plane.removed_pct);
          p.what = b; out.problems.push_back(p);
      } }
    double t4 = now();
    out.timing.push_back({"room", t4 - t3});
    out.timing.push_back({"total", t4 - t0});
    out.digest = plan_digest(out);
    return out;
}

// FNV-1a over the plan's geometry and outcome (not its timing)
uint64_t plan_digest(const Plan &p) {
    uint64_t h = 1469598103934665603ULL;
    auto byte = [&](uint8_t b) { h ^= b; h *= 1099511628211ULL; };
    auto bytes = [&](const void *d, size_t n) { const uint8_t *c = (const uint8_t *)d; for (size_t i = 0; i < n; ++i) byte(c[i]); };
    auto dbl = [&](double x) { if (x == 0) x = 0; bytes(&x, 8); };
    auto i32 = [&](int x) { bytes(&x, 4); };
    auto str = [&](const std::string &s) { bytes(s.data(), s.size()); byte(0); };
    for (auto &n : p.nets) {
        str(n.name);
        for (auto &t : n.tracks) {
            i32(t.layer); dbl(t.width);
            for (auto &q : t.path.p) { byte(q.arc); dbl(q.a.x); dbl(q.a.y); dbl(q.b.x); dbl(q.b.y); if (q.arc) { dbl(q.c.x); dbl(q.c.y); dbl(q.r); dbl(q.sw); } }
        }
        for (auto &v : n.vias) { dbl(v.at.x); dbl(v.at.y); str(v.kind); }
    }
    for (auto &l : p.left_out) { str(l.net); i32(l.missing); }
    i32(p.done); i32(p.joined); i32(p.rounds);
    i32(p.lanes_busiest_cut); i32(p.lanes_room_there); i32(p.hops_busiest_cut); i32(p.hops_room_there);
    return h;
}


static void build_regions(Planner::Impl &I) {
    auto R = std::make_unique<Planner::Impl::Regions>(); Planner::Impl::Regions &G = *R;
    const Board &bd = I.bd; G.res = 0.25; G.x0 = bd.box.x0; G.y0 = bd.box.y0;
    G.nx = (int)((bd.box.x1 - bd.box.x0) / G.res) + 2; G.ny = (int)((bd.box.y1 - bd.box.y0) / G.res) + 2;
    const size_t NC = (size_t)G.nx * G.ny; G.owner.assign(NC, -2);   // -2: the background's, -1: outside
    auto xy = [&](size_t c) { return V(G.x0 + (double)(c % G.nx) * G.res, G.y0 + (double)(c / G.nx) * G.res); };
    for (size_t c = 0; c < NC; ++c) if (!bd.region.point_free(xy(c), I.sc.rules.edge)) G.owner[c] = -1;
    auto cell = [&](V q) -> long { long ix = (long)std::floor((q.x - G.x0) / G.res + 0.5), iy = (long)std::floor((q.y - G.y0) / G.res + 0.5); if (ix < 0 || iy < 0 || ix >= G.nx || iy >= G.ny) return -1; return iy * G.nx + ix; };
    auto claim_disk = [&](V c0, double r, int net) { int k = (int)std::ceil(r / G.res) + 1; long c = cell(c0); if (c < 0) return;
        int cx = (int)(c % G.nx), cy = (int)(c / G.nx);
        for (int dy = -k; dy <= k; ++dy) for (int dx = -k; dx <= k; ++dx) { int x = cx + dx, y = cy + dy; if (x < 0 || y < 0 || x >= G.nx || y >= G.ny) continue;
            size_t q = (size_t)y * G.nx + x; if (G.owner[q] != -2) continue; if (dist(xy(q), c0) <= r) G.owner[q] = net; } };
    auto nets = I.region_nets; std::stable_sort(nets.begin(), nets.end(), [](const auto &a, const auto &b) { return a.second > b.second; });
    for (auto &[name, w] : nets) {
        auto it = bd.net_id.find(name); if (it == bd.net_id.end()) continue; int net = it->second;
        const auto &ps = bd.byn[net]; if (ps.empty()) continue;
        double rr = std::max(0.8, w) + 0.3;
        for (int pi : ps) claim_disk(bd.pads[pi].c(), rr, net);
        // the pads joined: a minimum spanning tree over them, each edge a corridor of its width (cells already another
        // region's are not taken: the corridor stops, and the region may stay in pieces, said below)
        size_t n = ps.size(); std::vector<char> in(n, 0); std::vector<double> best(n, 1e300); std::vector<int> from(n, -1); best[0] = 0;
        for (size_t it2 = 0; it2 < n; ++it2) {
            size_t u = n; for (size_t k = 0; k < n; ++k) if (!in[k] && (u == n || best[k] < best[u])) u = k;
            in[u] = 1;
            if (from[u] >= 0) { V a = bd.pads[ps[from[u]]].c(), b = bd.pads[ps[u]].c(); double L = dist(a, b); int steps = std::max(1, (int)std::ceil(L / (G.res / 2)));
                for (int k = 0; k <= steps; ++k) claim_disk(a + (b - a) * ((double)k / steps), w / 2 + 0.2, net); }
            for (size_t k = 0; k < n; ++k) if (!in[k]) { double d = dist(bd.pads[ps[u]].c(), bd.pads[ps[k]].c()); if (d < best[k]) { best[k] = d; from[k] = (int)u; } }
        }
        // in pieces?  the pads in the largest piece; the rest said
        std::vector<int> comp(NC, -1); int nc = 0; std::vector<int> stk;
        for (size_t c = 0; c < NC; ++c) if (G.owner[c] == net && comp[c] < 0) { stk = {(int)c}; comp[c] = nc;
            while (!stk.empty()) { int q = stk.back(); stk.pop_back(); int qx = q % G.nx, qy = q / G.nx;
                const int DX[4] = {1, -1, 0, 0}, DY[4] = {0, 0, 1, -1};
                for (int d = 0; d < 4; ++d) { int x = qx + DX[d], y = qy + DY[d]; if (x < 0 || y < 0 || x >= G.nx || y >= G.ny) continue; size_t c2 = (size_t)y * G.nx + x; if (G.owner[c2] == net && comp[c2] < 0) { comp[c2] = nc; stk.push_back((int)c2); } } }
            ++nc; }
        if (nc > 1) G.note[net] = "its region is in " + std::to_string(nc) + " pieces (a corridor at its width meets another rail's region): its pads reach the piece they are in";
        // the outline: each piece's cell edges linked into loops (outer loops; a region's holes are the background's anyway)
        std::map<std::pair<long, long>, std::vector<std::pair<long, long>>> nxt;   // grid corner -> next corner (counter-clockwise)
        auto own = [&](int x, int y) { return x >= 0 && y >= 0 && x < G.nx && y < G.ny && G.owner[(size_t)y * G.nx + x] == net; };
        for (int y = 0; y < G.ny; ++y) for (int x = 0; x < G.nx; ++x) if (own(x, y)) {
            // corners of cell (x,y): (x,y)..(x+1,y+1) in corner units; an edge where the neighbour is not ours
            if (!own(x, y - 1)) nxt[{x, y}].push_back({x + 1, y});
            if (!own(x + 1, y)) nxt[{x + 1, y}].push_back({x + 1, y + 1});
            if (!own(x, y + 1)) nxt[{x + 1, y + 1}].push_back({x, y + 1});
            if (!own(x - 1, y)) nxt[{x, y + 1}].push_back({x, y});
        }
        std::vector<std::vector<V>> loops;
        while (!nxt.empty()) {
            auto st = nxt.begin()->first; std::vector<V> loop; auto cur = st;
            for (int guard = 0; guard < 1000000; ++guard) {
                auto f = nxt.find(cur); if (f == nxt.end() || f->second.empty()) break;
                auto to = f->second.back(); f->second.pop_back(); if (f->second.empty()) nxt.erase(f);
                loop.push_back(V(G.x0 + (cur.first - 0.5) * G.res, G.y0 + (cur.second - 0.5) * G.res));
                cur = to; if (cur == st) break;
            }
            // straight runs to their ends
            std::vector<V> simp; for (size_t k = 0; k < loop.size(); ++k) { V a = loop[(k + loop.size() - 1) % loop.size()], b = loop[k], c = loop[(k + 1) % loop.size()];
                if (std::fabs(cross(b - a, c - b)) > 1e-12) simp.push_back(b); }
            if (simp.size() >= 3) { double area = 0; for (size_t k = 0; k < simp.size(); ++k) area += cross(simp[k], simp[(k + 1) % simp.size()]); if (area > 0) loops.push_back(simp); }
        }
        G.loops[net] = loops;
    }
    I.regions = std::move(R);
}
}  // namespace fp
