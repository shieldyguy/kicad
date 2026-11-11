// band.cpp: bands and their gathers as pinned lanes (band.h).  The funnel is the keys-radial study's
// (braid-experiments/keys-radial/tools/funnel.py): ring radius rho, peel angle a past the side, one reverse arc of
// radius R = (rho cos a - od) / (1 - cos a) landing on the band's parallel at offset od (measured toward the ring's
// own side), at arclength (rho + R) sin a from the hub along the stroke's first straight.
#include "band.h"
#include <algorithm>
#include <cstdio>
#include <map>
#include <set>
#include "field.h"
#include "parts.h"
#include "detmath.h"

namespace fp {

namespace {
std::string fmt(const char *f, double a, double b = 0, double c = 0) { char s[256]; snprintf(s, sizeof s, f, a, b, c); return s; }
void join(Path &P, const Path &Q) {
    for (auto q : Q.p) {
        if (q.length() < 1e-9) continue;
        if (!P.p.empty()) {
            if (dist(P.p.back().b, q.a) > 1e-6) P.p.push_back(Prim::line(P.p.back().b, q.a));
            q.a = P.p.back().b;
        }
        P.p.push_back(q);
    }
}
int inversions(const std::vector<double> &x) {   // pairs out of descending order
    int n = 0; for (size_t i = 0; i < x.size(); ++i) for (size_t j = i + 1; j < x.size(); ++j) if (x[i] < x[j] - 1e-9) ++n; return n;
}
}  // namespace

// crossings near the hub, physically: net j's spoke (from its dot straight out to its ring) passes under net i's ring
// when j's ring is the outer one and j's dot lies within the angles i's ring covers.  Angles psi are measured from
// straight behind the hub, + toward the + side; a + ring's copper covers [its dot, 90 deg + its peel], a - ring the mirror.
static int count_crossings(const std::vector<int> &side, const std::vector<double> &rho, const std::vector<double> &psi,
                           const double *alpha, double b0, std::vector<std::pair<int, int>> *pairs) {
    int n = (int)side.size(), c = 0;
    for (int i = 0; i < n; ++i) {
        double lo, hi;
        // (the copper of a ring runs from where its spoke lands, at its dot's angle, to the peel: the part behind is
        // never laid)
        if (side[i] > 0) { lo = psi[i]; hi = dm::PI / 2 + alpha[0]; }
        else { lo = -(dm::PI / 2 + alpha[1]); hi = psi[i]; }
        (void)b0;
        for (int j = 0; j < n; ++j) {
            if (j == i || rho[j] <= rho[i] + 1e-9) continue;
            if (psi[j] > lo + 1e-9 && psi[j] < hi - 1e-9) { ++c; if (pairs) pairs->push_back({j, i}); }
        }
    }
    return c;
}

static void crossings_and_swaps(BandReport &rep, const std::vector<PinnedLane> &out, size_t k0, const std::vector<std::string> &nets,
                                const std::vector<const PadIn *> &fp, V P, V X, V N0, const double *alpha, int n, int UP, double first,
                                double PF, double p, const BandOptions &bopt) {
    // per rank: its net's dot angle psi
    std::vector<double> psi(n, 0); std::vector<std::string> pref(n), pnum(n); std::vector<V> dir(n, V(0, 0));
    double a_back = dm::atan2(-X.y, -X.x);
    for (size_t i = k0; i < out.size(); ++i) {
        const PinnedLane &pl = out[i]; if (!pl.has_dot || pl.rank < 0 || pl.rank >= n) continue;
        V d = pl.dot - P; double dl = norm(d); if (dl < 1e-9) continue;
        dir[pl.rank] = d * (1.0 / dl);
        double y = dot(d, N0), x = -dot(d, X);   // x: toward straight behind; y: toward the + side
        psi[pl.rank] = dm::atan2(y, x);
        pref[pl.rank] = pl.pin_ref; pnum[pl.rank] = pl.pin_num;
    }
    (void)a_back;
    double b0 = std::min(0.5, p / first);
    auto eval = [&](const std::vector<int> &net_at, const std::vector<double> &psi_of, std::vector<std::pair<int, int>> *pairs) {
        std::vector<int> side(n); std::vector<double> rho(n), ps(n);
        for (int r = 0; r < n; ++r) {
            side[r] = r < UP ? 1 : -1; int k = side[r] > 0 ? (UP - 1) - r : r - UP;
            rho[r] = first + k * PF; ps[r] = psi_of[net_at[r]];
        }
        return count_crossings(side, rho, ps, alpha, b0, pairs);
    };
    std::vector<int> id(n); for (int r = 0; r < n; ++r) id[r] = r;
    std::vector<std::pair<int, int>> pairs;
    int base = eval(id, psi, &pairs);
    rep.hub_order_crossings = base;
    for (auto &[j, i] : pairs) {
        BandCrossing c; c.over = nets[j]; c.under = nets[i];
        int k = i < UP ? (UP - 1) - i : i - UP; c.at = P + dir[j] * (first + k * PF);
        rep.crossings.push_back(c);
    }
    auto hub_swappable = [&](int a, int b) {
        if (pref[a].empty() || pref[a] != pref[b]) return false;
        for (auto &g : bopt.swappable) if (g.ref == pref[a]) {
            bool ha = std::find(g.pins.begin(), g.pins.end(), pnum[a]) != g.pins.end(), hb = std::find(g.pins.begin(), g.pins.end(), pnum[b]) != g.pins.end();
            if (ha && hb) return true;
        }
        return false;
    };
    auto swaps = [&](const std::vector<int> &net_at, const std::vector<double> &psi_of, int cur, std::vector<PinSwap> &all) {
        for (int a = 0; a < n; ++a) for (int b = a + 1; b < n; ++b) {
            int na = net_at[a], nb = net_at[b];
            if (fp[na] && fp[nb]) {   // at the connector: the two nets exchange their places in the band
                std::vector<int> t = net_at; std::swap(t[a], t[b]); int c = eval(t, psi_of, nullptr);
                if (c < cur) { PinSwap s; s.kind = "connector"; s.ref = fp[na]->ref; s.pin_a = fp[na]->num; s.pin_b = fp[nb]->num; s.net_a = nets[na]; s.net_b = nets[nb]; s.removes = cur - c; s.after = c; all.push_back(s); }
            }
            if (hub_swappable(na, nb)) {   // at the hub: the two nets exchange pins (and dots)
                std::vector<double> q = psi_of; std::swap(q[na], q[nb]); int c = eval(net_at, q, nullptr);
                if (c < cur) { PinSwap s; s.kind = "hub"; s.ref = pref[na]; s.pin_a = pnum[na]; s.pin_b = pnum[nb]; s.net_a = nets[na]; s.net_b = nets[nb]; s.removes = cur - c; s.after = c; all.push_back(s); }
            }
        }
        std::stable_sort(all.begin(), all.end(), [](const PinSwap &x, const PinSwap &y) { return x.removes > y.removes; });
    };
    swaps(id, psi, base, rep.swaps);
    if (rep.swaps.size() > 8) rep.swaps.resize(8);
    // the plan: the connector order that crosses least (the nets in the order of their dots round the hub, either
    // way, or the best single swaps applied one after another), reached by swaps that each put one net in its place
    std::vector<int> target = id; int tbest = base;
    for (int dirn = 0; dirn < 2; ++dirn) {
        std::vector<int> t = id;
        std::stable_sort(t.begin(), t.end(), [&](int a, int b) { return dirn ? psi[a] > psi[b] : psi[a] < psi[b]; });
        int c = eval(t, psi, nullptr); if (c < tbest) { tbest = c; target = t; }
    }
    {   // the greedy single swaps, as a third candidate
        std::vector<int> net_at = id; int cur = base;
        for (int it = 0; it < 2 * n && cur > 0; ++it) {
            std::vector<PinSwap> all; std::vector<int> best_t; int bc = cur;
            for (int a = 0; a < n; ++a) for (int b = a + 1; b < n; ++b) if (fp[net_at[a]] && fp[net_at[b]]) { std::vector<int> t = net_at; std::swap(t[a], t[b]); int c = eval(t, psi, nullptr); if (c < bc) { bc = c; best_t = t; } }
            if (best_t.empty()) break;
            net_at = best_t; cur = bc;
        }
        if (cur < tbest) { tbest = cur; target = net_at; }
    }
    std::vector<int> net_at = id; int cur = base;
    for (int r = 0; r < n && cur > tbest; ++r) {
        if (net_at[r] == target[r]) continue;
        int q = r; while (q < n && net_at[q] != target[r]) ++q;
        if (q >= n || !fp[net_at[r]] || !fp[net_at[q]]) continue;
        PinSwap sw; sw.kind = "connector"; sw.ref = fp[net_at[r]]->ref; sw.pin_a = fp[net_at[r]]->num; sw.pin_b = fp[net_at[q]]->num;
        sw.net_a = nets[net_at[r]]; sw.net_b = nets[net_at[q]];
        std::swap(net_at[r], net_at[q]); int c = eval(net_at, psi, nullptr);
        sw.removes = cur - c; sw.after = c; cur = c; rep.swap_plan.push_back(sw);
    }
    rep.crossings_after_plan = cur;
}

std::vector<PinnedLane> build_bands(const FieldSpec &f, const std::vector<PadIn> &pads, double pitch_default, double dot_gap, std::vector<BandReport> &reps) {
    BandOptions o; o.all_pins = false; o.extend_rings = false; o.choose_split = false; o.far_gap = false; o.peel = false; std::vector<HubDot> others;
    return build_bands(f, pads, pitch_default, dot_gap, reps, o, others);
}

std::vector<PinnedLane> build_bands(const FieldSpec &f, const std::vector<PadIn> &pads, double pitch_default, double dot_gap,
                                    std::vector<BandReport> &reps, const BandOptions &bopt, std::vector<HubDot> &others) {
    std::vector<PinnedLane> out;
    Box big;   // (the stroke's own box: its chart's candidate grid covers only that)
    auto shape = [&](const std::string &id) -> const ShapeSpec * { for (auto &s : f.shapes) if (s.id == id) return &s; return nullptr; };
    for (auto &S : f.shapes) {
        if (S.type != "stroke" || !S.band.on) continue;
        BandReport rep; rep.band = S.id;
        const GatherSpec *gin = nullptr, *gout = nullptr;
        for (auto &g : f.gathers) {
            if (g.to == S.id) { const ShapeSpec *h = shape(g.from); if (h && h->type == "hub") gin = &g; }
            if (g.from == S.id && !shape(g.to) && !g.peel) gout = &g;
        }
        if (!gin) { rep.notes.push_back("no gather from a hub into this band: the band is not pinned"); reps.push_back(rep); continue; }
        const ShapeSpec &H = *shape(gin->from); rep.from = H.id; rep.to = gout ? gout->to : "";
        ChartSpec cs; cs.type = "stroke"; cs.points = S.points; cs.tol = S.tol; cs.polyline = S.polyline; cs.radius = S.radius; cs.pieces = S.pieces;
        Box sb; for (auto &q : S.pieces) { sb.add(q.box()); } for (V q : S.points) sb.add(q); for (V q : S.polyline) sb.add(q);
        if (sb.empty()) sb.add(V(0, 0));
        Chart ch = make_chart(cs, sb.grown(20)); const Curve &C = ch.cv;
        V P = H.at, X = C.t0, N0 = perp(X);
        if (dist(C.p0, P) > 0.05) rep.notes.push_back(fmt("the band's stroke starts %.2f mm from the hub (it should start at it)", dist(C.p0, P)));
        double p = S.band.pitch > 0 ? S.band.pitch : pitch_default; rep.pitch = p;
        // the nets: the binding's, or those that join the hub's pads to the fan's pads
        std::vector<std::string> nets = S.band.nets;
        auto pin_of = [&](const std::string &net) -> const PadIn * {
            const PadIn *b = nullptr; double bd = 1e300;
            for (auto &q : pads) if (q.net == net && (!gout || q.ref != gout->to)) { double d = dist(V(q.x, q.y), P); if (d < bd) { bd = d; b = &q; } }
            return b;
        };
        auto pad_of = [&](const std::string &net) -> const PadIn * {
            if (!gout) return nullptr;
            for (auto &q : pads) if (q.net == net && q.ref == gout->to) return &q;
            return nullptr;
        };
        // peels: band nets that leave the band for a part beside it
        std::vector<const GatherSpec *> peels; for (auto &g : f.gathers) if (g.from == S.id && g.peel && !shape(g.to)) peels.push_back(&g);
        auto peel_of = [&](const std::string &net, const PadIn *&pad) -> const GatherSpec * {
            for (auto *g : peels) {
                if (!g->nets.empty() && std::find(g->nets.begin(), g->nets.end(), net) == g->nets.end()) continue;
                for (auto &q : pads) if (q.net == net && q.ref == g->to) { pad = &q; return g; }
            }
            return nullptr;
        };
        if (nets.empty() && gout) {
            std::vector<std::pair<double, std::string>> cand;
            for (auto &q : pads) if (q.ref == gout->to && !q.net.empty() && q.net.rfind("unconnected", 0) != 0) {
                const PadIn *pin = pin_of(q.net); if (!pin || dist(V(pin->x, pin->y), P) > 15) continue;
                cand.push_back({dot(V(q.x, q.y) - C.p1, perp(C.t1)), q.net});
            }
            std::sort(cand.begin(), cand.end(), [](auto &a, auto &b) { return a.first > b.first; });
            for (auto &c : cand) nets.push_back(c.second);
            rep.notes.push_back("nets found from the hub's and the fan's pads, in the fan's order");
        }
        int n = (int)nets.size();
        if (S.band.lanes > 0 && !S.band.fit && n > S.band.lanes) { rep.notes.push_back(fmt("%d nets for %d lanes: the last left off", n, S.band.lanes)); nets.resize(S.band.lanes); n = S.band.lanes; }
        rep.lanes = n;
        if (n == 0) { reps.push_back(rep); continue; }
        // which way round: the order that crosses less at the fan (a binding's order may read from either side)
        auto lat_at_fan = [&](const std::vector<std::string> &ns) {
            std::vector<double> l; for (auto &x : ns) { const PadIn *q = pad_of(x); l.push_back(q ? dot(V(q->x, q->y) - C.p1, perp(C.t1)) : 0); } return l;
        };
        // (with peels: nets that peel count against the lanes they would cross, and those without a fan pad are
        // left out of the fan's count)
        auto order_cost = [&](const std::vector<std::string> &ns) {
            if (peels.empty() || !bopt.peel) return inversions(lat_at_fan(ns));
            std::vector<double> l; for (auto &x : ns) { const PadIn *q = pad_of(x); if (q) l.push_back(dot(V(q->x, q->y) - C.p1, perp(C.t1))); }
            int c = inversions(l), m = (int)ns.size();
            for (int r = 0; r < m; ++r) {
                const PadIn *pp = nullptr; if (!peel_of(ns[r], pp)) continue;
                V c0(pp->x, pp->y); double best = 1e300; V q0, t0;
                for (int k = 0; k <= 200; ++k) { V q, t; C.frame(C.S * k / 200.0, q, t); double d = dist(q, c0); if (d < best) { best = d; q0 = q; t0 = t; } }
                double side = dot(c0 - q0, perp(t0)) >= 0 ? 1 : -1;   // + side: the low ranks
                for (int r2 = 0; r2 < m; ++r2) { const PadIn *p2 = nullptr; if (r2 != r && !peel_of(ns[r2], p2) && (side > 0 ? r2 < r : r2 > r)) c += 1; }
            }
            return c;
        };
        if (gout) {
            std::vector<std::string> rv(nets.rbegin(), nets.rend());
            if (order_cost(rv) < order_cost(nets)) { nets = rv; rep.notes.push_back("the order was read from the stroke's other side"); }
        }
        // sides at the hub: as many on the + side (left of the stroke) as pins there
        std::vector<int> pside(n); int UP = 0;
        std::vector<double> phi(n);
        for (int r = 0; r < n; ++r) {
            const PadIn *pin = pin_of(nets[r]);
            V d = pin ? V(pin->x, pin->y) - P : V(-1, 0);
            pside[r] = dot(d, N0) >= 0 ? 1 : -1; if (pside[r] > 0) ++UP;
            phi[r] = dm::atan2(std::fabs(dot(d, N0)), -dot(d, X));   // from straight behind toward its side
        }
        double first = gin->first_ring >= 0 ? gin->first_ring : (H.inner >= 0 ? H.inner : 0.6);
        double PF = gin->ring_pitch > 0 ? gin->ring_pitch : 2 * p;
        if (bopt.choose_split) {
            // the split of the band over the hub's two sides (ranks 0..k-1 on the + side): the one that leaves the
            // fewest pins unreachable, then the fewest on the wrong side.  A pin on the wrong side reaches its ring
            // drawn back past straight behind, unless the other side has a ring of that radius (it would overlap) or
            // the pin is more than a quarter turn round
            int nplus = UP, bk = UP; double bc = 1e300;
            for (int k = 0; k <= n; ++k) {
                int wr = 0, un = 0;
                for (int r = 0; r < n; ++r) {
                    int s = r < k ? 1 : -1; if (s == pside[r]) continue;
                    ++wr;
                    int kk = s > 0 ? (k - 1) - r : r - k, other = s > 0 ? n - k : k;
                    if (kk < other || phi[r] > dm::PI / 2 - 0.05) ++un;
                }
                double c = 1000.0 * un + wr + 1e-3 * std::abs(k - nplus);
                if (c < bc) { bc = c; bk = k; }
            }
            if (bk != UP) rep.notes.push_back(fmt("%.0f of the band's nets ride the + side of the hub (%.0f pins are there): fewer pins left unreachable", bk, UP));
            UP = bk;
        }
        int wrong = 0; for (int r = 0; r < n; ++r) if ((r < UP ? 1 : -1) != pside[r]) ++wrong;
        // ring order against pin angle on each side: inner rings for the pins nearer the band's middle rank
        std::vector<double> a1, a2; for (int r = 0; r < UP; ++r) a1.push_back(phi[r]); for (int r = UP; r < n; ++r) a2.push_back(-phi[r]);
        rep.hub_order_crossings = wrong + inversions(a1) + inversions(a2);
        rep.ring_pitch = PF; rep.first_ring = first;
        double least = gin->blend >= 0 ? gin->blend : std::max(1.0, f.blend);
        double L0 = (!C.pc.empty() && !C.pc[0].arc) ? C.pc[0].length() : 0;
        if (L0 <= 0) rep.notes.push_back("the stroke does not leave the hub on a straight: the funnel needs one");
        std::vector<double> o(n), rho(n); std::vector<int> side(n);
        for (int r = 0; r < n; ++r) {
            o[r] = ((n - 1) / 2.0 - r) * p; side[r] = r < UP ? 1 : -1;
            int k = side[r] > 0 ? (UP - 1) - r : r - UP; rho[r] = first + k * PF;
        }
        double alpha[2] = {0, 0};
        for (int sd = 0; sd < 2; ++sd) {
            int sg = sd == 0 ? 1 : -1; bool any = false;
            for (double deg = 80; deg >= 5; deg -= 0.5) {
                double a = dm::radians(deg), ca = dm::cos(a), sa = dm::sin(a); bool ok = true;
                for (int r = 0; r < n && ok; ++r) {
                    if (side[r] != sg) continue; any = true;
                    double R = (rho[r] * ca - sg * o[r]) / (1 - ca);
                    if (R < least || (rho[r] + R) * sa > L0 - 0.5) ok = false;
                }
                if (ok) { alpha[sd] = a; break; }
            }
            if (any && alpha[sd] == 0) rep.notes.push_back(std::string(sd == 0 ? "+" : "-") + fmt(" side: no peel angle gives every arc radius %.1f and lands within the first straight", least));
        }
        rep.alpha_plus = dm::degrees(alpha[0]); rep.alpha_minus = dm::degrees(alpha[1]);
        // the fan's rows
        std::vector<const PadIn *> fp(n, nullptr);
        double dmin = 1e300, near_pitch = 2.54;
        if (gout) {
            for (int r = 0; r < n; ++r) { fp[r] = pad_of(nets[r]); if (fp[r]) dmin = std::min(dmin, dot(V(fp[r]->x, fp[r]->y) - C.p1, C.t1)); }
            std::vector<double> nl;
            for (auto &q : pads) if (q.ref == gout->to && dot(V(q.x, q.y) - C.p1, C.t1) < dmin + 0.5) nl.push_back(dot(V(q.x, q.y) - C.p1, perp(C.t1)));
            std::sort(nl.begin(), nl.end());
            double best = 1e300; for (size_t i = 1; i < nl.size(); ++i) if (nl[i] - nl[i - 1] > 0.3) best = std::min(best, nl[i] - nl[i - 1]);
            if (best < 1e300) near_pitch = best;
            std::vector<double> l;
            if (bopt.peel) { for (auto &x : nets) if (const PadIn *q = pad_of(x)) l.push_back(dot(V(q->x, q->y) - C.p1, perp(C.t1))); }   // (peeled nets have no fan pad)
            else l = lat_at_fan(nets);
            rep.fan_order_crossings = inversions(l);
        }
        double rmin = 1e300, rmax = 0, flen = 0;
        V T1 = C.t1, N1 = perp(T1);
        double dirl = 0;   // which way the ranks' pads run across the fan (for the far row's gaps)
        if (gout && fp.front() && fp.back()) dirl = dot(V(fp.back()->x - fp.front()->x, fp.back()->y - fp.front()->y), N1) >= 0 ? 1 : -1;
        else if (gout && bopt.peel) {   // (the first and last ranks with a fan pad: a peeled rank has none)
            int a = -1, b = -1; for (int r = 0; r < n; ++r) if (fp[r]) { if (a < 0) a = r; b = r; }
            if (a >= 0 && b > a) dirl = dot(V(fp[b]->x - fp[a]->x, fp[b]->y - fp[a]->y), N1) >= 0 ? 1 : -1;
        }
        // where each peeled net leaves the band: the nets peeling to one part leave in turn, the outermost first
        // (a band pitch and a half apart), so none crosses another
        std::map<std::string, double> peel_s;
        if (bopt.peel) for (auto *g : peels) {
            std::vector<std::pair<double, int>> mine; double s0 = 1e300;
            for (int r = 0; r < n; ++r) {
                const PadIn *pp = nullptr; if (peel_of(nets[r], pp) != g) continue;
                V c(pp->x, pp->y); double sp = 0, best = 1e300;
                for (int k = 0; k <= 400; ++k) { double sk = C.S * k / 400.0; V q, t; C.frame(sk, q, t); double d = dist(q, c); if (d < best) { best = d; sp = sk; } }
                V q, t; C.frame(sp, q, t); double lat = dot(c - q, perp(t)), h = std::fabs(lat - o[r]);
                s0 = std::min(s0, sp - h - g->approach);
                mine.push_back({-std::fabs(o[r]) * (lat * o[r] >= 0 ? 1 : -1), r});   // outermost on the pad's side first
            }
            std::stable_sort(mine.begin(), mine.end());
            for (size_t i = 0; i < mine.size(); ++i) peel_s[nets[mine[i].second]] = s0 + i * 1.5 * p;
        }
        for (int r = 0; r < n; ++r) {
            int sg = side[r]; double a = sg > 0 ? alpha[0] : alpha[1];
            if (a <= 0 || !pin_of(nets[r])) continue;
            double ca = dm::cos(a), sa = dm::sin(a), od = sg * o[r];
            double R = (rho[r] * ca - od) / (1 - ca);
            V Y = N0 * sg;
            Path path;
            // the ring: from straight behind over its side to the peel
            double a0 = dm::atan2(-X.y, -X.x);
            // (the two sides' rings of one radius start a band pitch either side of straight behind, apart)
            double b0 = std::min(0.5, p / rho[r]);
            Path ring; ring.p.push_back(Prim::arc_ang(P, rho[r], a0 - sg * b0, -sg * (dm::PI / 2 + a - b0)));
            V Q = P + (X * sa + Y * ca) * rho[r];
            ring.p.back().b = Q;
            join(path, ring);
            // the reverse arc onto the band's parallel
            V Cc = P + (X * sa + Y * ca) * (rho[r] + R), Lp = Cc - Y * R;
            Path rev; rev.p.push_back(Prim::arc_cse(Cc, Q, Lp, sg > 0)); join(path, rev);
            double s_land = (rho[r] + R) * sa;
            // the band (to its end, or to where the net peels off for a part beside it)
            const PadIn *ppad = nullptr; const GatherSpec *pg = peel_of(nets[r], ppad);
            double s_end = C.S;
            if (pg && bopt.peel) {
                s_end = std::max(s_land + 0.5, peel_s[nets[r]]);
                if (peel_s[nets[r]] < s_land + 0.5) rep.notes.push_back(nets[r] + " cannot leave the band before its part: the part is beside the funnel (move it along the tail)");
            }
            Path band = C.offset(s_land, s_end, o[r]); band.p.front().a = Lp; join(path, band);
            rmin = std::min(rmin, R); rmax = std::max(rmax, R); flen = std::max(flen, s_land);
            // the fan into its pad
            V far_dot; bool has_far = false;
            if (pg && bopt.peel) {
                // the peel: one biarc off the band toward the pad (leaving at 45 degrees or less), straight in
                V E = path.end(), c(ppad->x, ppad->y); V q, t; C.frame(s_end, q, t);
                double side = dot(c - q, perp(t)) >= 0 ? 1 : -1;
                V dir = unit(t + perp(t) * side);
                double half = 0; for (V pq : ppad->poly) half = std::max(half, std::fabs(dot(pq - c, dir)));
                if (ppad->poly.empty()) half = std::max(ppad->w, ppad->h) / 2;
                V end = ppad->tht ? c : c - dir * (half + dot_gap / 2 + 0.05);
                V A = end - dir * pg->approach;
                std::vector<Prim> bi; if (!biarc(E, t, A, dir, bi)) bi.push_back(Prim::line(E, A));
                Path pe; pe.p = bi; join(path, pe);
                Path in; in.p.push_back(Prim::line(A, end)); join(path, in);
                if (!ppad->tht) { far_dot = end; has_far = true; }
                // lanes outward of it on its side that run on past the peel are crossed
                int crossed = 0; for (int r2 = 0; r2 < n; ++r2) if (r2 != r && side * (o[r2] - o[r]) > 0) { const PadIn *pp2 = nullptr; if (!peel_of(nets[r2], pp2)) ++crossed; }
                if (crossed) rep.notes.push_back(nets[r] + fmt(" peels across %.0f band lanes outward of it (put it at the band's edge on that side)", crossed));
                rep.peeled += 1;
            } else if (gout && fp[r] && !fp[r]->tht) {
                // surface pads: the lane ends on the inner layer at the pad's own via, just outside its row (the near
                // row before it; the far row past it, the lane running under the near row, which is not on that layer)
                V E = path.end(), c(fp[r]->x, fp[r]->y);
                double half = 0; for (V q : fp[r]->poly) half = std::max(half, std::fabs(dot(q - c, T1)));
                if (fp[r]->poly.empty()) half = std::max(fp[r]->w, fp[r]->h) / 2;
                double dep = dot(c - C.p1, T1); bool far = dep > dmin + 0.5;
                double off = half + dot_gap / 2 + 0.05;
                double lat = dot(c - C.p1, N1), gl = lat;
                // a far pad behind a near band pad: its lane passes the near pad's via through the gap beside it (on
                // the side away from that pad's rank, as the through-hole fan does), and turns in past the near row
                int behind = -1;
                if (far) for (int r2 = 0; r2 < n; ++r2) if (r2 != r && fp[r2] && std::fabs(dot(V(fp[r2]->x, fp[r2]->y) - c, N1)) < 0.3 && dot(V(fp[r2]->x, fp[r2]->y) - C.p1, T1) < dmin + 0.5) behind = r2;
                if (behind >= 0 && bopt.far_gap) gl = lat + (behind < r ? dirl : -dirl) * near_pitch / 2;
                V A = C.p1 + T1 * (dmin - off - gout->approach) + N1 * gl;
                V end = far ? c + T1 * off : c - T1 * off;
                if (dot(A - E, T1) < 0.5) rep.notes.push_back("the fan to " + nets[r] + " has no room: the stroke ends too near its pad");
                std::vector<Prim> bi;
                if (std::fabs(dot(A - E, N1)) < 1e-6) bi.push_back(Prim::line(E, A));
                else if (!biarc(E, T1, A, T1, bi)) bi.push_back(Prim::line(E, A));
                Path fan; fan.p = bi; join(path, fan);
                if (gl == lat) { Path in; in.p.push_back(Prim::line(A, end)); join(path, in); }
                else {
                    double rr; V G1 = C.p1 + T1 * (dmin + 0.5 * (dep - dmin)) + N1 * gl, G2 = C.p1 + T1 * (dmin + 0.5 * (dep - dmin)) + N1 * lat;
                    Path in = fillet({A, G1, G2, end}, 0.5, 0, rr); join(path, in);
                }
                far_dot = end; has_far = true; if (far) rep.fan_far += 1;
            } else if (gout && fp[r]) {
                V E = path.end(), c(fp[r]->x, fp[r]->y);
                double dep = dot(c - C.p1, T1); bool far = dep > dmin + 0.5;
                double lat = dot(c - C.p1, N1);
                V A, G;
                if (!far) { A = c - T1 * gout->approach; }
                else {
                    // the gap between the near pads beside it: on the far side from the near pad in line with it
                    // (by rank), so the far lanes interleave with the near ones without crossing
                    double sgap = dirl;
                    for (int r2 = 0; r2 < n; ++r2) if (r2 != r && fp[r2] && std::fabs(dot(V(fp[r2]->x, fp[r2]->y) - c, N1)) < 0.3 && dot(V(fp[r2]->x, fp[r2]->y) - C.p1, T1) < dmin + 0.5) sgap = r2 < r ? dirl : -dirl;
                    double gl = lat + sgap * near_pitch / 2;
                    G = C.p1 + T1 * dmin + N1 * gl; A = G - T1 * gout->approach;
                }
                if (dot(A - E, T1) < 0.5) { rep.notes.push_back("the fan to " + nets[r] + " has no room: the stroke ends too near its pad"); }
                std::vector<Prim> bi;
                if (std::fabs(dot(A - E, N1)) < 1e-6) bi.push_back(Prim::line(E, A));
                else if (!biarc(E, T1, A, T1, bi)) bi.push_back(Prim::line(E, A));
                Path fan; fan.p = bi; join(path, fan);
                if (!far) { Path in; in.p.push_back(Prim::line(A, c)); join(path, in); }
                else {
                    double rr; V Gf = C.p1 + T1 * dep + N1 * dot(G - C.p1, N1);
                    Path el = fillet({A, Gf, c}, 1.0, 0, rr); join(path, el); rep.fan_far += 1;
                }
            }
            PinnedLane pl; pl.net = nets[r]; pl.path = path; pl.rank = r; pl.side = sg; pl.ring = rho[r]; pl.R = R;
            if (has_far) { const PadIn *fpad = (pg && bopt.peel) ? ppad : fp[r]; pl.far_dot = far_dot; pl.has_far = true; pl.far_ref = fpad->ref; pl.far_num = fpad->num; }
            out.push_back(pl);
        }
        // the ring of dots: each gathered pin's via on one circle round the hub, spread evenly in pin order, a little
        // inside the first ring, so every spoke out to its ring is the hub's own normal and none crosses another
        {
            size_t k0 = out.size() - std::min(out.size(), (size_t)n);
            std::vector<std::pair<double, size_t>> ang; double rpin = 0;
            std::map<std::string, int> refs;
            for (size_t i = k0; i < out.size(); ++i) {
                const PadIn *pin = pin_of(out[i].net); if (!pin) continue;
                V d = V(pin->x, pin->y) - P; rpin = std::max(rpin, norm(d));
                out[i].pin_ref = pin->ref; out[i].pin_num = pin->num;
                ang.push_back({dm::atan2(d.y, d.x), i});
                refs[pin->ref] += 1;
            }
            // the hub part's other pins share the ring (in pin order with the gathered ones): a pin's own fan would
            // otherwise put its via where a gathered neighbour's dot belongs
            size_t o0 = others.size();
            if (bopt.all_pins && !refs.empty()) {
                std::string href; int bc = 0; for (auto &[r, c] : refs) if (c > bc) { bc = c; href = r; }
                std::set<std::string> bandn(nets.begin(), nets.end());
                std::vector<std::pair<double, const PadIn *>> cand;
                for (auto &q : pads) {
                    if (q.ref != href || q.net.empty() || q.net.rfind("unconnected", 0) == 0 || bandn.count(q.net)) continue;
                    if (std::find(bopt.skip_nets.begin(), bopt.skip_nets.end(), q.net) != bopt.skip_nets.end()) continue;
                    V d = V(q.x, q.y) - P; double dn = norm(d);
                    if (dn < 0.3 || dn > first) continue;   // a centre pad, or a pin outside the first ring
                    cand.push_back({dm::atan2(d.y, d.x), &q});
                }
                // a pin takes a place when a gathered pin is its neighbour round the hub (the pins between and beside
                // the gathered ones: those whose own fans would land among the gathered pins' dots)
                std::vector<std::pair<double, int>> all;   // angle, -1 gathered / index into cand
                for (auto &a : ang) all.push_back({a.first, -1});
                for (size_t i = 0; i < cand.size(); ++i) all.push_back({cand[i].first, (int)i});
                std::stable_sort(all.begin(), all.end());
                size_t na = all.size();
                for (size_t i = 0; i < na; ++i) {
                    if (all[i].second < 0) continue;
                    if (all[(i + 1) % na].second >= 0 && all[(i + na - 1) % na].second >= 0) continue;
                    const PadIn &q = *cand[all[i].second].second;
                    rpin = std::max(rpin, norm(V(q.x, q.y) - P));
                    HubDot h; h.ref = q.ref; h.num = q.num; h.net = q.net; h.hub = P; others.push_back(h);
                    ang.push_back({all[i].first, (size_t)1 << 30 | (others.size() - 1)});
                }
            }
            double RD = std::max(first - PF / 2 - 0.2, rpin + dot_gap * 0.6);
            if (RD > first - dot_gap * 0.6) rep.notes.push_back(fmt("the ring of dots (%.2f) crowds the first ring (%.2f)", RD, first));
            std::sort(ang.begin(), ang.end());
            // the widest gap between neighbouring pins is where the circle opens
            size_t m = ang.size(), cut = 0; double wg = -1;
            for (size_t i = 0; i < m; ++i) { double g = dm::pymod(ang[(i + 1) % m].first - ang[i].first, dm::TWO_PI); if (g > wg) { wg = g; cut = (i + 1) % m; } }
            std::vector<double> arc; double a0 = m ? ang[cut].first : 0;
            for (size_t i = 0; i < m; ++i) arc.push_back(dm::pymod(ang[(cut + i) % m].first - a0, dm::TWO_PI) * RD);
            std::vector<double> sp = isotonic_spread(arc, dot_gap);
            for (size_t i = 0; i < m; ++i) {
                size_t li = ang[(cut + i) % m].second; V q = P + polar(a0 + sp[i] / RD) * RD;
                if (li >> 30) { others[li & (((size_t)1 << 30) - 1)].dot = q; continue; }
                out[li].dot = q; out[li].has_dot = true; out[li].hub = P;
            }
            (void)o0;
            // a ring begins where its pin's spoke meets it: when the pin's dot lies behind the ring's start (a pin
            // at or past straight behind, the two sides' rings starting a band pitch apart there), the ring is drawn
            // back to the dot's angle on the same circle (G1: one arc), so the spoke straight out still lands on it
            if (bopt.extend_rings) for (size_t i = k0; i < out.size(); ++i) {
                PinnedLane &pl = out[i]; if (!pl.has_dot || pl.path.p.empty() || !pl.path.p[0].arc) continue;
                const Prim &r0 = pl.path.p[0]; int sg = pl.side;
                double phi = dm::atan2(pl.dot.y - P.y, pl.dot.x - P.x);
                double t = dm::pymod(sg * (phi - r0.a0) + dm::PI, dm::TWO_PI) - dm::PI;              // the angle from the start back to the dot
                if (t <= 1e-9 || t > dm::PI / 2) continue;
                Prim ext = Prim::arc_ang(P, r0.r, r0.a0 + sg * t, -sg * t);
                ext.b = r0.a;
                pl.path.p.insert(pl.path.p.begin(), ext);
                rep.notes.push_back(fmt("ring of rank %.0f drawn back %.1f degrees to its pin's dot", pl.rank, dm::degrees(t)));
            }
        }
        if (bopt.choose_split) crossings_and_swaps(rep, out, out.size() - std::min(out.size(), (size_t)n), nets, fp, P, X, N0, alpha, n, UP, first, PF, p, bopt);
        rep.r_min = rmin < 1e300 ? rmin : 0; rep.r_max = rmax; rep.funnel_len = flen;
        reps.push_back(rep);
    }
    return out;
}

}  // namespace fp
