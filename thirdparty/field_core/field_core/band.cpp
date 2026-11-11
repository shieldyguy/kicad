// band.cpp: bands and their gathers as pinned lanes (band.h).  The funnel is the keys-radial study's
// (braid-experiments/keys-radial/tools/funnel.py): ring radius rho, peel angle a past the side, one reverse arc of
// radius R = (rho cos a - od) / (1 - cos a) landing on the band's parallel at offset od (measured toward the ring's
// own side), at arclength (rho + R) sin a from the hub along the stroke's first straight.
#include "band.h"
#include <algorithm>
#include <cstdio>
#include <map>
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

std::vector<PinnedLane> build_bands(const FieldSpec &f, const std::vector<PadIn> &pads, double pitch_default, double dot_gap, std::vector<BandReport> &reps) {
    std::vector<PinnedLane> out;
    Box big;   // (the stroke's own box: its chart's candidate grid covers only that)
    auto shape = [&](const std::string &id) -> const ShapeSpec * { for (auto &s : f.shapes) if (s.id == id) return &s; return nullptr; };
    for (auto &S : f.shapes) {
        if (S.type != "stroke" || !S.band.on) continue;
        BandReport rep; rep.band = S.id;
        const GatherSpec *gin = nullptr, *gout = nullptr;
        for (auto &g : f.gathers) {
            if (g.to == S.id) { const ShapeSpec *h = shape(g.from); if (h && h->type == "hub") gin = &g; }
            if (g.from == S.id && !shape(g.to)) gout = &g;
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
        if (gout) {
            std::vector<std::string> rv(nets.rbegin(), nets.rend());
            if (inversions(lat_at_fan(rv)) < inversions(lat_at_fan(nets))) { nets = rv; rep.notes.push_back("the order was read from the stroke's other side"); }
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
        int wrong = 0; for (int r = 0; r < n; ++r) if ((r < UP ? 1 : -1) != pside[r]) ++wrong;
        // ring order against pin angle on each side: inner rings for the pins nearer the band's middle rank
        std::vector<double> a1, a2; for (int r = 0; r < UP; ++r) a1.push_back(phi[r]); for (int r = UP; r < n; ++r) a2.push_back(-phi[r]);
        rep.hub_order_crossings = wrong + inversions(a1) + inversions(a2);
        double first = gin->first_ring >= 0 ? gin->first_ring : (H.inner >= 0 ? H.inner : 0.6);
        double PF = gin->ring_pitch > 0 ? gin->ring_pitch : 2 * p;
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
            std::vector<double> l = lat_at_fan(nets); rep.fan_order_crossings = inversions(l);
        }
        double rmin = 1e300, rmax = 0, flen = 0;
        V T1 = C.t1, N1 = perp(T1);
        double dirl = 0;   // which way the ranks' pads run across the fan (for the far row's gaps)
        if (gout && fp.front() && fp.back()) dirl = dot(V(fp.back()->x - fp.front()->x, fp.back()->y - fp.front()->y), N1) >= 0 ? 1 : -1;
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
            // the band
            Path band = C.offset(s_land, C.S, o[r]); band.p.front().a = Lp; join(path, band);
            rmin = std::min(rmin, R); rmax = std::max(rmax, R); flen = std::max(flen, s_land);
            // the fan into its pad
            V far_dot; bool has_far = false;
            if (gout && fp[r] && !fp[r]->tht) {
                // surface pads: the lane ends on the inner layer at the pad's own via, just outside its row (the near
                // row before it; the far row past it, the lane running under the near row, which is not on that layer)
                V E = path.end(), c(fp[r]->x, fp[r]->y);
                double half = 0; for (V q : fp[r]->poly) half = std::max(half, std::fabs(dot(q - c, T1)));
                if (fp[r]->poly.empty()) half = std::max(fp[r]->w, fp[r]->h) / 2;
                double dep = dot(c - C.p1, T1); bool far = dep > dmin + 0.5;
                double off = half + dot_gap / 2 + 0.05;
                V A = C.p1 + T1 * (dmin - off - gout->approach) + N1 * dot(c - C.p1, N1);
                V end = far ? c + T1 * off : c - T1 * off;
                if (dot(A - E, T1) < 0.5) rep.notes.push_back("the fan to " + nets[r] + " has no room: the stroke ends too near its pad");
                std::vector<Prim> bi;
                if (std::fabs(dot(A - E, N1)) < 1e-6) bi.push_back(Prim::line(E, A));
                else if (!biarc(E, T1, A, T1, bi)) bi.push_back(Prim::line(E, A));
                Path fan; fan.p = bi; join(path, fan);
                Path in; in.p.push_back(Prim::line(A, end)); join(path, in);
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
            if (has_far) { pl.far_dot = far_dot; pl.has_far = true; pl.far_ref = fp[r]->ref; pl.far_num = fp[r]->num; }
            out.push_back(pl);
        }
        // the ring of dots: each gathered pin's via on one circle round the hub, spread evenly in pin order, a little
        // inside the first ring, so every spoke out to its ring is the hub's own normal and none crosses another
        {
            size_t k0 = out.size() - std::min(out.size(), (size_t)n);
            std::vector<std::pair<double, size_t>> ang; double rpin = 0;
            for (size_t i = k0; i < out.size(); ++i) {
                const PadIn *pin = pin_of(out[i].net); if (!pin) continue;
                V d = V(pin->x, pin->y) - P; rpin = std::max(rpin, norm(d));
                out[i].pin_ref = pin->ref; out[i].pin_num = pin->num;
                ang.push_back({dm::atan2(d.y, d.x), i});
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
            for (size_t i = 0; i < m; ++i) { size_t li = ang[(cut + i) % m].second; out[li].dot = P + polar(a0 + sp[i] / RD) * RD; out[li].has_dot = true; out[li].hub = P; }
        }
        rep.r_min = rmin < 1e300 ? rmin : 0; rep.r_max = rmax; rep.funnel_len = flen;
        reps.push_back(rep);
    }
    return out;
}

}  // namespace fp
