// chart.h: the field's coordinate chart.  The person draws a shape; v is the distance from it, u runs along it.
// Lanes (v constant) and hops (u constant) come out as exact lines and arcs.
//
//   straight  a line through the origin at an angle: u along it, v across (signed)
//   hub       a point: u = angle * R0 (periodic), v = radius; lanes are circles, hops are spokes
//   stroke    a drawn curve (line and arc pieces, G1): u = arclength, v = signed offset; lanes are its offsets,
//             hops its normals; straight past both ends.  Given as pieces, as a polyline (corners filleted),
//             or as control points of a Catmull-Rom spline (fitted with biarcs)
//   keyhole   a hub with a tail: behind the hub u = R0 * angle, along the tail u = +-(R0 pi/2 + arclength)
//             (the sign the side) and v the unsigned distance; a lane is a ring behind the hub that opens
//             into the tail's two parallels
#pragma once
#include <string>
#include <vector>
#include "geom.h"
#include "json.h"

namespace fp {

struct Curve {   // a G1 chain of lines and arcs, parametrized by arclength s, straight past both ends
    std::vector<Prim> pc;
    std::vector<double> s0;   // arclength at each piece's start
    double S = 0;
    V p0, t0, p1, t1;          // ends and their tangents
    void build() {
        s0.clear(); double s = 0;
        for (auto &q : pc) { s0.push_back(s); s += q.length(); }
        S = s; p0 = pc.front().a; t0 = pc.front().tangent(0); p1 = pc.back().b; t1 = pc.back().tangent(1);
    }
    int piece(double s) const {   // the piece holding s (clamped)
        int lo = 0, hi = (int)pc.size() - 1;
        while (lo < hi) { int m = (lo + hi + 1) / 2; if (s0[m] <= s) lo = m; else hi = m - 1; }
        return lo;
    }
    void frame(double s, V &p, V &t) const {
        if (s <= 0) { p = p0 + t0 * s; t = t0; return; }
        if (s >= S) { p = p1 + t1 * (s - S); t = t1; return; }
        int i = piece(s); const Prim &q = pc[i]; double L = q.length(); double f = L > 0 ? (s - s0[i]) / L : 0;
        p = q.at(f); t = q.tangent(f);
    }
    V inv(double s, double o) const { V p, t; frame(s, p, t); return p + perp(t) * o; }
    // nearest point: (s, signed offset); the ends' rays count as pieces
    void fwd(V q, double &s_out, double &o_out, const std::vector<int> *cand = nullptr) const;
    // the offset curve at o between s_a and s_b (either order), exact
    Path offset(double sa, double sb, double o) const;
};

struct Chart {
    enum Kind { STRAIGHT, HUB, STROKE, KEYHOLE } kind = STRAIGHT;
    std::string name;
    double periodic = 0;       // u period (hub), 0 if none
    double vmin = -1e300;      // lanes below this are not used (keyhole)
    bool has_vmin = false;
    double cap = 0;            // keyhole: u where the tail starts
    // straight
    double c = 1, s = 0; V origin;
    // hub / keyhole
    V hub; double R0 = 10;
    V T0, N0;
    // stroke / keyhole
    Curve cv;
    // fwd acceleration (stroke, keyhole): per cell the pieces that can be nearest
    mutable std::vector<std::vector<int>> cells; mutable std::vector<char> cell_done;
    Box gb; double gcell = 1.0; int gnx = 0, gny = 0;

    // placement of the pattern on the board: board = T + scale * R(rot) * pattern; u and v are in board mm
    V T; double rot_c = 1, rot_s = 0, scale = 1;

    // the evaluation interface (board coordinates); every primitive answers these
    void fwd(V q, double &u, double &v) const {
        double k = 1.0 / scale; V d = q - T; V p(( d.x * rot_c + d.y * rot_s) * k, (-d.x * rot_s + d.y * rot_c) * k);
        pfwd(p, u, v); u *= scale; v *= scale;
    }
    V inv(double u, double v) const { return to_board(pinv(u / scale, v / scale)); }
    Path lane(double u0, double u1, double v) const {   // u-line at v (curved)
        Path P = plane_(u0 / scale, u1 / scale, v / scale);
        for (auto &q : P.p) q = to_board(q);
        return P;
    }
    Path hop(double u, double v0, double v1) const {   // v-line at u (straight in every chart here)
        return Path::seg(inv(u, v0), inv(u, v1));
    }
    V to_board(V p) const { return T + V(p.x * rot_c - p.y * rot_s, p.x * rot_s + p.y * rot_c) * scale; }
    Prim to_board(const Prim &q) const {
        Prim o = q; o.a = to_board(q.a); o.b = to_board(q.b);
        if (q.arc) { o.c = to_board(q.c); o.r = q.r * scale; o.a0 = q.a0 + dm::atan2(rot_s, rot_c); o.us = V(q.us.x * rot_c - q.us.y * rot_s, q.us.x * rot_s + q.us.y * rot_c); o.ue = V(q.ue.x * rot_c - q.ue.y * rot_s, q.ue.x * rot_s + q.ue.y * rot_c); }
        return o;
    }
    void set_placement(V t, double rot_deg, double sc);   // cheap: the pattern is kept, only the map changes
    // in the pattern's own coordinates
    void pfwd(V q, double &u, double &v) const;
    V pinv(double u, double v) const;
    Path plane_(double u0, double u1, double v) const;
    void set_grid(const Box &pattern_box) const;
    const std::vector<int> *cands(V q) const;
    Box board_box;   // the board's box (the fwd grid covers it in pattern coordinates)
};

// the drawn pattern as an authoring tool describes it (one primitive) and its placement on the board
struct ChartSpec {
    std::string type = "straight";   // straight | hub | stroke | keyhole
    double angle = 0; V origin;       // straight
    V at; double R0 = -1;             // hub (R0 default 10), keyhole (R0 default 8)
    std::vector<V> points; double tol = 1e-3;          // stroke/keyhole: Catmull-Rom control points
    std::vector<V> polyline; double radius = 2.0;      // or a polyline, corners filleted
    std::vector<Prim> pieces;                          // or line/arc pieces (G1)
    double vmin = 0.3;                                 // keyhole
    V place_at; double place_rotate = 0, place_scale = 1;   // placement
};
// build the chart; the board box sets the fwd grid
Chart make_chart(const ChartSpec &spec, const Box &board);
// from the scene's JSON chart object
ChartSpec chart_spec_from_json(const js::Value &j);
// Catmull-Rom through ctrl (Python's construction), fitted with biarcs to tol
Curve catmull_biarcs(const std::vector<V> &ctrl, double tol);
Curve polyline_fillet(const std::vector<V> &pts, double radius);
// the nearest point of piece i of a curve (-1 and n: the rays past its ends): distance and arclength
void near_piece(const Curve &C, int i, V q, double &d, double &s);
// two arcs, G1, from (P0, T0) to (P1, T1) (the equal-tangent biarc); false if there is none
bool biarc(V P0, V T0, V P1, V T1, std::vector<Prim> &out);

}  // namespace fp
