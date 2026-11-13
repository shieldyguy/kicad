// grid.h: what the planner asks of a field, and the two things that answer it.
//
// The planner never needs one global (u, v).  It needs, at any point, a level v (which lane it is on) and a hop
// coordinate u (which hop it is on: constant along a hop); the point where hop u meets lane v; where on lane v
// that point is (a lane coordinate, "col"); and the lane between two lane coordinates as exact lines and arcs.
//
//   ChartGrid   one drawn primitive (chart.h): u and v are the chart's own; col = u.  Reproduces the plans the
//               planner made when it talked to the chart directly, bit for bit.
//   FieldGrid   several shapes (hubs and strokes) and a blend: the level is the (smooth) minimum of the shapes'
//               distances; lanes are its level curves, built per level as chains of exact lines and arcs (exact
//               offsets where one shape rules, one fillet arc of the least radius at each fold or corner seam,
//               traced curves fitted with biarcs inside blend zones); hops are each shape's own normals, from
//               the shape out to the seam.  col = component * 1e5 + arclength along that component.
//               Strength: each shape's distance is scaled by r = (the strongest shape's strength) / (its own), so a
//               weaker shape owns less (its region against a stronger hub is a disk, a well) and its level climbs r
//               times faster: the strongest shapes' lanes keep the pitch, a well's lanes are 1/r of it apart in level
//               (the planner's clearance checks keep its copper at the pitch).  At equal strengths nothing changes.
#pragma once
#include <algorithm>
#include <cmath>
#include <memory>
#include <tuple>
#include <string>
#include <unordered_map>
#include <vector>
#include "chart.h"

namespace fp {

class Grid {
public:
    virtual ~Grid() {}
    // level v and hop coordinate u of a point
    virtual void fwd(V q, double &u, double &v) const = 0;
    // the point where hop u meets lane v; false where the hop ends before (a seam, a fold, a cut, an inner zone)
    virtual bool inv(double u, double v, V &p) const = 0;
    // lane coordinate of that point on lane v (NaN if there is none)
    virtual double col(double u, double v) const = 0;
    // the lane at v between two lane coordinates, exact; false if they are not on one piece of lane
    virtual bool lane(double c0, double c1, double v, Path &out) const = 0;
    // the same, round the shorter way where the lane is closed
    virtual bool lane_short(double c0, double c1, double v, Path &out) const { return lane(c0, c1, v, out); }
    // along lane v from hop u to hop u2 (a dogleg's jog)
    virtual bool jog(double u, double u2, double v, Path &out) const = 0;
    // lane coordinates on closed lanes made contiguous (cut at the widest gap), for one level
    virtual void unwrap(std::vector<double> &cols, double v) const {}
    // the lowest level a lane may have (below it lanes are not used)
    virtual double lane_min() const { return -1e300; }
    // straight hops' start replaced by the access point (true for a field: the access may sit in a fillet zone)
    virtual bool hop_from_access() const { return false; }
    // how fast the level climbs at q (a weak shape's well: faster; 1 elsewhere)
    virtual double rate_at(V) const { return 1.0; }
    double periodic = 0;            // u period (a hub chart)
    const Chart *chart = nullptr;   // single-primitive grids: the chart
};

class ChartGrid : public Grid {
public:
    explicit ChartGrid(const Chart *c) { chart = c; periodic = c->periodic; }
    void fwd(V q, double &u, double &v) const override { chart->fwd(q, u, v); }
    bool inv(double u, double v, V &p) const override { p = chart->inv(u, v); return true; }
    double col(double u, double) const override { return u; }
    bool lane(double c0, double c1, double v, Path &out) const override { out = chart->lane(c0, c1, v); return true; }
    bool jog(double u, double u2, double v, Path &out) const override { out = chart->lane(u, u2, v); return true; }
};

// ---- a field of several shapes

struct BandSpec {              // N lanes at a tight pitch centred on a stroke, one net each, + side first
    bool on = false; int lanes = 0; bool fit = false;   // fit: as many lanes as nets
    double pitch = 0;          // 0: the rules' track + clearance
    std::vector<std::string> nets;   // in order across the band (from the binding); empty: found from the gathers
};
struct GatherSpec {            // lanes from one family into another, in order
    std::string id, from, to;  // a hub's id -> a banded stroke's id (rings into the band); a banded stroke -> a ref (the fan)
    double blend = -1;         // the peel's least radius (-1: the field's blend, at least 1 mm)
    double ring_pitch = 0;     // rings round the hub (0: twice the band pitch)
    double first_ring = -1;    // the innermost ring (-1: the hub's inner zone)
    double approach = 1.0;     // the straight into a pad
    bool peel = false;         // a band -> a part beside it: the band's nets that end there leave it on the way (a peel)
    std::vector<std::string> nets;   // a peel's nets (empty: the band's nets with a pad on that part)
};

struct ShapeSpec {
    std::string id, type = "hub";    // hub | stroke
    V at; double R0 = 10;            // hub (R0 scales angle to u)
    std::vector<V> points; double tol = 1e-3;          // stroke: Catmull-Rom control points (fitted with biarcs)
    std::vector<V> polyline; double radius = 2.0;      // or a polyline, corners filleted
    std::vector<Prim> pieces;                          // or line/arc pieces (G1)
    bool round0 = false, round1 = false;               // ends: open (lanes run on straight) or round (they wrap)
    double inner = -1;               // lanes nearer the shape than this are not used (default hub 0.6, stroke 0.3)
    double strength = 1;             // influence: a point belongs to the shape with the least distance / strength
    BandSpec band;                   // a stroke may carry a band (its corridor is then its inner zone)
};

struct FieldSpec {
    std::vector<ShapeSpec> shapes;
    double blend = 0;                // smooth-minimum width, mm (0: crisp seams)
    double least_radius = 0.5;       // each fold or corner seam becomes one arc of this radius
    std::vector<GatherSpec> gathers;
    bool empty() const { return shapes.empty(); }
};

FieldSpec field_spec_from_json(const js::Value &j);

struct Problem { std::string kind; V at; double level = 0; int count = 0; std::string what; };

// one lane: chains of exact lines and arcs
struct LaneSet {
    struct Comp { std::vector<Prim> p; std::vector<double> s0; std::vector<int> own; double L = 0; bool closed = false; };
    double v = 0;
    std::vector<Comp> comps;
    // index: the cells each piece passes through (sorted by cell key): key, comp, prim
    double cell = 1.0;
    std::vector<std::tuple<long long, int, int>> idx;
    long long key(V p) const { return ((long long)std::floor(p.y / cell) + (1LL << 20)) * (1LL << 21) + ((long long)std::floor(p.x / cell) + (1LL << 20)); }
    template <class Fn> void near_cell(V p, Fn fn) const {
        auto lo = std::lower_bound(idx.begin(), idx.end(), std::make_tuple(key(p), -1, -1));
        for (auto it = lo; it != idx.end() && std::get<0>(*it) == key(p); ++it) fn(std::get<1>(*it), std::get<2>(*it));
    }
    int fillets = 0, traced = 0, cuts = 0;
    std::vector<V> cut_at;   // where this lane was cut (a saddle, or a traced curve that met one)
    void index();
    bool locate(V p, double tol, int &comp, double &s) const;
};

class FieldGrid : public Grid {
public:
    FieldGrid(const FieldSpec &spec, const Box &board, double pitch);
    ~FieldGrid();
    void fwd(V q, double &u, double &v) const override;
    bool inv(double u, double v, V &p) const override;
    double col(double u, double v) const override;
    bool lane(double c0, double c1, double v, Path &out) const override;
    bool lane_short(double c0, double c1, double v, Path &out) const override;
    bool jog(double u, double u2, double v, Path &out) const override;
    void unwrap(std::vector<double> &cols, double v) const override;
    double lane_min() const override { return vlow; }
    bool hop_from_access() const override { return true; }
    double rate_at(V q) const override;

    // the contract beyond what the planner uses
    const LaneSet &lanes(double v) const;            // the lane at v (built once, kept)
    double level(V q) const;                         // the (blended) level
    int owner(V q) const;                            // the nearest shape
    bool hop_ray(double u, V &foot, V &dir, int &shape) const;   // hop u: from foot along dir (straight)
    double hop_end(double u) const;                  // where hop u ends (a seam or a fold), as a distance from the foot
    std::vector<Problem> problems(const std::vector<V> &pads) const;
    struct Saddle { int a, b; V at; double level; };
    const std::vector<Saddle> &saddles() const { return sad; }
    int nshapes() const { return (int)sh.size(); }
    double blend() const { return K; }
    double rate(int k) const;                        // how fast the level climbs in shape k's region (strongest / its strength)
    size_t lanes_built() const { return cache.size(); }
    double build_secs() const { return build_t; }
    void shape_range(int k, double &u0, double &u1) const;
    struct Impl;
private:
    struct FShape;
    std::vector<std::unique_ptr<FShape>> sh;
    double K = 0, F = 0.5, pitch = 0.34, vlow = 0.3;
    Box box;
    std::vector<Saddle> sad;
    mutable std::unordered_map<double, std::unique_ptr<LaneSet>> cache;
    mutable double build_t = 0; mutable size_t cache_bytes = 0;
    struct HitKey { double v, u; bool operator==(const HitKey &o) const { return v == o.v && u == o.u; } };
    struct HitHash { size_t operator()(const HitKey &k) const { return std::hash<double>()(k.v) * 1000003u ^ std::hash<double>()(k.u); } };
    struct Hit { V p; double col = 0; bool ok = false, has_col = false; };
    mutable std::unordered_map<HitKey, Hit, HitHash> hits;   // (level, hop) -> where they meet (the slow way)
    struct EdgeS { V x, dir; double phi; bool blend, first; };
    mutable std::vector<EdgeS> edge_s;                       // the box's edge, sampled: level, in a blend zone
    struct Reach { double a = 0, b = 0; };
    mutable std::unordered_map<double, Reach> reach;        // hop -> how far it runs clear of folds (a) and seams (b)
    std::unique_ptr<Impl> m;
    LaneSet *build(double v) const;
    int shape_of_u(double u, double &ul) const;
    bool resolve(double &u, double &v) const;
    void dists(V q, double *d, int *pc = nullptr) const;
};

}  // namespace fp
