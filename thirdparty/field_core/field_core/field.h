// field.h: the field planner's C++ API.  A Scene in, a Plan out; no global state, no file I/O.  JSON lives at
// the edges (scene_json.cpp, plan_json.cpp) and is documented in field/SCENE.md.
#pragma once
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "chart.h"
#include "band.h"
#include "grid.h"
#include "geom.h"

namespace fp {

enum Layer { F = 0, LANE = 1, HOP = 2, NLAYERS = 3 };

struct Rules {
    double track = 0.2, clearance = 0.14, via = 0.45, drill = 0.2, edge = 0.5, hole_clearance = 0.15;
};

struct NetIn {
    std::string name;
    enum Class { SIGNAL, RAIL, GROUND } cls = SIGNAL;
    double width = 0;   // rails: their width (0: the rule's track)
};

struct PadIn {
    std::string ref, num, net;   // net "" for none
    double x = 0, y = 0, fx = 0, fy = 0, w = 0, h = 0;   // centre, footprint centre, size
    bool tht = false;
    enum Kind { CIRCLE, OVAL, POLY } kind = POLY;
    V a, b; double r = 0;         // circle: a, r;  oval: a-b, r;  poly: corner radius r (0: sharp)
    std::vector<V> poly;          // poly: corners (a rotated rectangle for rect pads)
};

struct Keepout { int layers = 7; std::vector<V> poly; };   // layers: bit per Layer
struct CopperIn { int layers = 1; std::string net; Path path; double width = 0; bool via = false; V at; double size = 0; };

struct Options {
    double front_join = 3.0;
    bool dogleg = true, either = true, front_hops = true, fan = true, tree = true;
    double radius = 0.5, fan_radius = 0.3, fan_slope = 0.6;
    int rounds = 2;
    double tail_bias = 0.0; std::string tail_ref;
    double via_cost = 2.0;
};

struct Scene {
    std::vector<Prim> outline;            // Edge.Cuts: lines and arcs
    std::string layer_names[4] = {"F.Cu", "In2.Cu", "B.Cu", "In1.Cu"};   // front, lane, hop, ground
    Rules rules;
    std::vector<NetIn> nets;              // planning order: signals, then rails, then ground
    std::vector<PadIn> pads;
    std::vector<V> hole_at; std::vector<double> hole_d;
    std::vector<Keepout> keepouts;
    std::vector<CopperIn> copper;
    ChartSpec chart;
    FieldSpec field;                      // several shapes and a blend; when it has shapes it is used, not the chart
    std::vector<std::string> marked;
    Options opt;
};

struct Track { int layer = F; Path path; double width = 0; };
struct Via { V at; std::string kind; };   // dot | corner | power
struct NetPlan {
    std::string name, cls;
    std::vector<Track> tracks;
    std::vector<Via> vias;
    int terminals = 0, joined = 0, attached = 0, spines = 0, branches = 0, doglegs = 0;
    bool marked = false, marked_ok = false;
};
struct LeftOut { std::string net, ref, pad, reason; int missing = 0; };
struct FanGroup { std::string ref; std::vector<std::string> pins, nets; double sg = 0, s = 0, slide = 0; int fits = 0, depths = 0; };

struct Plan {
    std::vector<NetPlan> nets;
    std::vector<LeftOut> left_out;
    std::vector<FanGroup> fans;
    int done = 0, joined = 0, rounds = 0, signal_conn_of = 0;
    std::string retried, chart_name;
    int lanes_busiest_cut = 0, lanes_room_there = 0, hops_busiest_cut = 0, hops_room_there = 0;
    std::vector<std::pair<std::string, double>> timing;   // seconds per phase
    std::vector<Problem> problems;          // a field's: saddles, fold arcs, pads in an inner zone
    std::vector<BandReport> bands;            // a field's bands and gathers: peel angles, radii, order crossings
    int lanes_built = 0; double lane_build_s = 0;   // a field's lanes built while planning, and the time
    uint64_t digest = 0;
};

// The planner.  Keeping a Planner between calls keeps what does not depend on the chart (the board, the
// obstacle index, front joins, fans, marked nets): set_chart / set_placement and plan again.
class Planner {
public:
    explicit Planner(const Scene &scene);
    ~Planner();
    void set_chart(const ChartSpec &spec);
    void set_placement(V at, double rotate_deg, double scale);   // the chart's, or the whole field's
    void set_field(const FieldSpec &field);                       // several shapes and a blend (replaces the chart)
    const Grid *grid() const;                                     // what the planner plans on
    Plan plan();
    struct Impl;
private:
    std::unique_ptr<Impl> m;
};

inline Plan plan(const Scene &s) { Planner p(s); return p.plan(); }

uint64_t plan_digest(const Plan &p);
FieldSpec place_field(const FieldSpec &f, V at, double rot_deg, double scale);

}  // namespace fp
