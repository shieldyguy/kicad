// field.h: the field planner's C++ API.  A Scene in, a Plan out; no global state, no file I/O.  JSON lives at
// the edges (scene_json.cpp, plan_json.cpp) and is documented in field/SCENE.md.
#pragma once
#include <cstdint>
#include <functional>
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
    double clearance = 0;   // its class's clearance when larger than the rule (mains: 3 mm); 0: the rule's
};

struct PadIn {
    std::string ref, num, net;   // net "" for none
    double x = 0, y = 0, fx = 0, fy = 0, w = 0, h = 0;   // centre, footprint centre, size
    bool tht = false;
    enum Kind { CIRCLE, OVAL, POLY } kind = POLY;
    V a, b; double r = 0;         // circle: a, r;  oval: a-b, r;  poly: corner radius r (0: sharp)
    std::vector<V> poly;          // poly: corners (a rotated rectangle for rect pads)
    bool back = false;            // a surface pad on the back (B.Cu): on the back layer only
    double clearance = 0;         // the pad's (or its footprint's) own clearance, when larger than the rule (a fiducial)
};

struct Keepout { int layers = 7; std::vector<V> poly; };   // layers: bit per Layer
// a part the planner may move (only when a net is left out without it): its courtyard (board coordinates; absent:
// its pads' box grown 0.25 mm) and whether it is fixed (-1: by default, a part of 3 or fewer surface pads may move)
struct PartIn { std::string ref; int fixed = -1; std::vector<V> courtyard; double max_move = -1;
                bool back = false;      // the part sits on the back
                int keep_clear = -1; }; // its courtyard kept clear of other copper on the back layer (and of vias): -1 default (Options::keep_back_clear for a back part)
struct Move { std::string ref, reason; double dx = 0, dy = 0, rotate = 0; };
struct CopperIn { int layers = 1; std::string net; Path path; double width = 0; bool via = false; V at; double size = 0; };

struct Options {
    double front_join = 3.0;
    bool dogleg = true, either = true, front_hops = true, fan = true, tree = true;
    double radius = 0.5, fan_radius = 0.3, fan_slope = 0.6;
    int rounds = 2;
    double tail_bias = 0.0; std::string tail_ref;
    double via_cost = 2.0;
    int field_rounds = 2;       // a field's rounds (its rounds cost more, and gain more); 0: `rounds`
    int incremental = 0;        // retries re-plan only the nets near what failed (1), or everything, failed nets first (0)
    double retry_margin = 3.0;  // incremental: mm round the failed nets' pads within which planned nets are re-planned
    bool ground_learned = true; // a field: ground pads left without a via get theirs first, only the nets near re-planned
    bool lazy_either = true;    // a field tries spines on hops only for a net whose spines on lanes miss a terminal
    int spine_budget = 120;     // a field: lanes tried per view once a spine is found (0: all)
    int rescue_rounds = 0;      // a field still missing nets after its rounds: up to this many more, with the full search
    bool rescue = true;         // a field still missing nets after its rounds: one more, with the full search
    int drag_rounds = 1;        // a warm re-plan (dragging): at most this many rounds
    double steady = 4.0;        // warm start: how much better (mm) a new lane or dot must be to replace the old one
    int round_patience = 0;     // a field stops its rounds after this many in a row that gain nothing (0: all rounds)
    int pin_orders = 0;        // a left-out net on a fine-pitch row: its row neighbours re-planned in up to this many orders
    bool maze_last = true;      // a net still left out at the end: routed by a grid maze (A*) on every layer with vias
    double maze_res = 0.05;     // its grid step (mm)
    double maze_grow = 6.0;     // its window: the net's pads' box grown by this (mm)
    double maze_halo = 0.6;     // the room within this of another net's fine-pitch pad (its way out) ...
    double maze_halo_cost = 2;  // ... costs this much more per step
    double maze_cells = 600000; // a window of more grid cells than this (per layer) is searched on a coarser grid
    double maze_weight = 1.0;   // the maze's A* heuristic weight (>1: greedier, fewer cells, paths a little longer)
    double maze_soft_weight = 3; // a search that may cross other copper: its heuristic weight times this (greedier still)
    double maze_escape_len = 0.8; // laying a pin row's nets in order: each later pin's way out (this far past its pad) kept clear
    bool moves = true;          // a net left out: try moving one small part near it (and say so in Plan::moves)
    double move_max = 2.0;      // the farthest a part moves (mm)
    double move_reach = 2.5;    // parts with a pad this near a left-out net's pads are tried
    int move_trials = 8;        // re-plans tried, at most (a count)
    int move_parts = 2;         // parts moved, at most
    int maze_order_calls = 40;  // the orders pass's own budget of maze searches
    int maze_orders = 24;       // still left out: it and the nets its way crosses laid by the maze in up to this many orders
    bool maze_first = true;     // the maze stage before negotiation (else after it and the restarts)
    bool maze_cross_rails = true; // the maze may cross a rail's copper too (the rail planned again after)
    double front_way = 0.6;     // hops or lanes on the front: each surface pad's way out kept this far past it (mm)
    bool front_way_signals = false; // ... signal pads' too (else only the ground's and the power plane's pads)
    bool maze_plane_vias = true; // a crossing search may lift a plane via (ground or power) and seat it again elsewhere
    bool maze_bands = true;     // a band's net left out: the maze may route it too (off its pinned lane)
    double maze_ground_reach = 3.0; // a ground (or plane) pad without a via: the maze looks this far for a place
    bool ground_maze_first = true; // a ground pad without a via: the maze's search before the whole re-plan with ground dots reserved
    bool neck_rails = true;     // a rail the maze cannot lay at its width: laid narrower, widened back where it fits (necks reported)
    bool maze_rails = true;     // the maze routes a rail left out too (at its width)
    int maze_calls = 40;        // the maze stage's searches, at most (a count)
    int maze_depth = 2;         // how many levels of nets crossed and planned again
    double maze_soft = 4;       // no way through: the price per grid cell of crossing another net's copper (cells); 0 never
    long maze_budget = 1500000; // cells expanded per term, at most (a count: deterministic)
    bool negotiate_near = false; // negotiation rips the nets round the left-out net's pads first (else by copper in its box)
    bool keep_escapes = false;  // a net that failed in a round: its dots from a round where it routed kept free for it after
    bool negotiate_history = false; // negotiation's group re-plans price up the room each lost net needed
    int plane_min_pads = 8;
    double plane_grow = 3.0;    // a region grows this far (mm) past its corridors and vias into the free power layer; < 0: fills all it can reach
    double plane_neck = 0.3;    // a region's least width (its corridors neck to this where their width does not fit)
    double plane_background_width = 1.0; // the power layer's background keeps corridors this wide (or its rail's width) to every via of its, free of regions
    double plane_bridge = 0.4;  // the least copper width a plane joins by on the power layer (a margin over plane_min_width)
    double plane_antipad_gap = 0;      // on a stack with a power layer, > 0: the router keeps two vias' antipads (or a via's
                                       // and a through-hole pad's) out of KiCad's neck band, from 0.7 of plane_min_width up
                                       // to this (0.22 does): off by default, it cost landed nets; the planner plugs instead
    double plane_sliver = 1.0;  // background narrower than this beside a region, or cut off from its vias, is given to the region
    double plane_close = 4.0;   // a region's concave bays up to this radius (mm) are filled: compact pours; 0: off
    double plane_min_width = 0.2; // the power layer's zones' least width (KiCad zone min_thickness): the self-check fills with it     // the power planning phase: a rail with this many pads (or one the front-rails rule calls wide) gets a region of the power layer
    double min_connection_width = 0; // the board's minimum connection width (KiCad's DRC connection_width rule): a plane neck under
                                     // it is a problem (KiCad warns), one from it up to plane_min_width a note (thin); 0: unknown
    bool keep_back_clear = false;// a part on the back: no other net's copper on the back layer, and no via, under its courtyard
    double budget_s = 0;        // a wall-clock budget for a cold plan (0: none); at the budget the best plan so far, its skipped stages listed
    int chart_rounds = 2;       // a chart's rounds (the maze lands what they leave; 0: the old rule)
    bool wide_search = false;   // a rail left out: re-plan it narrower and narrower to say what width would fit (slow; untested as a hint)
    bool quick_first = true;   // a chart's first round too uses the quick search
    bool quick_retries = true;  // a chart's rounds after the first use the quick search
    int history_rounds = 12;     // with history costs, up to this many rounds (they stop when nothing fails)
    double history = 1;         // mm of cost a failing round adds to each 0.5 mm cell its left-out nets' holders used (0: off)
    bool restart_vias = true;   // a restart also varies the price of a hop (via cost x 1.5, 0.67, 1.25, ...)
    int restarts = 0;           // nets still left out: plan again with the lane lattice moved (this many phases), keep the best
    int negotiate_tries = 12;   // at most this many group re-plans in all
    int drag_negotiate_tries = 0; // a warm re-plan's (a drag step's) negotiation budget: 0, none (it cost 5-10x a step)
    bool drag_egress = false;   // a warm re-plan (a drag's step) works out egress again; false: it repeats the plan before's (egress_stale)
    int negotiate = 4;          // a net left without a lane: it and the (up to) this many nets holding its room re-planned together
    bool escape_all = false;    // escape places for a dense part's signal pins too (else its rail and ground pins only)
    bool escape_soft = true;    // an escape place keeps other nets' vias off, not their lanes
    bool escape = false;        // dense parts: every pin's escape place (signal, rail, ground) allocated together first
    double front_rails = 0;     // rails at least this wide (mm) on the front alone, first (0: four lane pitches; -1: none)
    bool ground_first = false;  // a field: every ground pad's via reserved before the signals plan (else only those that missed one)
    bool ground_front = true;   // a ground pad with no room for a via: a front track to its net's nearest via or through-hole pad
    double ground_front_reach = 8.0;   // mm
    bool hub_escape_ring = false;// a hub on a part: its pins' dots outside the ring where their spokes are a via apart
    bool centre_ring = false;   // a hub on a part: all its pins' dots on one ring round the hub, in pin order (as for a band's hub)
    int front_escape = 0;       // a dense part's pin: dots searched this many 0.1 mm steps out (0: the usual 26)
    bool hub_escape = false;    // a hub on a part (no inner zone given): its lanes start at the part's escape ring
    bool hub_inner_to_part = true; // a hub gathered by a band keeps field lanes off its part only (its rings keep their own)
    bool round_joins = true;    // a fillet at each hop-to-lane and stub-to-dot join where clearance allows
    double join_radius = 0.5;   // its radius (half of it where that does not fit)
    bool egress = true;         // the egress report and matching (plan.egress; problems: no egress, tight egress)
    double egress_reach = 2.5;  // mm past a pad's half-length that its front stub may run to a via site
    bool ground_matched = false; // ground pads take their matched sites as their vias before the signals plan
    bool egress_guard = false;  // a net's dot is taken only if the other pads' matching re-solves around it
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
    std::vector<SwapGroup> swappable;     // pins that may trade nets (a band's crossings are scored against swaps of them)
    std::vector<PartIn> parts;            // parts and their courtyards (moves: see Options::moves)
    // a power plane (layers.power, e.g. "In2.Cu"): its rail ("power_net"; absent: the rail with the most pads) is
    // planned as the ground is, a via from each pad (cluster) to the plane, not as tracks
    std::string power_layer, power_net;
    std::vector<std::string> plane_nets, track_nets;   // pinned by the user: these rails on the power layer / as tracks
};

struct Track { int layer = F; Path path; double width = 0; };
struct Via { V at; std::string kind; };   // dot | corner | power
struct NetPlan {
    std::string name, cls;
    std::vector<Track> tracks;
    std::vector<Via> vias;
    int terminals = 0, joined = 0, attached = 0, spines = 0, branches = 0, doglegs = 0;
    bool marked = false, marked_ok = false;
    int spine_view = -1; double spine_level = 0;   // its first spine: on a lane (0) or a hop (1), at this level/hop
};
struct LeftOut { std::string net, ref, pad, reason; int missing = 0; };
struct FanGroup { std::string ref; std::vector<std::string> pins, nets; double sg = 0, s = 0, slide = 0; int fits = 0, depths = 0; };

// egress (field.cpp): every pad that needs a via, matched to the via sites of the planner's grid (lanes a via apart
// crossed with points a via apart along them) that a short front stub reaches, before any lane is planned.
struct EgressPad { std::string ref, num, net; V at; int sites = 0; std::string why; bool ground = false; };
struct EgressSet { std::vector<std::string> pads; std::vector<V> sites; V at; };   // Hall: these k pads share fewer than k sites
struct EgressReport {
    int demands = 0, matched = 0, sites = 0, ground_demands = 0, ground_matched = 0;
    double site_pitch = 0, secs = 0;
    std::vector<EgressPad> tight;        // pads with no site or one
    std::vector<EgressSet> tight_sets;   // where the matching fails, the reason
    std::vector<std::pair<int, V>> match;   // (pad index in the scene's pads, its site) for every matched pad
};

struct NeckOut { std::string net; double width = 0, neck = 0, length = 0; };
struct PlaneOut { std::string net, layer; int pads = 0, unjoined = 0;
                  std::vector<std::vector<V>> outline;   // a region of the power layer (empty: the whole layer, the background)
                  std::vector<std::vector<std::vector<V>>> holes;   // each outline's holes, parallel to it (a zone's holes: not poured)
                  double width = 0; int priority = 0; std::string note;
                  double area = 0, min_width = 0;   // a pour's area (mm2, its outline) and the zone's least width the self-check filled with
                  int pieces = 0;                   // joined groups of its pads once poured (1: all joined; 0: not checked)
                  std::vector<std::pair<V, double>> necks;   // the self-check's necks in its pour (where, how wide)
                  std::vector<std::pair<V, double>> thin; };   // its necks KiCad's DRC passes (min_connection_width up to the least width)
struct Plan {
    std::vector<PlaneOut> planes;
    std::vector<NeckOut> necks;
    std::vector<std::string> skipped;     // stages not run because Options::budget_s ran out           // rails landed by necking down where their width did not fit         // every plane: its net and layer, its pads and how many reach it in no copper
    std::vector<NetPlan> nets;
    std::vector<Move> moves;              // parts the planner moved to land nets left out without (apply them to the footprints)
    std::vector<LeftOut> left_out;
    std::vector<FanGroup> fans;
    int done = 0, joined = 0, rounds = 0, signal_conn_of = 0;
    std::string retried, chart_name;
    int lanes_busiest_cut = 0, lanes_room_there = 0, hops_busiest_cut = 0, hops_room_there = 0;
    std::vector<std::pair<std::string, double>> timing;   // seconds per phase
    std::vector<Problem> problems;          // a field's: saddles, fold arcs, pads in an inner zone
    std::vector<BandReport> bands;            // a field's bands and gathers: peel angles, radii, order crossings
    int lanes_built = 0; double lane_build_s = 0;   // a field's lanes built while planning, and the time
    // the ground plane's integrity (the ground layer under everything): the share of it the planned copper removes
    // (antipads round other nets' vias and through-hole pads, clearance included), and the longest run of antipads
    // merged into one slot (where the return current must go round), with where it is
    struct PlaneReport { double removed_pct = 0, longest_run_mm = 0; V run_from, run_to; int antipads = 0, merged_groups = 0; } plane;
    int joins = 0, joins_rounded = 0;         // hop-to-lane and stub-to-dot joins at a via, and how many got a fillet
    EgressReport egress;                      // egress on the planner's grid (the field drawn), before planning
    EgressReport egress_board;                // egress on a plain straight grid: the board's own, whatever is drawn
    bool egress_stale = false;                // a drag's step: egress is the plan before the drag's (Options::drag_egress)
    std::vector<std::string> wide;            // rails too wide for a lane or a hop where they failed: what width fits
    int ground_pads = 0, ground_unjoined = 0, ground_fronted = 0;   // ground pads; those reaching no plane; joined by a front track
    int copper_unjoined = 0;                  // joins the planner counted that the self-check did not find in the copper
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
    // warm start, for dragging: each plan after this tries every net's previous lane and dots first and keeps them
    // unless another is better by more than Options::steady mm (a cold plan is unchanged; off by default)
    void set_warm(bool on);
    Plan plan();
    Plan plan_fixed();
    // progress, for a caller that shows it: the stage, the connections landed so far and of how many (called from
    // inside plan(); keep it cheap)
    void set_progress(std::function<void(const std::string &stage, int landed, int of)> f);            // the plan with every part where it is (plan() is this, then moves if a net is left out)
    // the egress report alone (milliseconds: no lane is planned): every pad's via sites, the tight pads, the tight sets
    EgressReport egress();
    EgressReport egress_board();   // on a plain straight grid (independent of the shapes drawn)
    struct Impl;
private:
    std::unique_ptr<Impl> m;
};

inline Plan plan(const Scene &s) { Planner p(s); return p.plan(); }

uint64_t plan_digest(const Plan &p);
// the self-check, by geometry alone: per net, how many joins between its pads its copper in the plan really makes
// (pads less the groups its pads, tracks and vias form; a via joins every layer).  Planner::plan counts a net only
// for what this finds (the shortfall goes to left_out and Plan::copper_unjoined).
std::map<std::string, int> copper_joins(const Scene &s, const Plan &p);
// ground: the ground pads (ref, pad) whose copper in the plan reaches no via and no through-hole pad of their net (so
// not the plane).  Planner::plan counts them (Plan::ground_unjoined), lists them in left_out and marks each as a
// problem "ground pad".
std::vector<std::pair<std::string, std::string>> ground_unreached(const Scene &s, const Plan &p);
FieldSpec place_field(const FieldSpec &f, V at, double rot_deg, double scale);

}  // namespace fp
