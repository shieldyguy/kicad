// power.h: the power layer's planning (the power-plane stack).  Before routing, `power_prepare` lays a core for
// each region rail (its pads joined by corridors of its width, all rails negotiated together with the background so
// no corridor cuts another or splits the background) and a keep-out round each core for other nets' vias.  After
// routing, `power_finish` makes the real pours: each region rail's vias and through-hole pads joined over its core
// round every other net's antipad, and the background's own corridors to every via of its, negotiated together; the
// regions grown competitively into the free layer (up to Options::plane_grow) but never over the background's
// corridors, their bays closed, background slivers and pockets given to them, the outlines smoothed (with holes),
// and then a self-check that rasterises every plane as KiCad's zone fill will (outline, antipads, higher-priority
// zones and their clearance, the zone's least width) and counts the pads each really joins.
#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include "board.h"

namespace fp {

// KiCad's least-width prune (deflate, inflate by half the zone's min_thickness) cuts a pinch between two antipads (or an
// antipad and the zone's edge) narrower than about 0.85 of the least width clean through; one between that and the
// least width it keeps, as a neck narrower than it was; its DRC warns (connection width) only under the board's minimum
// connection width (a board rule, not the zone's).  A gap is counted a neck from PRUNE_CLEAN of the least width (a
// margin under 0.85) up to the least width
constexpr double PRUNE_CLEAN = 0.7;

struct PowerIn {
    std::vector<std::pair<std::string, double>> rails;   // region rails and their widths, in priority order
    std::string bg; double bg_width = 0;                 // the background rail (the rest of the layer)
    double via_d = 0.45, clr = 0.14, hole_clr = 0.15, edge = 0.5;
    double neck = 0.3;        // a region's least copper width (its corridors neck to this where their width does not fit)
    double min_width = 0.2;   // the zones' least width (KiCad's zone min_thickness): the self-check fills with it
    double min_connection = 0;   // the board's minimum connection width (KiCad's DRC connection_width check); 0: unknown
    double grow = 3.0;        // how far (mm) a region grows past its corridors and vias into the free layer; < 0: fill
    double bg_min = 1.0;      // the background's own corridors (to every via of its), kept from the regions: this wide, or its rail's width
    double bridge = 0.4;      // the least copper width a plane joins by (its corridors where room is short): a margin over min_width
    double sliver = 1.0;      // background narrower than this beside a region (and background none of its vias reaches) goes to the region
    bool plugs = true;        // a hole in the plane between two antipads closer than its least width (no neck poured there)
    bool settle = true;       // round another net's hole at a region's edge the region holds all of a bridge past its antipad or none
    double close = 4.0;       // a region's concave bays up to this radius are filled (compact pours, not snakes); 0: off
    double res = 0.2;         // the planning grid (mm)
    double check_res = 0.05;  // the self-check's grid (mm)
    std::vector<double> net_clr;   // per net id: a class clearance larger than clr (0: clr)
};

struct PowerPrep {
    double x0 = 0, y0 = 0, h = 0.2; int nx = 0, ny = 0;
    std::vector<std::string> rails; std::vector<double> width;   // the rails that keep a region (bit i)
    std::vector<int> rail_id;                                    // their net ids in the board the planner uses
    std::vector<uint32_t> keep;    // per cell: the rails whose core a via's antipad here would cut
    std::vector<uint32_t> keep_plane;   // the same for a plane rail's via (a region's or the background's): wider, so
                                        // the via's own pour round it and the gap to the core both fit
    int bg_id = -1;
    std::vector<int16_t> core;     // per cell: the rail whose core it is, -1 none
    std::vector<char> bgcore;      // per cell: the background's corridors as negotiated with the regions' (its pads joined)
    std::vector<std::pair<std::string, std::string>> fallback;   // rails that go to tracks, and why
    int rounds = 0; double secs = 0;
    // a via of `net` at q: clear of every other rail's core (a region rail's own core is its own)
    bool via_ok(V q, int net) const;
    int cell(V q) const;
};

struct PowerRegion {
    std::string net; std::vector<std::vector<V>> outline;   // outer loops, counter-clockwise (empty: the whole layer)
    std::vector<std::vector<std::vector<V>>> holes;         // each outer loop's holes (parallel to outline): not poured;
                                                            // the background (no outline): one list, its plugs
    int priority = 0; double area = 0, width = 0;
    int pads = 0, unjoined = 0, pieces = 0;   // pads; not in the largest joined group; joined groups (1: all joined)
    std::string note;
    std::vector<std::pair<V, double>> necks;   // the self-check's necks: copper thinner than the zone's least width
                                               // joining two wider parts (where, how wide); thinner than the board's
                                               // minimum connection width (PowerIn::min_connection) when that is known
    std::vector<std::pair<V, double>> thin;    // necks from the board's minimum connection width up to the zone's
                                               // least width: KiCad's DRC passes them (a note, not a problem)
};
struct PowerOut { std::vector<PowerRegion> planes; double secs = 0; };

// clean zone geometry (KiCad fills a zone whose holes overlap wrongly).  loops_union: the union of loops, each
// counter-clockwise (positive area by cross()) or turned so; loops that overlap or touch become one, the others are
// returned as they were; outer loops only (what a ring of loops closes round is taken in).  clean_zone: a zone's
// outline loops and their holes (parallel to them) made clean: the holes unioned, a hole crossing an outline cut from
// it as a notch (an outline may come out in several pieces), a hole outside every outline dropped, a hole inside one
// given to the smallest outline round it.  Returns false (and leaves the loops it could not resolve as they were) on a
// degenerate case.
std::vector<std::vector<V>> loops_union(const std::vector<std::vector<V>> &loops, bool *ok = nullptr);
bool clean_zone(std::vector<std::vector<V>> &outline, std::vector<std::vector<std::vector<V>>> &holes);

PowerPrep power_prepare(const Board &bd, const PowerIn &in);
// regions first (in the prepared order), then the background (no outline)
PowerOut power_finish(const Board &bd, const PowerPrep &prep, const PowerIn &in, const Plan &pl);

}  // namespace fp
