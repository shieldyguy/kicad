// band.h: bands and gathers.  A band is N lanes at a tight pitch centred on a stroke, one net each, in order (the
// braid).  A gather takes lanes from one family to another, keeping their order: from a hub's rings into a band
// (the funnel: each ring runs from straight behind the hub over its side, peels off at one angle per side and turns
// on one reverse arc onto its place in the band), and from a band's end into pads (the fan: one reverse curve of
// two equal arcs into the near row, through the gap and round into the far row).  The peel angle is the largest
// whose arcs all have radius at least the blend.
//
// Each band net comes out as a pinned lane: one exact G1 path of lines and arcs.  The planner routes that net on
// its own path, first, with the usual dots, hops and doglegs; its copper then owns the ground it sweeps.
#pragma once
#include <string>
#include <vector>
#include "grid.h"

namespace fp {

struct PadIn;
struct PinnedLane { std::string net; Path path; int rank = 0, side = 0; double ring = 0, R = 0;
                    std::string pin_ref, pin_num; V dot, hub; bool has_dot = false;
                    std::string far_ref, far_num; V far_dot; bool has_far = false; };   // a surface pad's via at the lane's end   // the pin's dot on the ring of dots round the hub

// a band net's spoke passing under another band net's lane near the hub (its ring): the crossing the planner
// resolves with that spoke (a hop on the hop layer), at `at`
struct BandCrossing { std::string over, under; V at; };
// a swap that would remove crossings: two nets exchange their pins at the connector ("connector": the band's order
// follows the connector, so their places in the band exchange) or at the hub ("hub": pins the scene marks swappable)
struct PinSwap { std::string kind, ref, pin_a, pin_b, net_a, net_b; int removes = 0, after = 0; };

struct BandReport {
    std::string band, from, to;
    std::vector<BandCrossing> crossings;   // every spoke under another net's ring
    std::vector<PinSwap> swaps;            // single swaps, most crossings removed first
    std::vector<PinSwap> swap_plan;        // swaps applied one after another (each the best then) to the fewest crossings
    int crossings_after_plan = 0;
    int lanes = 0; double pitch = 0;
    double alpha_plus = 0, alpha_minus = 0, ring_pitch = 0, first_ring = 0, r_min = 0, r_max = 0, funnel_len = 0;
    int hub_order_crossings = 0, fan_order_crossings = 0, fan_far = 0, peeled = 0;
    std::vector<std::string> notes;
};

// the pinned lanes of every band with a gather into it (a field already placed on the board)
std::vector<PinnedLane> build_bands(const FieldSpec &f, const std::vector<PadIn> &pads, double pitch_default, double dot_gap, std::vector<BandReport> &rep);

// a hub pin that is not gathered still gets its place on the hub's ring of dots (its dot, in pin order with the
// gathered pins', so neither crowds the other); the planner starts that pin from there
struct HubDot { std::string ref, num, net; V dot, hub; bool soft = false; };   // soft: preferred, not the only way out
struct SwapGroup { std::string ref; std::vector<std::string> pins; };   // pins of one part that may trade nets
struct BandOptions {
    std::vector<SwapGroup> swappable;     // hub pins the scene marks swappable (connector pins of a band always are)
    std::vector<std::string> skip_nets;   // nets whose hub pins take no place on the ring (ground: it has its plane)
    bool all_pins = true;                 // every hub pin on the ring of dots (false: the gathered pins alone, as before)
    bool extend_rings = true;             // a ring drawn back to its pin's dot when the dot lies behind the ring's start
    bool peel = true;                     // peel gathers: band nets leave the band for a part beside it
    bool far_gap = true;                  // a far-row surface pad behind a near band pad: its lane through the gap beside
    bool choose_split = true;             // the band's split over the hub's two sides: the fewest pins unreachable
};
std::vector<PinnedLane> build_bands(const FieldSpec &f, const std::vector<PadIn> &pads, double pitch_default, double dot_gap,
                                    std::vector<BandReport> &rep, const BandOptions &opt, std::vector<HubDot> &others);

}  // namespace fp
