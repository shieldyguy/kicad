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

struct BandReport {
    std::string band, from, to;
    int lanes = 0; double pitch = 0;
    double alpha_plus = 0, alpha_minus = 0, ring_pitch = 0, first_ring = 0, r_min = 0, r_max = 0, funnel_len = 0;
    int hub_order_crossings = 0, fan_order_crossings = 0, fan_far = 0;
    std::vector<std::string> notes;
};

// the pinned lanes of every band with a gather into it (a field already placed on the board)
std::vector<PinnedLane> build_bands(const FieldSpec &f, const std::vector<PadIn> &pads, double pitch_default, double dot_gap, std::vector<BandReport> &rep);

}  // namespace fp
