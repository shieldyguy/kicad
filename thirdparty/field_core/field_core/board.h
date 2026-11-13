// board.h: the board as the planner sees it (pads with their axes, nets, the region inside the edge clearance)
// and the obstacle index (per layer a uniform grid of shapes, exact clearance tests).
#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <vector>
#include "field.h"

namespace fp {

struct Pad {
    int idx = 0, net = -1;
    std::string ref, num;
    double x = 0, y = 0, fx = 0, fy = 0, w = 0, h = 0, mind = 0; bool back = false;
    bool tht = false;
    PadIn::Kind kind = PadIn::POLY;
    V a, b; double r = 0; std::vector<V> poly;
    Shape shape;
    V ax; double half = 0, side = 0, elong = 1;
    V c() const { return V(x, y); }
};

// the region: inside the outline, at least the edge clearance from it
struct Region {
    std::vector<Prim> edges;
    std::vector<std::vector<V>> rings;   // the edges as polylines (arcs finely cut), for inside tests
    Box bb; double cs = 2.0; int nx = 0, ny = 0;
    std::vector<std::vector<int>> cells;
    double rcs = 0.25; int rnx = 0, rny = 0;
    mutable std::vector<int8_t> inside_memo;
    double edge = 0.5;
    void build(const std::vector<Prim> &outline, double edge_clearance);
    bool inside_exact(V p) const;
    bool inside(V p) const;   // for points at least 0.2 from the edge
    // every point of the shape at least `edge` inside the outline
    bool holds(const Shape &s) const;
    // a point more than m inside
    bool point_free(V p, double m) const;
    bool holds_disk(V c, double r) const;   // a disk at least `edge` inside
    double dist_edge(V p, double upto) const;
};

struct Index {
    Box bb; double cs = 1.0; int nx = 0, ny = 0;
    struct Lay {
        std::vector<Shape> s; std::vector<int> net; std::vector<char> alive;
        std::vector<std::vector<int>> cells;
    } l[NLAYERS];
    mutable std::vector<uint32_t> stamp[NLAYERS]; mutable uint32_t cur = 0;
    int map[NLAYERS] = {0, 1, 2};
    // per-net clearance (a net class's, larger than the rule): two items keep the larger of their nets' clearances
    std::vector<double> net_clr; double max_clr = 0;
    std::vector<int> big[NLAYERS];   // shapes of nets with a larger clearance (few): checked apart, not by growing every search
    double pair_clr(double clr, int a, int b) const {
        if (net_clr.empty()) return clr;
        double c = clr; if (a >= 0 && a < (int)net_clr.size()) c = std::max(c, net_clr[a]); if (b >= 0 && b < (int)net_clr.size()) c = std::max(c, net_clr[b]); return c;
    }   // logical layer -> its copper (a stack with hops on the front: map[HOP] = F)
    void init(const Box &b, double cell);
    int add(int L, const Shape &s, int net);
    void kill(int L, int i) { l[map[L]].alive[i] = 0; }
    bool ok(int L, const Shape &s, int net, double clr) const;
    bool ok_disk(int L, V c, double r, int net, double clr) const;   // the same for a disk, without building a shape
    template <class F> void each_near(int L, const Box &q, F f) const;
};

struct Board {
    std::vector<Pad> pads;
    std::vector<std::string> net_names;
    std::map<std::string, int> net_id;
    std::vector<std::vector<int>> byn;     // net -> pads (named nets, not 'unconnected*')
    std::vector<int> signal, power;        // signal: true signals then rails; power: ground
    std::vector<char> is_signal, is_rail, is_true_signal;
    std::vector<double> rail_w;
    int nc_net = -1, hole_net = -1;
    std::vector<V> hole_at; std::vector<double> hole_d;
    Region region;
    Box box;
    int nconn = 0;
    // logical layer -> its copper (a lane or hop layer named as the front shares the front's), and the back's copper
    int phys[NLAYERS] = {0, 1, 2}; int back_phys = 2;
    int bit(int L) const { return 1 << phys[L]; }
    int pad_bits(const Pad &p) const { return p.tht ? 7 : p.back ? (1 << back_phys) : 1; }
    void build(const Scene &s);
    int net_of(const std::string &n);
};

}  // namespace fp
