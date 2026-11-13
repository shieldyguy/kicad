// power.cpp: the power layer's regions as pours (see power.h).  Everything on grids, integer costs, ties broken by
// cell index: deterministic, native = wasm.
#include "power.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <climits>
#include <deque>
#include <map>
#include <queue>
#include <set>

namespace fp {
namespace {

double now_s() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

struct G2 {
    double x0 = 0, y0 = 0, h = 0.2; int nx = 0, ny = 0;
    size_t N() const { return (size_t)nx * ny; }
    V at(size_t c) const { return V(x0 + (double)(c % nx) * h, y0 + (double)(c / nx) * h); }
    long cell(V q) const { long ix = (long)std::floor((q.x - x0) / h + 0.5), iy = (long)std::floor((q.y - y0) / h + 0.5); if (ix < 0 || iy < 0 || ix >= nx || iy >= ny) return -1; return iy * nx + ix; }
};

G2 make_grid(const Box &b, double h, double max_cells) {
    G2 g; g.x0 = b.x0 - h; g.y0 = b.y0 - h;
    double w = b.x1 - b.x0 + 2 * h, hh = b.y1 - b.y0 + 2 * h;
    if (w * hh / (h * h) > max_cells) h = std::sqrt(w * hh / max_cells);
    g.h = h; g.nx = (int)std::ceil(w / h) + 1; g.ny = (int)std::ceil(hh / h) + 1; return g;
}

// squared Euclidean distance (cells^2) from every cell to the nearest feature cell (Felzenszwalb); 1e18 when none
void dt1(const double *f, int n, double *d, int *v, double *z) {
    int k = 0; v[0] = 0; z[0] = -1e30; z[1] = 1e30;
    for (int q = 1; q < n; ++q) {
        double s;
        for (;;) { int p = v[k]; s = ((f[q] + (double)q * q) - (f[p] + (double)p * p)) / (2.0 * q - 2.0 * p); if (s <= z[k] && k > 0) { --k; continue; } break; }
        ++k; v[k] = q; z[k] = s; z[k + 1] = 1e30;
    }
    k = 0;
    for (int q = 0; q < n; ++q) { while (z[k + 1] < q) ++k; int p = v[k]; d[q] = (double)(q - p) * (q - p) + f[p]; }
}
std::vector<float> edt(const std::vector<char> &feat, int nx, int ny) {
    const double INF = 1e18; int m = std::max(nx, ny);
    std::vector<double> f(m), d(m), z(m + 1); std::vector<int> v(m);
    std::vector<double> tmp((size_t)nx * ny);
    for (int x = 0; x < nx; ++x) {
        for (int y = 0; y < ny; ++y) f[y] = feat[(size_t)y * nx + x] ? 0 : INF;
        bool any = false; for (int y = 0; y < ny; ++y) if (f[y] == 0) { any = true; break; }
        if (!any) { for (int y = 0; y < ny; ++y) tmp[(size_t)y * nx + x] = INF; continue; }
        dt1(f.data(), ny, d.data(), v.data(), z.data());
        for (int y = 0; y < ny; ++y) tmp[(size_t)y * nx + x] = d[y];
    }
    std::vector<float> out((size_t)nx * ny);
    for (int y = 0; y < ny; ++y) {
        bool any = false; for (int x = 0; x < nx; ++x) { f[x] = tmp[(size_t)y * nx + x]; if (f[x] < INF) any = true; }
        if (!any) { for (int x = 0; x < nx; ++x) out[(size_t)y * nx + x] = 1e18f; continue; }
        dt1(f.data(), nx, d.data(), v.data(), z.data());
        for (int x = 0; x < nx; ++x) out[(size_t)y * nx + x] = (float)d[x];
    }
    return out;
}
// distance in mm (sqrt of the above times h)
std::vector<float> edt_mm(const std::vector<char> &feat, const G2 &g) {
    auto d = edt(feat, g.nx, g.ny); for (auto &x : d) x = x >= 1e17f ? 1e9f : (float)(std::sqrt((double)x) * g.h); return d;
}

std::vector<std::pair<int, int>> disk_offsets(double r_cells) {
    std::vector<std::pair<int, int>> o; int k = (int)std::floor(r_cells + 1e-9);
    for (int dy = -k; dy <= k; ++dy) for (int dx = -k; dx <= k; ++dx) if ((double)dx * dx + (double)dy * dy <= r_cells * r_cells + 1e-9) o.push_back({dx, dy});
    return o;
}
template <class F> void paint_disk(const G2 &g, V c, double r, F f) {
    long ix0 = (long)std::ceil((c.x - r - g.x0) / g.h), ix1 = (long)std::floor((c.x + r - g.x0) / g.h);
    long iy0 = (long)std::ceil((c.y - r - g.y0) / g.h), iy1 = (long)std::floor((c.y + r - g.y0) / g.h);
    ix0 = std::max(0L, ix0); iy0 = std::max(0L, iy0); ix1 = std::min((long)g.nx - 1, ix1); iy1 = std::min((long)g.ny - 1, iy1);
    for (long iy = iy0; iy <= iy1; ++iy) for (long ix = ix0; ix <= ix1; ++ix) {
        double dx = g.x0 + ix * g.h - c.x, dy = g.y0 + iy * g.h - c.y;
        if (dx * dx + dy * dy <= r * r + 1e-12) f((size_t)iy * g.nx + ix);
    }
}

// even-odd scanline fill of polylines (closed by their own points) at the cell centres
template <class F> void scan_fill(const G2 &g, const std::vector<std::vector<V>> &rings, bool closed, F f) {
    std::vector<double> xs;
    double ylo = 1e300, yhi = -1e300; for (auto &r : rings) for (auto &p : r) { ylo = std::min(ylo, p.y); yhi = std::max(yhi, p.y); }
    if (ylo > yhi) return;
    int iy0 = std::max(0, (int)std::floor((ylo - g.y0) / g.h)), iy1 = std::min(g.ny - 1, (int)std::ceil((yhi - g.y0) / g.h));
    for (int iy = iy0; iy <= iy1; ++iy) {
        double y = g.y0 + iy * g.h; xs.clear();
        for (auto &r : rings) { size_t n = r.size(); if (n < 2) continue;
            for (size_t i = 0; i + (closed ? 0 : 1) < n; ++i) { V a = r[i], b = r[(i + 1) % n]; if ((a.y > y) != (b.y > y)) xs.push_back(a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y)); } }
        std::sort(xs.begin(), xs.end());
        for (size_t k = 0; k + 1 < xs.size(); k += 2) {
            int ix0 = std::max(0, (int)std::ceil((xs[k] - g.x0) / g.h)), ix1 = std::min(g.nx - 1, (int)std::floor((xs[k + 1] - g.x0) / g.h));
            for (int ix = ix0; ix <= ix1; ++ix) f((size_t)iy * g.nx + ix);
        }
    }
}

// inside the outline and at least `edge` from it (cell centres)
std::vector<char> inside_mask(const Board &bd, const G2 &g, double edge) {
    std::vector<char> in(g.N(), 0);
    scan_fill(g, bd.region.rings, false, [&](size_t c) { in[c] = 1; });
    std::vector<char> out(g.N()); for (size_t c = 0; c < g.N(); ++c) out[c] = !in[c];
    auto d = edt_mm(out, g);
    for (size_t c = 0; c < g.N(); ++c) if (in[c] && d[c] - g.h * 0.5 < edge) in[c] = 0;
    return in;
}

// incremental-Dijkstra Steiner tree on the grid: terminals (cell lists) joined to the first; cost(c) the price of
// entering c (< 0: blocked).  Returns the tree's cells (paths and terminals) and the terminals it could not reach.
template <class C> std::vector<int> steiner(const G2 &g, const std::vector<std::vector<int>> &terms, C cost, std::vector<int> &unreached) {
    unreached.clear(); std::vector<int> out; if (terms.empty()) return out;
    const size_t N = g.N(); const int64_t INF = INT64_MAX / 4;
    std::vector<int64_t> d(N, INF); std::vector<int> par(N, -1), tof(N, -1);
    for (size_t t = 0; t < terms.size(); ++t) for (int c : terms[t]) if (tof[c] < 0) tof[c] = (int)t;
    std::vector<char> con(terms.size(), 0), intree(N, 0);
    typedef std::pair<int64_t, int> E; std::priority_queue<E, std::vector<E>, std::greater<E>> pq;
    auto seed = [&](int c) { if (!intree[c]) { intree[c] = 1; out.push_back(c); } d[c] = 0; par[c] = -1; pq.push({0, c}); };
    size_t first = 0; while (first < terms.size() && terms[first].empty()) { unreached.push_back((int)first); ++first; }
    if (first == terms.size()) return out;
    con[first] = 1; for (int c : terms[first]) seed(c);
    size_t left = 0; for (size_t t = first + 1; t < terms.size(); ++t) if (!terms[t].empty()) ++left; else unreached.push_back((int)t);
    const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY[8] = {0, 0, 1, -1, 1, -1, 1, -1}, W[8] = {10, 10, 10, 10, 14, 14, 14, 14};
    while (!pq.empty() && left > 0) {
        auto [dc, c] = pq.top(); pq.pop(); if (dc != d[c]) continue;
        int t = tof[c];
        if (t >= 0 && !con[t]) {
            con[t] = 1; --left;
            for (int q = c; q >= 0 && d[q] != 0; ) { int nq = par[q]; seed(q); q = nq; }
            seed(c); for (int q : terms[t]) seed(q);
            continue;
        }
        int x = c % g.nx, y = c / g.nx;
        for (int k = 0; k < 8; ++k) {
            int xx = x + DX[k], yy = y + DY[k]; if (xx < 0 || yy < 0 || xx >= g.nx || yy >= g.ny) continue;
            int n = yy * g.nx + xx; int64_t w = cost(n); if (w < 0) continue;
            if (k >= 4 && (cost(y * g.nx + xx) < 0 || cost(yy * g.nx + x) < 0)) continue;   // (no diagonal squeeze: the tree stays 4-connected)
            int64_t nd = dc + w * W[k];
            if (nd < d[n]) { d[n] = nd; par[n] = c; pq.push({nd, n}); }
        }
    }
    for (size_t t = first + 1; t < terms.size(); ++t) if (!terms[t].empty() && !con[t]) unreached.push_back((int)t);
    std::sort(unreached.begin(), unreached.end());
    return out;
}

// 4-connected labels of a mask; returns the count
int label4(const std::vector<char> &m, int nx, int ny, std::vector<int> &lab) {
    lab.assign(m.size(), -1); int n = 0; std::vector<int> st;
    for (size_t c0 = 0; c0 < m.size(); ++c0) if (m[c0] && lab[c0] < 0) {
        st.assign(1, (int)c0); lab[c0] = n;
        while (!st.empty()) { int c = st.back(); st.pop_back(); int x = c % nx, y = c / nx;
            if (x > 0 && m[c - 1] && lab[c - 1] < 0) { lab[c - 1] = n; st.push_back(c - 1); }
            if (x + 1 < nx && m[c + 1] && lab[c + 1] < 0) { lab[c + 1] = n; st.push_back(c + 1); }
            if (y > 0 && m[c - nx] && lab[c - nx] < 0) { lab[c - nx] = n; st.push_back(c - nx); }
            if (y + 1 < ny && m[c + nx] && lab[c + nx] < 0) { lab[c + nx] = n; st.push_back(c + nx); } }
        ++n; }
    return n;
}

// Douglas-Peucker on a closed loop
void dp(const std::vector<V> &p, size_t a, size_t b, double tol, std::vector<char> &keep) {
    if (b <= a + 1) return;
    V A = p[a], B = p[b % p.size()]; double best = -1; size_t bi = a;
    V ab = B - A; double L = norm(ab);
    for (size_t i = a + 1; i < b; ++i) { V q = p[i]; double dd = L > 1e-12 ? std::fabs(cross(ab, q - A)) / L : dist(q, A); if (dd > best) { best = dd; bi = i; } }
    if (best > tol) { keep[bi] = 1; dp(p, a, bi, tol, keep); dp(p, bi, b, tol, keep); }
}
std::vector<V> simplify_loop(const std::vector<V> &p, double tol) {
    size_t n = p.size(); if (n < 4) return p;
    size_t far = 0; double fd = -1; for (size_t i = 0; i < n; ++i) { double dd = dist2(p[i], p[0]); if (dd > fd) { fd = dd; far = i; } }
    std::vector<char> keep(n, 0); keep[0] = keep[far] = 1;
    dp(p, 0, far, tol, keep);
    std::vector<V> q(p.begin(), p.end()); q.push_back(p[0]);   // the second half, closing on p[0]
    std::vector<char> k2(n + 1, 0); dp(q, far, n, tol, k2);
    for (size_t i = far + 1; i < n; ++i) if (k2[i]) keep[i] = 1;
    std::vector<V> o; for (size_t i = 0; i < n; ++i) if (keep[i]) o.push_back(p[i]);
    return o;
}

// the loops round a mask: the mask blurred (a binomial kernel, about a cell) and its half level traced by marching
// squares, interpolated, then simplified: smooth outlines with no stair steps.  Outer loops only (counter-clockwise
// in the board's coordinates as the old cell loops were: positive area by cross()).
bool in_loop(const std::vector<V> &L, V q) {
    bool in = false; for (size_t i = 0, j = L.size() - 1; i < L.size(); j = i++) { V a = L[i], b = L[j];
        if ((a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) * (b.x - a.x) / (b.y - a.y)) in = !in; }
    return in;
}
double loop_area(const std::vector<V> &L) { double a = 0; for (size_t k = 0; k < L.size(); ++k) a += cross(L[k], L[(k + 1) % L.size()]); return a / 2; }
// holes: when given, the loops inside each outer loop (each in the outer loop it lies in, the smallest), parallel to it
std::vector<std::vector<V>> outline_loops(const std::vector<char> &m, const G2 &g, double tol, std::vector<std::vector<std::vector<V>>> *holes = nullptr) {
    const int nx = g.nx, ny = g.ny; const double wk[5] = {1, 4, 6, 4, 1};
    std::vector<double> t1((size_t)nx * ny, 0), f((size_t)nx * ny, 0);
    for (int y = 0; y < ny; ++y) for (int x = 0; x < nx; ++x) { double a = 0; for (int k = -2; k <= 2; ++k) { int xx = x + k; if (xx >= 0 && xx < nx && m[(size_t)y * nx + xx]) a += wk[k + 2]; } t1[(size_t)y * nx + x] = a / 16; }
    for (int y = 0; y < ny; ++y) for (int x = 0; x < nx; ++x) { double a = 0; for (int k = -2; k <= 2; ++k) { int yy = y + k; if (yy >= 0 && yy < ny) a += wk[k + 2] * t1[(size_t)yy * nx + x]; } f[(size_t)y * nx + x] = a / 16; }
    const double th = 0.5;
    auto val = [&](int x, int y) { return (x < 0 || y < 0 || x >= nx || y >= ny) ? 0.0 : f[(size_t)y * nx + x]; };
    const int W = nx + 2;
    auto H = [&](int x, int y) { return 2L * ((long)(y + 1) * W + (x + 1)); };       // edge (x,y)-(x+1,y)
    auto Vt = [&](int x, int y) { return 2L * ((long)(y + 1) * W + (x + 1)) + 1; };  // edge (x,y)-(x,y+1)
    std::vector<long> nxt((size_t)2 * W * (ny + 2), -1); std::vector<V> pt((size_t)2 * W * (ny + 2));
    auto P = [&](int x, int y) { return V(g.x0 + x * g.h, g.y0 + y * g.h); };
    for (int y = -1; y < ny; ++y) for (int x = -1; x < nx; ++x) {
        int cx[4] = {x, x + 1, x + 1, x}, cy[4] = {y, y, y + 1, y + 1};
        double v[4]; bool in[4]; int nin = 0; for (int k = 0; k < 4; ++k) { v[k] = val(cx[k], cy[k]); in[k] = v[k] > th; nin += in[k]; }
        if (nin == 0 || nin == 4) continue;
        long eid[4] = {H(x, y), Vt(x + 1, y), H(x, y + 1), Vt(x, y)};
        int typ[4]; // 1: inside to outside (O), 2: outside to inside (I), 0: none
        for (int k = 0; k < 4; ++k) { int k2 = (k + 1) & 3; typ[k] = in[k] == in[k2] ? 0 : in[k] ? 1 : 2;
            if (typ[k]) { double t = (th - v[k]) / (v[k2] - v[k]); V a = P(cx[k], cy[k]), b = P(cx[k2], cy[k2]); pt[eid[k]] = a + (b - a) * t; } }
        bool centre_in = (v[0] + v[1] + v[2] + v[3]) / 4 > th;
        for (int k = 0; k < 4; ++k) if (typ[k] == 1) {
            int j = -1;
            if (!centre_in) { for (int s2 = 1; s2 < 4; ++s2) { int q = (k - s2 + 4) & 3; if (typ[q] == 2) { j = q; break; } } }
            else { for (int s2 = 1; s2 < 4; ++s2) { int q = (k + s2) & 3; if (typ[q] == 2) { j = q; break; } } }
            if (j >= 0) nxt[eid[k]] = eid[j];
        }
    }
    std::vector<std::vector<V>> loops; std::vector<double> areas;
    for (size_t s0 = 0; s0 < nxt.size(); ++s0) if (nxt[s0] >= 0) {
        std::vector<V> loop; long cur = (long)s0;
        for (int guard = 0; guard < 10000000 && cur >= 0 && nxt[cur] >= 0; ++guard) { loop.push_back(pt[cur]); long n2 = nxt[cur]; nxt[cur] = -1; cur = n2; if (cur == (long)s0) break; }
        if (loop.size() < 3) continue;
        double a = 0; for (size_t k = 0; k < loop.size(); ++k) a += cross(loop[k], loop[(k + 1) % loop.size()]);
        loops.push_back(loop); areas.push_back(a);
    }
    if (loops.empty()) return loops;
    size_t big = 0; for (size_t k = 1; k < loops.size(); ++k) if (std::fabs(areas[k]) > std::fabs(areas[big])) big = k;
    double sgn = areas[big] > 0 ? 1 : -1;
    std::vector<std::vector<V>> out, hl;
    for (size_t k = 0; k < loops.size(); ++k) {
        bool hole = areas[k] * sgn <= 0;
        if (hole && !holes) continue;
        std::vector<V> L = loops[k]; if (sgn < 0) std::reverse(L.begin(), L.end());
        std::vector<V> s2 = simplify_loop(L, tol);
        if (s2.size() >= 3) (hole ? hl : out).push_back(s2);
    }
    if (holes) {
        holes->assign(out.size(), {});
        for (auto &H : hl) { int best = -1; double ba = 1e300;
            for (size_t k = 0; k < out.size(); ++k) { double a = std::fabs(loop_area(out[k])); if (a < ba && in_loop(out[k], H[0])) { ba = a; best = (int)k; } }
            if (best >= 0) (*holes)[best].push_back(H); }
    }
    return out;
}

double pair_clr(const PowerIn &in, int a, int b) {
    double c = in.clr;
    if (a >= 0 && a < (int)in.net_clr.size()) c = std::max(c, in.net_clr[a]);
    if (b >= 0 && b < (int)in.net_clr.size()) c = std::max(c, in.net_clr[b]);
    return c;
}

// a hole on the power layer: another net's via or through-hole pad, a non-plated hole (net -3)
struct Hole { V c; double r; int net; int pad = -1; };   // (pad: a through-hole pad's index)

// ---- polygon booleans on simple loops (union, outline less holes), by the arrangement of their edges: every edge
// split where it meets another loop's, the pieces kept by which side of the other loops they lie on, and chained
typedef std::vector<V> Loop;
const double PEPS = 1e-9;   // mm: points this close are one; an edge this near another runs along it
Box loop_box(const Loop &L) { Box b; for (V p : L) b.add(p); return b; }
Loop ccw(Loop L) {   // consecutive repeats dropped, counter-clockwise
    Loop o; for (V p : L) if (o.empty() || dist(o.back(), p) > PEPS) o.push_back(p);
    while (o.size() > 1 && dist(o.front(), o.back()) <= PEPS) o.pop_back();
    if (loop_area(o) < 0) std::reverse(o.begin(), o.end());
    return o;
}
bool loops_meet(const Loop &A, const Box &ba, const Loop &B, const Box &bb) {   // their edges touch or cross
    if (!ba.grown(PEPS).meets(bb)) return false;
    for (size_t i = 0; i < A.size(); ++i) { V a = A[i], b = A[(i + 1) % A.size()]; Box e; e.add(a); e.add(b); if (!e.grown(PEPS).meets(bb)) continue;
        for (size_t j = 0; j < B.size(); ++j) { V c = B[j], d = B[(j + 1) % B.size()];
            if (std::max(c.x, d.x) < e.x0 - PEPS || std::min(c.x, d.x) > e.x1 + PEPS || std::max(c.y, d.y) < e.y0 - PEPS || std::min(c.y, d.y) > e.y1 + PEPS) continue;
            if (d_seg_seg(a, b, c, d) <= PEPS) return true; } }
    return false;
}
struct Piece { V a, b; int loop; };
// every loop's edges split where another loop's edge meets them (crossing, touching or running along)
std::vector<Piece> split_edges(const std::vector<Loop> &Ls) {
    struct E { V a, b; int loop; Box bb; std::vector<double> t; };
    std::vector<E> es;
    for (size_t i = 0; i < Ls.size(); ++i) for (size_t k = 0; k < Ls[i].size(); ++k) { E e; e.a = Ls[i][k]; e.b = Ls[i][(k + 1) % Ls[i].size()]; e.loop = (int)i; e.bb.add(e.a); e.bb.add(e.b); e.bb = e.bb.grown(PEPS); es.push_back(e); }
    std::vector<size_t> ord(es.size()); for (size_t k = 0; k < ord.size(); ++k) ord[k] = k;
    std::sort(ord.begin(), ord.end(), [&](size_t p, size_t q) { return es[p].bb.x0 < es[q].bb.x0 || (es[p].bb.x0 == es[q].bb.x0 && p < q); });
    auto on = [&](E &e, V p) { V r = e.b - e.a; double rr = dot(r, r); if (rr <= 0) return; double t = dot(p - e.a, r) / rr;
        if (t > 0 && t < 1 && d_pt_seg(p, e.a, e.b) <= PEPS) e.t.push_back(t); };
    for (size_t x = 0; x < ord.size(); ++x) { E &e = es[ord[x]];
        for (size_t y = x + 1; y < ord.size(); ++y) { E &f = es[ord[y]]; if (f.bb.x0 > e.bb.x1) break;
            if (f.loop == e.loop || !e.bb.meets(f.bb)) continue;
            V r = e.b - e.a, s = f.b - f.a; double den = cross(r, s), lr = norm(r), ls = norm(s);
            if (lr <= 0 || ls <= 0) continue;
            if (std::fabs(den) > 1e-12 * lr * ls) {
                double t = cross(f.a - e.a, s) / den, u = cross(f.a - e.a, r) / den;
                if (t > -PEPS / lr && t < 1 + PEPS / lr && u > -PEPS / ls && u < 1 + PEPS / ls) {
                    if (t > 0 && t < 1) e.t.push_back(t);
                    if (u > 0 && u < 1) f.t.push_back(u);
                }
            }
            on(e, f.a); on(e, f.b); on(f, e.a); on(f, e.b);   // (a vertex on the other edge, or edges along each other)
        } }
    std::vector<Piece> out;
    for (auto &e : es) { std::sort(e.t.begin(), e.t.end()); V r = e.b - e.a;
        V p = e.a; for (double t : e.t) { V q = e.a + r * t; if (dist(p, q) > PEPS && dist(q, e.b) > PEPS) { out.push_back({p, q, e.loop}); p = q; } }
        if (dist(p, e.b) > PEPS) out.push_back({p, e.b, e.loop}); }
    return out;
}
// where a point lies against a loop: 1 inside, 0 outside, 2 on an edge going the same way as dir, -2 the other way
int side_of(const Loop &L, const Box &bb, V m, V dir) {
    if (!bb.grown(PEPS).meets([&] { Box b; b.add(m); return b; }())) return 0;
    for (size_t k = 0; k < L.size(); ++k) { V a = L[k], b = L[(k + 1) % L.size()]; if (d_pt_seg(m, a, b) <= PEPS) return dot(b - a, dir) > 0 ? 2 : -2; }
    return in_loop(L, m) ? 1 : 0;
}
// the kept pieces chained into loops (at a vertex with more than one way on, the one turning furthest left: loops
// that only touch stay apart); false when a chain does not close
bool chain(const std::vector<Piece> &ps, std::vector<Loop> &loops) {
    std::vector<V> vs; std::map<std::pair<long long, long long>, std::vector<int>> hash;
    auto vid = [&](V p) { const double C = 1e-6; long long ix = (long long)std::floor(p.x / C), iy = (long long)std::floor(p.y / C);
        for (long long dy = -1; dy <= 1; ++dy) for (long long dx = -1; dx <= 1; ++dx) { auto it = hash.find({ix + dx, iy + dy}); if (it == hash.end()) continue;
            for (int k : it->second) if (dist(vs[k], p) <= 10 * PEPS) return k; }
        vs.push_back(p); hash[{ix, iy}].push_back((int)vs.size() - 1); return (int)vs.size() - 1; };
    std::vector<int> va(ps.size()), vb(ps.size()); std::vector<std::vector<int>> outs;
    for (size_t k = 0; k < ps.size(); ++k) { va[k] = vid(ps[k].a); vb[k] = vid(ps[k].b); }
    outs.assign(vs.size(), {}); for (size_t k = 0; k < ps.size(); ++k) if (va[k] != vb[k]) outs[va[k]].push_back((int)k);
    std::vector<char> used(ps.size(), 0); bool ok = true;
    for (size_t s0 = 0; s0 < ps.size(); ++s0) { if (used[s0] || va[s0] == vb[s0]) continue;
        Loop L; int cur = (int)s0; bool closed = false;
        for (size_t guard = 0; guard <= ps.size(); ++guard) {
            used[cur] = 1; L.push_back(vs[va[cur]]); int v = vb[cur];
            if (v == va[s0]) { closed = true; break; }
            int best = -1; double ba = -1e9; V din = vs[vb[cur]] - vs[va[cur]];
            for (int n : outs[v]) if (!used[n]) { V d = vs[vb[n]] - vs[va[n]]; double a = dm::atan2(cross(din, d), dot(din, d)); if (a > ba) { ba = a; best = n; } }
            if (best < 0) break;
            cur = best;
        }
        if (!closed) { ok = false; continue; }
        // straight runs (an edge split where nothing was kept from the other loop) back to one edge
        Loop o; for (size_t k = 0; k < L.size(); ++k) { V a = o.empty() ? L[(k + L.size() - 1) % L.size()] : o.back(), b = L[k], c = L[(k + 1) % L.size()];
            if (d_pt_seg(b, a, c) <= PEPS && dot(b - a, c - b) > 0) continue; o.push_back(b); }
        if (o.size() >= 3) loops.push_back(o);
    }
    return ok;
}
// one group of loops that meet: their union's outer loops
bool union_group(const std::vector<Loop> &Ls, std::vector<Loop> &out) {
    std::vector<Box> bb; for (auto &L : Ls) bb.push_back(loop_box(L));
    std::vector<Piece> keep;
    for (auto &p : split_edges(Ls)) { V m = (p.a + p.b) * 0.5, dir = p.b - p.a; bool k = true;
        for (size_t j = 0; j < Ls.size() && k; ++j) { if ((int)j == p.loop) continue; int s = side_of(Ls[j], bb[j], m, dir);
            if (s == 1 || s == -2 || (s == 2 && (int)j < p.loop)) k = false; }   // (along another the same way: one of them kept)
        if (k) keep.push_back(p); }
    std::vector<Loop> res; bool ok = chain(keep, res);
    for (auto &L : res) if (loop_area(L) > 1e-9) out.push_back(L);
    return ok;
}
// a loop less holes that cross it: its pieces' outer loops (and holes the cut left inside them, clockwise)
bool cut_loop(const Loop &A, const std::vector<Loop> &Hs, std::vector<Loop> &out) {
    std::vector<Loop> Ls; Ls.push_back(A); for (auto &H : Hs) Ls.push_back(H);
    std::vector<Box> bb; for (auto &L : Ls) bb.push_back(loop_box(L));
    std::vector<Piece> keep;
    for (auto &p : split_edges(Ls)) { V m = (p.a + p.b) * 0.5, dir = p.b - p.a;
        if (p.loop == 0) { bool k = true; for (size_t j = 1; j < Ls.size() && k; ++j) { int s = side_of(Ls[j], bb[j], m, dir); if (s == 1 || s == 2) k = false; } if (k) keep.push_back(p); }
        else { int s = side_of(A, bb[0], m, dir); bool k = s == 1;
            for (size_t j = 1; j < Ls.size() && k; ++j) if ((int)j != p.loop) { int s2 = side_of(Ls[j], bb[j], m, dir); if (s2 != 0) k = false; }
            if (k) keep.push_back({p.b, p.a, p.loop}); } }
    std::vector<Loop> res; bool ok = chain(keep, res);
    for (auto &L : res) if (std::fabs(loop_area(L)) > 1e-9) out.push_back(L);
    return ok;
}

}  // namespace

std::vector<std::vector<V>> loops_union(const std::vector<std::vector<V>> &loops, bool *okp) {
    std::vector<Loop> Ls; for (auto &L : loops) { Loop c = ccw(L); if (c.size() >= 3) Ls.push_back(c); }
    const size_t n = Ls.size(); std::vector<Box> bb(n); for (size_t i = 0; i < n; ++i) bb[i] = loop_box(Ls[i]);
    std::vector<int> par(n); for (size_t i = 0; i < n; ++i) par[i] = (int)i;
    auto find = [&](int i) { while (par[i] != i) { par[i] = par[par[i]]; i = par[i]; } return i; };
    for (size_t i = 0; i < n; ++i) for (size_t j = i + 1; j < n; ++j) {
        if (!bb[i].grown(PEPS).meets(bb[j]) || find((int)i) == find((int)j)) continue;
        if (loops_meet(Ls[i], bb[i], Ls[j], bb[j]) || in_loop(Ls[i], Ls[j][0]) || in_loop(Ls[j], Ls[i][0])) par[find((int)i)] = find((int)j);
    }
    std::vector<std::vector<V>> out; bool ok = true; std::vector<char> done(n, 0);
    for (size_t i = 0; i < n; ++i) { if (done[i]) continue; int r = find((int)i);
        std::vector<Loop> grp; for (size_t j = i; j < n; ++j) if (!done[j] && find((int)j) == r) { grp.push_back(Ls[j]); done[j] = 1; }
        if (grp.size() == 1) { out.push_back(grp[0]); continue; }
        std::vector<Loop> u; if (union_group(grp, u) && !u.empty()) { for (auto &L : u) out.push_back(L); }
        else { ok = false; for (auto &L : grp) out.push_back(L); } }
    if (okp) *okp = ok;
    return out;
}

bool clean_zone(std::vector<std::vector<V>> &outline, std::vector<std::vector<std::vector<V>>> &holes) {
    std::vector<Loop> all; for (auto &hs : holes) for (auto &H : hs) all.push_back(H);
    bool ok = true;
    std::vector<Loop> U = loops_union(all, &ok);
    std::vector<Box> ub; for (auto &H : U) ub.push_back(loop_box(H));
    std::vector<char> crossed(U.size(), 0);
    std::vector<Loop> outs, inner;
    for (auto &L0 : outline) { Loop L = ccw(L0); if (L.size() < 3) continue; Box lb = loop_box(L);
        std::vector<Loop> cut; bool covered = false;
        for (size_t k = 0; k < U.size(); ++k) {
            if (loops_meet(L, lb, U[k], ub[k])) { cut.push_back(U[k]); crossed[k] = 1; }
            else if (ub[k].meets(lb) && in_loop(U[k], L[0])) covered = true;   // (a hole over the whole outline)
        }
        if (cut.empty()) { if (!covered) outs.push_back(L); continue; }
        std::vector<Loop> pc; if (!cut_loop(L, cut, pc)) { ok = false; outs.push_back(L); for (auto &H : cut) inner.push_back(H); continue; }
        for (auto &P : pc) { if (loop_area(P) > 0) outs.push_back(P); else { Loop H = P; std::reverse(H.begin(), H.end()); inner.push_back(H); } }
    }
    for (size_t k = 0; k < U.size(); ++k) if (!crossed[k]) inner.push_back(U[k]);
    std::vector<std::vector<Loop>> hs(outs.size());
    std::vector<double> oa(outs.size()); for (size_t i = 0; i < outs.size(); ++i) oa[i] = loop_area(outs[i]);
    for (auto &H : inner) { int best = -1; for (size_t i = 0; i < outs.size(); ++i) if (in_loop(outs[i], H[0]) && (best < 0 || oa[i] < oa[best])) best = (int)i;
        if (best >= 0) hs[best].push_back(H); }
    outline = outs; holes = hs;
    return ok;
}


int PowerPrep::cell(V q) const { long ix = (long)std::floor((q.x - x0) / h + 0.5), iy = (long)std::floor((q.y - y0) / h + 0.5); if (ix < 0 || iy < 0 || ix >= nx || iy >= ny) return -1; return (int)(iy * nx + ix); }
bool PowerPrep::via_ok(V q, int net) const {
    if (keep.empty()) return true;
    int c = cell(q); if (c < 0) return true;
    bool plane = net == bg_id; for (int r : rail_id) if (r == net) plane = true;
    uint32_t m = plane ? keep_plane[c] : keep[c]; if (!m) return true;
    for (size_t i = 0; i < rail_id.size(); ++i) if (rail_id[i] == net) m &= ~(1u << i);
    return m == 0;
}

// ============================================================================================ before routing
PowerPrep power_prepare(const Board &bd, const PowerIn &in) {
    double t0 = now_s();
    PowerPrep P; G2 g = make_grid(bd.box, in.res, 1.2e6);
    P.x0 = g.x0; P.y0 = g.y0; P.h = g.h; P.nx = g.nx; P.ny = g.ny;
    if (in.rails.empty()) { P.secs = now_s() - t0; return P; }
    const size_t N = g.N();
    auto inside = inside_mask(bd, g, in.edge);
    auto nid = [&](const std::string &n) { auto it = bd.net_id.find(n); return it == bd.net_id.end() ? -1 : it->second; };
    const int bg = nid(in.bg);
    // holes known before routing: through-hole pads (their net) and non-plated holes
    std::vector<int> hnet(N, -1);
    auto mark = [&](size_t c, int net) { if (hnet[c] == -1) hnet[c] = net; else if (hnet[c] != net) hnet[c] = -2; };
    for (auto &p : bd.pads) if (p.tht) { int n = p.net == bd.nc_net ? -3 : p.net; double r = std::max(p.w, p.h) / 2 + pair_clr(in, n, -1); paint_disk(g, p.c(), r, [&](size_t c) { mark(c, n); }); }
    for (size_t i = 0; i < bd.hole_at.size(); ++i) paint_disk(g, bd.hole_at[i], bd.hole_d[i] / 2 + std::max(in.hole_clr, in.clr), [&](size_t c) { mark(c, -3); });
    // other nets' surface pads: a corridor under them would push their vias away (a little dearer)
    std::vector<int> smd(N, -1);
    for (auto &p : bd.pads) if (!p.tht && p.net >= 0) paint_disk(g, p.c(), std::max(p.w, p.h) / 2 + 0.5, [&](size_t c) { if (smd[c] == -1) smd[c] = p.net; else if (smd[c] != p.net) smd[c] = -2; });

    struct R { std::string name; int net; double w, hw; bool isbg; std::vector<std::vector<int>> terms; std::vector<char> seed; std::vector<std::string> tname; };
    std::vector<std::pair<std::string, double>> active = in.rails;
    std::vector<char> fp_final_ok;
    for (int attempt = 0; attempt < (int)in.rails.size() + 1; ++attempt) {
        std::vector<R> rs;
        for (auto &[nm, w] : active) { R r; r.name = nm; r.net = nid(nm); r.w = w; r.hw = std::max(w, in.neck) / 2; r.isbg = false; rs.push_back(r); }
        if (bg >= 0) { R r; r.name = in.bg; r.net = bg; r.w = std::max(in.bg_width, in.neck); r.hw = r.w / 2; r.isbg = true; rs.push_back(r); }
        const int K = (int)rs.size();
        for (auto &r : rs) {
            r.seed.assign(N, 0);
            if (r.net < 0) continue;
            for (int pi : bd.byn[r.net]) { const Pad &p = bd.pads[pi];
                double rad = p.tht ? std::max(r.hw, std::min(p.w, p.h) / 2) : std::max(0.2, std::min(r.hw, std::min(p.w, p.h) / 2));
                std::vector<int> t; paint_disk(g, p.c(), rad, [&](size_t c) { t.push_back((int)c); r.seed[c] = 1; });
                if (t.empty()) { long c = g.cell(p.c()); if (c >= 0) { t.push_back((int)c); r.seed[c] = 1; } }
                r.terms.push_back(t); r.tname.push_back(p.ref + "." + p.num); }
        }
        // the hard obstacles per rail: outside, holes of other nets, other region rails' pads with their clearance
        std::vector<std::vector<float>> eh(K); std::vector<std::vector<char>> pass(K);
        for (int i = 0; i < K; ++i) {
            std::vector<char> hard(N, 0);
            for (size_t c = 0; c < N; ++c) hard[c] = !inside[c] || (hnet[c] != -1 && hnet[c] != rs[i].net);
            for (int j = 0; j < K; ++j) if (j != i && !rs[j].isbg && rs[j].net >= 0)
                for (int pi : bd.byn[rs[j].net]) { const Pad &p = bd.pads[pi]; double rad = std::max(p.w, p.h) / 2 + pair_clr(in, rs[i].net, rs[j].net); paint_disk(g, p.c(), rad, [&](size_t c) { hard[c] = 1; }); }
            for (size_t c = 0; c < N; ++c) if (rs[i].seed[c]) hard[c] = 0;
            eh[i] = edt_mm(hard, g);
            pass[i].assign(N, 0); for (size_t c = 0; c < N; ++c) pass[i][c] = rs[i].seed[c] || (!hard[c] && eh[i][c] >= in.neck / 2);
        }
        std::vector<std::vector<char>> fp(K); std::vector<std::vector<int>> path(K);
        for (int i = 0; i < K; ++i) fp[i] = rs[i].seed;
        std::vector<float> hist(N, 0);
        auto paint_path = [&](int i) {
            fp[i] = rs[i].seed;
            for (int c : path[i]) { double r = std::max(g.h * 1.01, eh[i][c] >= rs[i].hw ? rs[i].hw : in.neck / 2); paint_disk(g, g.at(c), r, [&](size_t q) { if (pass[i][q]) fp[i][q] = 1; }); }
        };
        auto others_d = [&](int i) { std::vector<char> o(N, 0); for (int j = 0; j < K; ++j) if (j != i) for (size_t c = 0; c < N; ++c) if (fp[j][c]) o[c] = 1; return edt_mm(o, g); };
        int fail_rail = -1; std::string fail_why; bool ok = false; std::vector<int> conflict(K, 0); std::vector<std::set<int>> cwith(K);
        const int ROUNDS = 10;
        for (int round = 0; round < ROUNDS && fail_rail < 0; ++round) {
            P.rounds = round + 1;
            double pres = 0.5 * (double)(1 << std::min(round, 12));
            for (int i = 0; i < K && fail_rail < 0; ++i) {
                if (rs[i].net < 0 || rs[i].terms.size() < 2) { paint_path(i); continue; }
                auto dO = others_d(i); double need = rs[i].hw + in.clr + g.h;
                auto cost = [&](int c) -> int64_t {
                    if (!pass[i][c]) return -1;
                    double m = 1.0 + hist[c];
                    if (!rs[i].seed[c] && eh[i][c] < rs[i].hw) m *= 3;
                    if (dO[c] < need) m += pres * (1.0 + hist[c]) * 8;
                    if (!rs[i].isbg && smd[c] >= 0 && smd[c] != rs[i].net) m += 1.0;
                    return (int64_t)std::llround(m * 16);
                };
                std::vector<int> un; path[i] = steiner(g, rs[i].terms, cost, un);
                if (!un.empty() && !rs[i].isbg) {
                    fail_rail = i; fail_why = "its pad " + rs[i].tname[un[0]] + " cannot be reached on the power layer at its least width (" + std::to_string(in.neck).substr(0, 4) + " mm): walled in by through-hole pads, holes or other rails' pads";
                }
                paint_path(i);
            }
            if (fail_rail >= 0) break;
            bool any = false; std::fill(conflict.begin(), conflict.end(), 0); for (auto &s : cwith) s.clear();
            for (int i = 0; i < K; ++i) {
                auto dO = others_d(i);
                for (size_t c = 0; c < N; ++c) if (fp[i][c] && dO[c] < in.clr + g.h - 1e-9) {
                    hist[c] += 1; conflict[i] += 1; any = true;
                    if (cwith[i].size() < 4) { int rr = (int)std::ceil((in.clr + g.h) / g.h) + 1; int x = (int)(c % g.nx), y = (int)(c / g.nx);
                        for (int j = 0; j < K; ++j) if (j != i && !cwith[i].count(j)) { bool hit = false;
                            for (int dy = -rr; dy <= rr && !hit; ++dy) for (int dx = -rr; dx <= rr && !hit; ++dx) { int xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= g.nx || yy >= g.ny) continue; if (fp[j][(size_t)yy * g.nx + xx]) hit = true; }
                            if (hit) cwith[i].insert(j); } }
                }
            }
            if (!any) { ok = true; break; }
        }
        if (ok) {
            P.rails.clear(); P.width.clear(); P.core.assign(N, -1); P.keep.assign(N, 0); P.keep_plane.assign(N, 0);
            const double tol = 0.6 * g.h; const int gapc = (int)std::ceil((in.clr + 2 * tol) / g.h - 1e-9) + 1;
            const double Rp = std::max(in.via_d / 2 + gapc * g.h, in.via_d / 2 + in.clr + in.min_width + g.h / 2 + tol) + g.h / 2;   // (as power_finish keeps them)
            for (int i = 0; i < K; ++i) if (rs[i].isbg) P.bgcore = fp[i];
            for (int i = 0; i < K; ++i) if (!rs[i].isbg) {
                int bit = (int)P.rails.size(); if (bit >= 32) break;
                P.rails.push_back(rs[i].name); P.width.push_back(rs[i].w);
                // the core other nets' vias keep clear of: the corridors at the least width, and the pads
                std::vector<char> core = rs[i].seed;
                for (int c : path[i]) paint_disk(g, g.at(c), in.neck / 2, [&](size_t q) { if (pass[i][q]) core[q] = 1; });
                for (size_t c = 0; c < N; ++c) if (fp[i][c] && P.core[c] < 0) P.core[c] = (int16_t)bit;
                auto d = edt_mm(core, g); double R = in.via_d / 2 + in.clr + g.h / 2;
                for (size_t c = 0; c < N; ++c) { if (d[c] < R) P.keep[c] |= 1u << bit; if (d[c] < Rp) P.keep_plane[c] |= 1u << bit; }
            }
            break;
        }
        // a rail to tracks: the one that cannot be reached, else the least of those still crossing another
        int drop = fail_rail; std::string why = fail_why;
        if (drop < 0) {
            double best = 1e300;
            for (int i = 0; i < K; ++i) if (!rs[i].isbg && conflict[i] > 0) { double sc = rs[i].w * (1.0 + (double)rs[i].terms.size()); if (sc < best) { best = sc; drop = i; } }
            if (drop < 0) for (int i = 0; i < K; ++i) if (!rs[i].isbg) { drop = i; break; }
            std::string w; for (int j : cwith[drop]) w += (w.empty() ? "" : ", ") + rs[j].name;
            why = "its corridors and " + (w.empty() ? std::string("another rail's") : w + "'s") + " cannot all be laid on the power layer apart (negotiated " + std::to_string(ROUNDS) + " rounds)";
        }
        P.fallback.push_back({rs[drop].name, why});
        std::vector<std::pair<std::string, double>> keep; for (auto &a : active) if (a.first != rs[drop].name) keep.push_back(a);
        active = keep;
        if (active.empty()) { P.rails.clear(); P.keep.clear(); P.core.clear(); break; }
    }
    P.secs = now_s() - t0;
    return P;
}

// ============================================================================================ after routing
namespace {
struct Item { int lay; Shape s; Box bb; int pad; int via; };   // a pad (index), a via (index into vias) or a track
// joined groups of a net: its pads, tracks and vias by geometry, and each via / through-hole pad joined to the plane
// component comp_of gives (-1: none)
template <class FV, class FP> void groups(const Board &bd, const Plan &pl, int net, double via_d, FV comp_of_via, FP comp_of_pad, int &pads, int &unjoined, int &pieces) {
    const std::string &nm = bd.net_names[net]; std::vector<Item> it;
    for (int pi : bd.byn[net]) { const Pad &p = bd.pads[pi]; it.push_back({bd.pad_bits(p), p.shape, p.shape.bb, pi, -1}); }
    std::vector<V> vias;
    for (auto &n : pl.nets) if (n.name == nm) {
        for (auto &t : n.tracks) { if (t.layer < 0 || t.layer >= NLAYERS) continue; Shape sh = Shape::track(t.path, t.width / 2); it.push_back({bd.bit(t.layer), sh, sh.bb, -1, -1}); }
        for (auto &v : n.vias) { Shape sh = Shape::disk(v.at, via_d / 2); it.push_back({7, sh, sh.bb, -1, (int)vias.size()}); vias.push_back(v.at); }
    }
    int n = (int)it.size(); std::vector<int> par(n + 4096); for (size_t i = 0; i < par.size(); ++i) par[i] = (int)i;
    auto find = [&](int i) { while (par[i] != i) { par[i] = par[par[i]]; i = par[i]; } return i; };
    for (int i = 0; i < n; ++i) for (int j = i + 1; j < n; ++j) {
        if (!(it[i].lay & it[j].lay) || !it[i].bb.grown(1e-3).meets(it[j].bb) || find(i) == find(j)) continue;
        if (d_shape(it[i].s, it[j].s) <= 1e-3) par[find(i)] = find(j);
    }
    std::map<int, int> pnode;   // plane component -> node
    auto plane = [&](int comp) { auto f = pnode.find(comp); if (f != pnode.end()) return f->second; int k = n + (int)pnode.size(); if (k >= (int)par.size()) { par.push_back(k); } pnode[comp] = k; return k; };
    for (int i = 0; i < n; ++i) {
        int comp = -1;
        if (it[i].via >= 0) comp = comp_of_via(vias[it[i].via]);
        else if (it[i].pad >= 0 && bd.pads[it[i].pad].tht) comp = comp_of_pad(bd.pads[it[i].pad]);
        if (comp >= 0) { int k = plane(comp); par[find(i)] = find(k); }
    }
    std::map<int, int> cnt; pads = 0;
    for (int i = 0; i < n; ++i) if (it[i].pad >= 0) { cnt[find(i)] += 1; ++pads; }
    int big = 0; for (auto &[r, c] : cnt) big = std::max(big, c);
    unjoined = pads - big; pieces = (int)cnt.size();
}
}  // namespace

PowerOut power_finish(const Board &bd, const PowerPrep &prep, const PowerIn &in, const Plan &pl) {
    double t0 = now_s(); PowerOut out;
    auto nid = [&](const std::string &n) { auto it = bd.net_id.find(n); return it == bd.net_id.end() ? -1 : it->second; };
    const int bg = nid(in.bg); const int K = (int)prep.rails.size();
    std::vector<int> rid(K); for (int i = 0; i < K; ++i) rid[i] = nid(prep.rails[i]);
    // every hole of the layer: vias (by net), through-hole pads, non-plated holes
    std::vector<Hole> holes; std::map<int, std::vector<V>> vias_of;
    for (auto &n : pl.nets) { int net = nid(n.name); for (auto &v : n.vias) { holes.push_back({v.at, in.via_d / 2, net}); vias_of[net].push_back(v.at); } }
    for (auto &p : bd.pads) if (p.tht) holes.push_back({p.c(), std::max(p.w, p.h) / 2, p.net == bd.nc_net ? -3 : p.net, (int)(&p - &bd.pads[0])});
    for (size_t i = 0; i < bd.hole_at.size(); ++i) holes.push_back({bd.hole_at[i], bd.hole_d[i] / 2 - in.clr + std::max(in.hole_clr, in.clr), -3});

    // ---- the regions on the planning grid
    G2 g; g.x0 = prep.x0; g.y0 = prep.y0; g.h = prep.h; g.nx = prep.nx; g.ny = prep.ny; const size_t N = g.N();
    auto inside = inside_mask(bd, g, in.edge);
    const double tol = 0.6 * g.h;
    const int gapc = (int)std::ceil((in.clr + 2 * tol) / g.h - 1e-9) + 1;   // least centre distance (cells) between two regions' cells
    std::vector<int> hnet(N, -1);
    for (auto &H : holes) { double r = H.r + pair_clr(in, H.net, -1); paint_disk(g, H.c, r, [&](size_t c) { if (hnet[c] == -1) hnet[c] = H.net; else if (hnet[c] != H.net) hnet[c] = -2; }); }
    auto hole_for = [&](size_t c, int net) { return hnet[c] != -1 && hnet[c] != net; };
    // the background's own: a ring round each of its vias and through-hole pads, kept for it (it reaches them)
    std::vector<char> bgprot(N, 0); std::vector<int> bgterm;
    if (bg >= 0) {
        double rr = in.via_d / 2 + in.clr + in.min_width + g.h / 2 + tol;
        for (V q : vias_of[bg]) { paint_disk(g, q, rr, [&](size_t c) { bgprot[c] = 1; }); long c = g.cell(q); if (c >= 0) bgterm.push_back((int)c); }
        for (int pi : bd.byn[bg]) if (bd.pads[pi].tht) { const Pad &p = bd.pads[pi]; paint_disk(g, p.c(), std::max(p.w, p.h) / 2 + in.clr + in.min_width + g.h / 2 + tol, [&](size_t c) { bgprot[c] = 1; }); long c = g.cell(p.c()); if (c >= 0) bgterm.push_back((int)c); }
    }
    std::vector<int> owner(N, -1); std::vector<char> isS(N, 0); std::vector<std::string> note(K);
    const bool dbg = getenv("POWER_DBG") != nullptr;
    const double bridge = std::max(in.bridge, in.min_width);   // the least copper width a plane may join by
    const double gapmm = gapc * g.h - 1e-9;
    // ---- every region's corridors round the real vias, and the background's own corridors (a tree from one of its
    // vias or through-hole pads to every other, at its width where there is room: in.bg_min or its rail's width, and
    // never thinner than a bridge), negotiated together as before routing (rounds, a rising price for overlap, a
    // history), each preferring its core from before routing.  The background's corridors are kept free of every
    // region (with the clearance) in every mode: a region filling the layer cannot cut the background into pieces.
    struct LN { int net = -1; double hw = 0, least = 0; bool isbg = false; std::vector<std::vector<int>> terms; std::vector<std::string> tn;
                std::vector<char> tcell, hard, fp; std::vector<float> eh; std::vector<int> path; };
    std::vector<LN> L(K + 1);
    auto add_term = [&](LN &l, V q, double r, const std::string &name) {
        std::vector<int> t; paint_disk(g, q, r, [&](size_t c) { t.push_back((int)c); l.tcell[c] = 1; });
        if (t.empty()) { long c = g.cell(q); if (c >= 0) { t.push_back((int)c); l.tcell[c] = 1; } }
        l.terms.push_back(t); l.tn.push_back(name); };
    for (int j = 0; j <= K; ++j) {
        LN &l = L[j]; l.isbg = j == K; l.net = l.isbg ? bg : rid[j]; if (l.net < 0) continue;
        l.hw = l.isbg ? std::max(in.bg_width, in.bg_min) / 2 : std::max(prep.width[j], in.neck) / 2;
        // the least half-width a corridor keeps from the holes' cells: a bridge's (a margin over the zones' least width, so
        // the fill's post-knock-out prune cannot cut it), plus a quarter cell for the grid
        l.least = (l.isbg ? bridge : std::max(in.neck, bridge)) / 2 + g.h / 4;
        l.tcell.assign(N, 0); l.hard.assign(N, 0); l.fp.assign(N, 0);
        for (size_t c = 0; c < N; ++c) l.hard[c] = !inside[c] || hole_for(c, l.net) || (!l.isbg && bgprot[c]);
        l.eh = edt_mm(l.hard, g);
        for (V q : vias_of[l.net]) { char b[64]; snprintf(b, sizeof b, "its via at (%.2f, %.2f)", q.x, q.y); add_term(l, q, in.via_d / 2, b); }
        for (int pi : bd.byn[l.net]) if (bd.pads[pi].tht) { const Pad &p = bd.pads[pi]; add_term(l, p.c(), std::min(p.w, p.h) / 2, p.ref + "." + p.num); }
    }
    auto radius = [&](const LN &l, int c) { double r = l.eh[c] >= l.hw ? l.hw : std::max(l.least, (double)l.eh[c]);
        if (l.tcell[c]) r = std::max(r, l.isbg ? in.via_d / 2 : in.neck / 2); return std::max(r, g.h * 1.01); };   // (three cells across at least: the outline's blur keeps it)
    // a pour wraps each of its vias a bridge wide all round (a via's ring standing out of the pour's edge would make a neck)
    std::vector<std::vector<V>> own_vias(K + 1); for (int j = 0; j <= K; ++j) if (L[j].net >= 0) own_vias[j] = vias_of[L[j].net];
    auto paint_fp = [&](LN &l) { std::fill(l.fp.begin(), l.fp.end(), 0); for (auto &t : l.terms) for (int c : t) l.fp[c] = 1;
        for (V q : own_vias[&l - &L[0]]) paint_disk(g, q, in.via_d / 2 + bridge / 2 + g.h / 2, [&](size_t c) { if (!l.hard[c]) l.fp[c] = 1; });
        for (int c : l.path) paint_disk(g, g.at(c), radius(l, c), [&](size_t q) { if (l.tcell[q] || !l.hard[q]) l.fp[q] = 1; }); };
    auto others = [&](int j) { std::vector<char> o(N, 0); for (int k = 0; k <= K; ++k) if (k != j && L[k].net >= 0 && !L[k].fp.empty()) for (size_t c = 0; c < N; ++c) if (L[k].fp[c]) o[c] = 1; return edt_mm(o, g); };
    std::vector<float> hist(N, 0); std::vector<std::vector<int>> unr(K + 1);
    auto lay = [&](int j, double pres, const std::vector<char> *wall) {
        LN &l = L[j]; if (l.net < 0 || l.terms.size() < 2) { if (l.net >= 0) paint_fp(l); return; }
        auto dO = others(j); const double need = l.hw + gapmm;
        auto cost = [&](int c) -> int64_t {
            if (!l.tcell[c] && (l.hard[c] || l.eh[c] < l.least || (wall && (*wall)[c]))) return -1;
            bool core = l.isbg ? (!prep.bgcore.empty() && prep.bgcore[c]) : (!prep.core.empty() && prep.core[c] == j);
            double m = core ? 1.0 : l.isbg ? 1.5 : 2.5;
            if (!l.tcell[c] && l.eh[c] < l.hw) m *= 3;
            if (dO[c] < need) m += pres * (1.0 + hist[c]) * 8;
            return (int64_t)std::llround(m * 16); };
        l.path = steiner(g, l.terms, cost, unr[j]); paint_fp(l); };
    // rounds as before routing; when they do not part (a via of the background's walled in by two regions' corridors that
    // must cross it), the background keeps its corridors and the regions negotiate round them
    int lay_rounds = 0; bool clean = false, bgfirst = false; std::vector<char> wall;
    for (int round = 0; round < 16 && !clean; ++round) {
        if (round == 8) { if (bg < 0 || L[K].terms.size() < 2) break;
            bgfirst = true; wall.assign(N, 0); auto d = edt_mm(L[K].fp, g); for (size_t c = 0; c < N; ++c) wall[c] = d[c] < gapmm; }
        lay_rounds = round + 1; double pres = 0.5 * (double)(1 << (round % 8));
        for (int j = 0; j <= K; ++j) { if (bgfirst && j == K) continue; lay(j, pres, bgfirst ? &wall : nullptr); }
        clean = true;
        for (int j = 0; j <= K; ++j) { if (L[j].net < 0) continue; auto dO = others(j);
            int nc = 0; V at;
            for (size_t c = 0; c < N; ++c) if (L[j].fp[c] && !L[j].tcell[c] && dO[c] < gapmm) { hist[c] += 1; clean = false; if (!nc++) at = g.at(c); }
            if (dbg && nc) fprintf(stderr, "  round %d: %s %d cells near another's, first at (%.1f, %.1f)\n", round, j == K ? "background" : prep.rails[j].c_str(), nc, at.x, at.y); }
    }
    if (!clean) {   // still not apart: each region in turn round the background and the regions laid before it
        std::vector<char> w0(N, 0); if (bgfirst) w0 = wall;
        for (int j = 0; j < K; ++j) { if (L[j].net < 0) continue;
            std::vector<char> w = w0; for (int k = 0; k < j; ++k) if (L[k].net >= 0) { auto d = edt_mm(L[k].fp, g); for (size_t c = 0; c < N; ++c) if (d[c] < gapmm) w[c] = 1; }
            lay(j, 0, &w); }
    }
    // a region still cut (one of its vias or pads unreached): lay them in turn again with the cut ones first, round the
    // background, and also with the background last round the regions; the way that leaves the fewest unreached is kept
    { auto score = [&]() { int n = 0; for (int j = 0; j <= K; ++j) if (L[j].net >= 0) n += (int)unr[j].size(); return n; };
      bool cut = false; for (int j = 0; j < K; ++j) if (L[j].net >= 0 && !unr[j].empty()) cut = true;
      if (cut) {
          std::vector<int> ord; for (int j = 0; j < K; ++j) if (L[j].net >= 0 && !unr[j].empty()) ord.push_back(j);
          for (int j = 0; j < K; ++j) if (L[j].net >= 0 && unr[j].empty()) ord.push_back(j);
          auto gap_of = [&](const std::vector<char> &fp, std::vector<char> &w) { auto d = edt_mm(fp, g); for (size_t c = 0; c < N; ++c) if (d[c] < gapmm) w[c] = 1; };
          int best = score(); auto bestL = L; auto bestU = unr;
          for (int way = 0; way < 2; ++way) {
              L = bestL; unr = bestU;
              if (way == 1 && (bg < 0 || L[K].terms.size() < 2)) continue;
              if (way == 1) { std::fill(L[K].fp.begin(), L[K].fp.end(), 0); L[K].path.clear(); }
              for (int j : ord) std::fill(L[j].fp.begin(), L[j].fp.end(), 0);
              std::vector<char> w(N, 0); if (way == 0 && bg >= 0 && L[K].net >= 0) gap_of(L[K].fp, w);
              for (int j : ord) { lay(j, 0, &w); gap_of(L[j].fp, w); }
              if (way == 1) lay(K, 0, &w);
              int sc = score(); if (dbg) fprintf(stderr, "power relaid (%s): %d unreached, was %d\n", way ? "background last" : "cut regions first", sc, best);
              if (sc < best) { best = sc; bestL = L; bestU = unr; }
          }
          L = bestL; unr = bestU;
      } }
    if (bg >= 0 && L[K].terms.size() > 1 && !unr[K].empty()) {   // a via the background reaches only thinner than a bridge
        LN &l = L[K]; double keep = l.least; l.least = in.min_width / 2 + g.h / 4;
        std::vector<char> wall(N, 0); for (int j = 0; j < K; ++j) if (L[j].net >= 0) { auto d = edt_mm(L[j].fp, g); for (size_t c = 0; c < N; ++c) if (d[c] < gapmm) wall[c] = 1; }
        lay(K, 0, &wall); l.least = keep;
    }
    // the regions' cells (first come; the gap kept), the background's corridors and the cells kept off them
    std::vector<char> bgcop(N, 0), bgkeep(N, 0); std::string bg_tree_note;
    if (bg >= 0 && L[K].net >= 0) {
        bgcop = L[K].fp; for (size_t c = 0; c < N; ++c) if (L[K].hard[c] && !L[K].tcell[c]) bgcop[c] = 0;
        auto dB = edt_mm(bgcop, g); for (size_t c = 0; c < N; ++c) bgkeep[c] = dB[c] < gapmm;
        if (!unr[K].empty()) { char b[200]; snprintf(b, sizeof b, "the background cannot reach %s%s round the regions' corridors", L[K].tn[unr[K][0]].c_str(), unr[K].size() > 1 ? (" and " + std::to_string(unr[K].size() - 1) + " more").c_str() : ""); bg_tree_note = b; }
    }
    for (int i = 0; i < K; ++i) {
        LN &l = L[i]; if (l.net < 0) continue;
        std::vector<char> oth(N, 0); for (size_t c = 0; c < N; ++c) if (owner[c] >= 0 && owner[c] != i) oth[c] = 1;
        auto dO = edt_mm(oth, g);
        for (size_t c = 0; c < N; ++c) if (owner[c] < 0 && l.fp[c] && (l.tcell[c] || (dO[c] >= gapmm && !bgkeep[c]))) { owner[c] = i; isS[c] = 1; }
        if (!unr[i].empty()) note[i] = l.tn[unr[i][0]] + (unr[i].size() > 1 ? " and " + std::to_string(unr[i].size() - 1) + " more" : "") + ": no way to the rest of its region on the power layer round the other nets' vias and the background's corridors";
    }
    // (after every region's corridors are its own, so one region's reach cannot take another's corridor)
    for (int i = 0; i < K; ++i) { LN &l = L[i]; if (l.net < 0) continue;
        // a corridor passing a hole closer than a strip of the least width and the clearance leaves the plane on the
        // other side a neck between them: it reaches the hole there instead, where that is free
        { const double hug = in.clr + in.min_width + g.h; auto off = disk_offsets(gapc - 1e-6);
          for (int c : l.path) { double e = l.eh[c]; if (e < l.hw || e >= l.hw + hug) continue;
            paint_disk(g, g.at(c), e + g.h / 2, [&](size_t q) { if (owner[q] >= 0 || !inside[q] || bgprot[q] || bgkeep[q] || (l.hard[q] && !hole_for(q, l.net))) return;
                int x = (int)(q % g.nx), y = (int)(q / g.nx);
                for (auto &[dx, dy] : off) { int xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= g.nx || yy >= g.ny) continue; int o = owner[(size_t)yy * g.nx + xx]; if (o >= 0 && o != i) return; }
                owner[q] = i; isS[q] = 1; }); } }
    }
    if (dbg) { int n = 0; for (char x : bgcop) n += x; fprintf(stderr, "power laid in %d rounds (%s%s); background corridors %.1f mm2, %zu unreached\n", lay_rounds, clean ? "apart" : "not apart", bgfirst ? ", background first" : "", n * g.h * g.h, unr[K].size()); }
    if (getenv("POWER_DBG")) { std::vector<int> n(K, 0); for (size_t c = 0; c < N; ++c) if (owner[c] >= 0) n[owner[c]]++; fprintf(stderr, "power laid:"); for (int i = 0; i < K; ++i) fprintf(stderr, " %s %.1fmm2", prep.rails[i].c_str(), n[i] * g.h * g.h); fprintf(stderr, "\n"); }
    // the self-check's grid (below)
    G2 f = make_grid(bd.box, in.check_res, 4.0e6); const size_t NF = f.N();
    auto inF = inside_mask(bd, f, in.edge);
    std::vector<int> hF(NF, -1);
    for (auto &H : holes) { double r = H.r + pair_clr(in, H.net, -1); paint_disk(f, H.c, r, [&](size_t c) { if (hF[c] == -1) hF[c] = H.net; else if (hF[c] != H.net) hF[c] = -2; }); }
    // growth, the background's check, outlines and the self-check; a background via the self-check finds cut off gets
    // more room kept round it, and all of it again (at most twice)
    const std::vector<int> owner0 = owner; const double bgprot_r = in.via_d / 2 + in.clr + in.min_width + g.h / 2 + tol;
    // growth: every region at once into the cells `ok(c, region)` allows (nearest first) up to lim (tenths of a cell), a
    // gap of the clearance between neighbours
    auto grow_into = [&](auto ok, int64_t lim) {
        auto off = disk_offsets(gapc - 1e-6);
        std::vector<int64_t> d(N, INT64_MAX / 4);
        typedef std::pair<int64_t, int> E; std::priority_queue<E, std::vector<E>, std::greater<E>> pq;
        for (size_t c = 0; c < N; ++c) if (owner[c] >= 0) { d[c] = 0; pq.push({0, (int)c}); }
        const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY[8] = {0, 0, 1, -1, 1, -1, 1, -1}, W[8] = {10, 10, 10, 10, 14, 14, 14, 14};
        std::vector<int> want(N, -1);
        for (size_t c = 0; c < N; ++c) want[c] = owner[c];
        while (!pq.empty()) {
            auto [dc, c] = pq.top(); pq.pop(); if (dc != d[c]) continue;
            int i = want[c];
            if (owner[c] < 0) {   // claim it, if no other region is too near
                int x = c % g.nx, y = c / g.nx; bool okc = true;
                for (auto &[dx, dy] : off) { int xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= g.nx || yy >= g.ny) continue; int o = owner[(size_t)yy * g.nx + xx]; if (o >= 0 && o != i) { okc = false; break; } }
                if (!okc) continue;
                owner[c] = i;
            }
            int x = c % g.nx, y = c / g.nx;
            for (int k = 0; k < 8; ++k) {
                int xx = x + DX[k], yy = y + DY[k]; if (xx < 0 || yy < 0 || xx >= g.nx || yy >= g.ny) continue;
                size_t n = (size_t)yy * g.nx + xx; if (owner[n] >= 0 || !inside[n] || (i < K && (bgprot[n] || bgkeep[n])) || !ok(n, i)) continue;   // (over other nets' vias too: the fill cuts them out)
                int64_t nd = dc + W[k]; if (nd > lim || nd >= d[n]) continue;
                d[n] = nd; want[n] = i; pq.push({nd, (int)n});
            }
        }
    };
    if (dbg) fprintf(stderr, "power t laid %.2f s\n", now_s() - t0);
    for (int attempt = 0; ; ++attempt) {
    owner = owner0;
    // ---- growth: every region at once into the free layer (nearest first), up to in.grow past its corridors.  In fill
    // mode the background competes too (as region K, from its corridors and the rings round its vias): free copper goes
    // to the nearest net, the background a real rail, not only its corridors
    const bool bg_competes = in.grow < 0 && bg >= 0 && K > 0;
    if (bg_competes) for (size_t c = 0; c < N; ++c) if (owner[c] < 0 && inside[c] && (bgcop[c] || bgprot[c])) owner[c] = K;
    if (K > 0) grow_into([](size_t, int) { return true; }, in.grow < 0 ? INT64_MAX / 4 : (int64_t)std::llround(in.grow / g.h * 10));
    // ---- compact: each region's concave bays (its closing by in.close) are its own where nothing else is
    if (K > 0 && in.close > 0) {
        std::vector<std::vector<char>> cl(K);
        for (int i = 0; i < K; ++i) {
            std::vector<char> m(N, 0); bool any = false; for (size_t c = 0; c < N; ++c) if (owner[c] == i) { m[c] = 1; any = true; }
            if (!any) continue;
            auto d1 = edt_mm(m, g); std::vector<char> nd(N); for (size_t c = 0; c < N; ++c) nd[c] = d1[c] > in.close;
            auto d2 = edt_mm(nd, g); cl[i].assign(N, 0); for (size_t c = 0; c < N; ++c) cl[i][c] = d2[c] > in.close + 1e-6;
        }
        grow_into([&](size_t c, int i) { return i < K && !cl[i].empty() && cl[i][c]; }, INT64_MAX / 4);
    }
    if (bg_competes) for (size_t c = 0; c < N; ++c) if (owner[c] == K) owner[c] = -1;
    // ---- slivers and pockets: background narrower than in.sliver (or a bridge) beside a region, and background no via
    // of its reaches, go to the region beside them (so the background is either wide or not there: no necks, no
    // unfilled pockets)
    if (bg >= 0 && K > 0) {
        std::vector<char> reg(N, 0); for (size_t c = 0; c < N; ++c) reg[c] = owner[c] >= 0;
        auto dR = edt_mm(reg, g);
        std::vector<char> fr(N, 0), nfr(N); for (size_t c = 0; c < N; ++c) fr[c] = inside[c] && owner[c] < 0 && !hole_for(c, bg) && dR[c] >= in.clr + g.h / 2;
        for (size_t c = 0; c < N; ++c) nfr[c] = !fr[c];
        const double ro = std::max(bridge, in.sliver) / 2;
        auto d1 = edt_mm(nfr, g); std::vector<char> core(N, 0); for (size_t c = 0; c < N; ++c) core[c] = fr[c] && d1[c] >= ro;
        auto d2 = edt_mm(core, g); std::vector<char> keep(N, 0); for (size_t c = 0; c < N; ++c) keep[c] = fr[c] && (d2[c] <= ro + g.h * 0.75 || bgcop[c]);
        for (int c : bgterm) keep[c] = 1;
        std::vector<int> lab; int nl = label4(keep, g.nx, g.ny, lab); std::vector<char> live(std::max(nl, 1), 0);
        for (int c : bgterm) if (lab[c] >= 0) live[lab[c]] = 1;
        if (bgterm.empty()) for (int k = 0; k < nl; ++k) live[k] = 1;
        std::vector<char> kept(N, 0); for (size_t c = 0; c < N; ++c) kept[c] = lab[c] >= 0 && live[lab[c]];
        auto dK = edt_mm(kept, g);
        grow_into([&](size_t c, int) { return dK[c] >= in.clr + g.h + tol; }, INT64_MAX / 4);
    }
    // ---- antipads at a region's edge: a region's edge passing within a bridge of another net's antipad leaves copper
    // thinner than a bridge between them, a neck KiCad warns about (connection width).  Round each such hole the region
    // holds the whole ring (the antipad, a bridge and the clearance past it) or none of it: it takes the rest where that
    // is free, else gives its part back (its corridors kept: they keep a bridge from every hole already)
    // (a corridor is kept a bridge and a cell wide each side of its path: a part given back never leaves it thinner)
    std::vector<char> spine(N, 0);
    for (int i = 0; i < K; ++i) if (L[i].net >= 0) for (int c : L[i].path) paint_disk(g, g.at(c), bridge / 2 + g.h, [&](size_t q) { if (owner[q] == i) spine[q] = 1; });
    auto settle1 = [&](bool take) {
        if (K == 0) return false;
        bool changed = false;
        const std::vector<int> snap = owner; auto off = disk_offsets(gapc - 1e-6);
        for (auto &H : holes) {
            if (bg >= 0 && H.net == bg) continue;   // (the background's own: a ring of its copper round it, kept)
            for (int i = 0; i < K; ++i) { if (rid[i] < 0 || H.net == rid[i]) continue;
                const double rA = H.r + pair_clr(in, H.net, rid[i]), R = rA + bridge + pair_clr(in, rid[i], bg) + g.h;
                int own = 0, non = 0; std::vector<int> ring, mine;
                paint_disk(g, H.c, R, [&](size_t c) { if (!inside[c]) return; if (snap[c] == i) mine.push_back((int)c);
                    if (dist(g.at(c), H.c) <= rA + g.h / 2) return; ring.push_back((int)c); if (snap[c] == i) ++own; else ++non; });
                if (!own || !non) continue;
                bool ok = take;
                for (size_t k = 0; ok && k < ring.size(); ++k) { int c = ring[k]; if (owner[c] == i) continue;
                    if (owner[c] >= 0 || bgprot[c] || bgkeep[c]) { ok = false; break; }
                    int x = c % g.nx, y = c / g.nx;
                    for (auto &[dx, dy] : off) { int xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= g.nx || yy >= g.ny) continue; int o = owner[(size_t)yy * g.nx + xx]; if (o >= 0 && o != i) { ok = false; break; } } }
                bool cor = false; for (int c : ring) if (snap[c] == i && isS[c]) { cor = true; break; }
                if (!take && cor) {   // its corridor passes the hole (it cannot give that back): the region holds the ring, if it may
                    ok = true;
                    for (size_t k = 0; ok && k < ring.size(); ++k) { int c = ring[k]; if (owner[c] == i) continue;
                        if (owner[c] >= 0 || bgprot[c] || bgkeep[c]) { ok = false; break; }
                        int x = c % g.nx, y = c / g.nx;
                        for (auto &[dx, dy] : off) { int xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= g.nx || yy >= g.ny) continue; int o = owner[(size_t)yy * g.nx + xx]; if (o >= 0 && o != i) { ok = false; break; } } }
                }
                if (ok) { for (int c : ring) if (owner[c] != i) { owner[c] = i; changed = true; } continue; }
                for (int c : mine) if (owner[c] == i && !isS[c] && !spine[c]) { owner[c] = -1; changed = true; }
            }
        }
        return changed;
    };
    // (a part given back can leave a neighbouring hole's ring part held: again until none is)
    auto settle = [&](bool take) { if (settle1(take)) for (int k = 0; k < 8 && settle1(false); ++k) {} };
    // a region's grown cells cut off from its corridors are dropped
    auto drop_cut = [&]() {
        for (int i = 0; i < K; ++i) {
            std::vector<char> m(N, 0); for (size_t c = 0; c < N; ++c) m[c] = owner[c] == i;
            std::vector<int> lab; int nl = label4(m, g.nx, g.ny, lab); std::vector<char> keepl(nl, 0);
            for (size_t c = 0; c < N; ++c) if (isS[c] && owner[c] == i && lab[c] >= 0) keepl[lab[c]] = 1;
            for (size_t c = 0; c < N; ++c) if (owner[c] == i && !keepl[lab[c]]) owner[c] = -1;
        }
    };
    const bool settle_on = in.settle;
    if (settle_on) { settle(true); drop_cut(); }
    // ---- the background: one piece reaching all its vias and through-hole pads; regions shrunk where not
    std::string bg_note = bg_tree_note;
    auto census = [&](const char *when) { if (!dbg) return; std::vector<int> n(K, 0); for (size_t c = 0; c < N; ++c) if (owner[c] >= 0) n[owner[c]]++; fprintf(stderr, "power %s:", when); for (int i = 0; i < K; ++i) fprintf(stderr, " %s %.1fmm2", prep.rails[i].c_str(), n[i] * g.h * g.h); fprintf(stderr, "\n"); };
    census("grown"); if (dbg) fprintf(stderr, "power t grown %.2f s (attempt %d)\n", now_s() - t0, attempt);
    if (bg >= 0 && K > 0 && !bgterm.empty()) {
        for (int iter = 0; iter < 4 * (int)bgterm.size() + 8; ++iter) {
            std::vector<char> reg(N, 0); for (size_t c = 0; c < N; ++c) reg[c] = owner[c] >= 0;
            auto dR = edt_mm(reg, g);
            std::vector<char> free_(N, 0); for (size_t c = 0; c < N; ++c) free_[c] = inside[c] && owner[c] < 0 && !hole_for(c, bg) && dR[c] >= in.clr + g.h;
            for (int c : bgterm) free_[c] = 1;
            std::vector<int> lab; int nl = label4(free_, g.nx, g.ny, lab);
            std::vector<int> tc(nl, 0); for (int c : bgterm) if (lab[c] >= 0) tc[lab[c]] += 1;
            int main_ = 0; for (int k = 1; k < nl; ++k) if (tc[k] > tc[main_]) main_ = k;
            int lost = -1; for (int c : bgterm) if (lab[c] != main_) { lost = c; break; }
            if (lost < 0) break;
            if (dbg) { V q = g.at(lost); fprintf(stderr, "power bg lost terminal at (%.2f, %.2f), %d pieces\n", q.x, q.y, nl); }
            // 0-1 search from the lost piece to the main one, through regions' grown cells (not their corridors)
            std::vector<int> dd(N, INT32_MAX), pr(N, -1); std::deque<int> dq;
            int L = lab[lost]; for (size_t c = 0; c < N; ++c) if (lab[c] == L && L >= 0) { dd[c] = 0; dq.push_back((int)c); }
            if (L < 0) { dd[lost] = 0; dq.push_back(lost); }
            int hit = -1;
            while (!dq.empty()) { int c = dq.front(); dq.pop_front(); if (lab[c] == main_) { hit = c; break; }
                int x = c % g.nx, y = c / g.nx; const int DX[4] = {1, -1, 0, 0}, DY[4] = {0, 0, 1, -1};
                for (int k = 0; k < 4; ++k) { int xx = x + DX[k], yy = y + DY[k]; if (xx < 0 || yy < 0 || xx >= g.nx || yy >= g.ny) continue; int n = yy * g.nx + xx;
                    if (!inside[n] || isS[n] || hole_for(n, bg)) continue; int w = free_[n] ? 0 : 1; if (dd[c] + w < dd[n]) { dd[n] = dd[c] + w; pr[n] = c; if (w) dq.push_back(n); else dq.push_front(n); } } }
            if (hit < 0) { V q = g.at(lost); char b[200]; snprintf(b, sizeof b, "the background is cut by a region's corridor near (%.1f, %.1f)", q.x, q.y); bg_note = b; break; }
            double rel = in.min_width / 2 + in.clr + 2 * g.h + tol;
            for (int c = hit; c >= 0; c = pr[c]) paint_disk(g, g.at(c), rel, [&](size_t q) { if (owner[q] >= 0 && !isS[q]) owner[q] = -1; });
        }
        drop_cut();
    }
    if (settle_on) { settle(false); drop_cut(); }
    census("shrunk"); if (dbg) fprintf(stderr, "power t shrunk %.2f s\n", now_s() - t0);
    // ---- outlines: each region's cells, holes holding nothing of another plane filled, stair steps simplified
    struct Reg { std::vector<std::vector<V>> loops; std::vector<std::vector<std::vector<V>>> holes; double area = 0; int prio = 0; };
    std::vector<Reg> regs(K);
    for (int i = 0; i < K; ++i) {
        std::vector<char> m(N, 0); for (size_t c = 0; c < N; ++c) m[c] = owner[c] == i;
        std::vector<char> nm(N); for (size_t c = 0; c < N; ++c) nm[c] = !m[c];
        std::vector<int> lab; int nl = label4(nm, g.nx, g.ny, lab); std::vector<char> fill(nl, 1);
        for (int x = 0; x < g.nx; ++x) { if (lab[x] >= 0) fill[lab[x]] = 0; size_t c = (size_t)(g.ny - 1) * g.nx + x; if (lab[c] >= 0) fill[lab[c]] = 0; }
        for (int y = 0; y < g.ny; ++y) { size_t c = (size_t)y * g.nx; if (lab[c] >= 0) fill[lab[c]] = 0; if (lab[c + g.nx - 1] >= 0) fill[lab[c + g.nx - 1]] = 0; }
        for (size_t c = 0; c < N; ++c) if (lab[c] >= 0 && (bgprot[c] || bgcop[c] || (owner[c] >= 0 && owner[c] != i))) fill[lab[c]] = 0;
        for (size_t c = 0; c < N; ++c) if (lab[c] >= 0 && fill[lab[c]]) m[c] = 1;
        // its holes are kept (the zone's holes): what is inside is the background's (its corridors reach it) or another
        // region's, never this one's to pour over
        regs[i].loops = outline_loops(m, g, 0.03, &regs[i].holes);
        for (size_t k = 0; k < regs[i].loops.size(); ++k) { regs[i].area += std::fabs(loop_area(regs[i].loops[k])); for (auto &H : regs[i].holes[k]) regs[i].area -= std::fabs(loop_area(H)); }
    }
    { std::vector<int> ord(K); for (int i = 0; i < K; ++i) ord[i] = i;
      std::stable_sort(ord.begin(), ord.end(), [&](int a, int b) { return regs[a].area < regs[b].area; });   // the smaller over the larger
      for (int r = 0; r < K; ++r) regs[ord[r]].prio = K - r; }
    // ---- plugs: two antipads (vias', or a via's and a through-hole pad's) of other nets than the plane's closer than its
    // least width (but not merged) leave a pinch KiCad's prune keeps as a neck: the plane gets a hole there (a bar
    // between their centres, inside both antipads at its ends), so no copper is poured in the gap
    std::vector<std::vector<V>> bg_plugs;
    if (in.plugs) {
        const double least = in.min_width, lo = 0.0;
        std::vector<int> hi; double rmax = 0;
        for (size_t k = 0; k < holes.size(); ++k) if (holes[k].pad < 0 || bd.pads[holes[k].pad].tht) { hi.push_back((int)k); rmax = std::max(rmax, holes[k].r); }
        const double cs = 2 * (rmax + in.clr) + least + 1.0; std::map<std::pair<long, long>, std::vector<int>> grid;
        for (int k : hi) grid[{(long)std::floor(holes[k].c.x / cs), (long)std::floor(holes[k].c.y / cs)}].push_back(k);
        auto inloops = [&](const Reg &r, V q) { for (size_t k = 0; k < r.loops.size(); ++k) if (in_loop(r.loops[k], q)) { bool h = false; for (auto &H : r.holes[k]) if (in_loop(H, q)) h = true; if (!h) return (int)k; } return -1; };
        for (int a : hi) { const Hole &A = holes[a]; long gx = (long)std::floor(A.c.x / cs), gy = (long)std::floor(A.c.y / cs);
            for (long dy = -1; dy <= 1; ++dy) for (long dx = -1; dx <= 1; ++dx) { auto it = grid.find({gx + dx, gy + dy}); if (it == grid.end()) continue;
                for (int b : it->second) { if (b <= a) continue; const Hole &B = holes[b]; if (A.pad >= 0 && B.pad >= 0) continue;
                    double D = dist(A.c, B.c); if (D < 1e-6) continue;
                    // which plane is poured between them: a region whose outline holds the gap's middle, else the background
                    const Hole &Vv = A.pad >= 0 ? B : A, &Pp = A.pad >= 0 ? A : B;
                    V M0 = (A.c + B.c) * 0.5; int pl = -1, lk = -1;
                    for (int i = 0; i < K && pl < 0; ++i) { int k = inloops(regs[i], M0); if (k >= 0) { pl = i; lk = k; } }
                    int pnet = pl >= 0 ? rid[pl] : bg; if (pnet < 0 && pl < 0) continue;
                    if (A.net == pnet || B.net == pnet) continue;
                    double ca = pair_clr(in, A.net, pnet), cb = pair_clr(in, B.net, pnet);
                    double gap = Pp.pad >= 0 ? d_pt_shape(Vv.c, bd.pads[Pp.pad].shape) - Vv.r - pair_clr(in, Vv.net, pnet) - pair_clr(in, Pp.net, pnet) : D - A.r - ca - B.r - cb;
                    if (!(gap > lo && gap < least)) continue;
                    V u = (B.c - A.c) * (1.0 / D), n(-u.y, u.x); double w = 0.8 * std::min(Vv.r + pair_clr(in, Vv.net, pnet), Pp.pad >= 0 ? 1e9 : Pp.r + pair_clr(in, Pp.net, pnet));
                    std::vector<V> bar = {A.c - n * w, B.c - n * w, B.c + n * w, A.c + n * w};
                    if (loop_area(bar) < 0) std::reverse(bar.begin(), bar.end());
                    if (pl >= 0) regs[pl].holes[lk].push_back(bar);
                    if (bg >= 0) bg_plugs.push_back(bar);   // (the background, the lowest zone, pours into a region's holes: plugged too)
                } } }
    }
    // ---- clean geometry: KiCad fills a zone whose holes overlap wrongly (three plugs at a via, two by two, made a
    // clearance error at 0 mm), so each plane's holes are unioned, and a region's hole crossing its outline is a notch
    // in the outline instead
    for (int i = 0; i < K; ++i) {
        bool any = false; for (auto &hs : regs[i].holes) if (!hs.empty()) any = true;
        if (!any) continue;
        if (!clean_zone(regs[i].loops, regs[i].holes) && dbg) fprintf(stderr, "power: %s's holes not all made clean\n", prep.rails[i].c_str());
        regs[i].area = 0;
        for (size_t k = 0; k < regs[i].loops.size(); ++k) { regs[i].area += std::fabs(loop_area(regs[i].loops[k])); for (auto &H : regs[i].holes[k]) regs[i].area -= std::fabs(loop_area(H)); }
    }
    if (!bg_plugs.empty()) bg_plugs = loops_union(bg_plugs);

    if (dbg) fprintf(stderr, "power t outlined %.2f s\n", now_s() - t0);
    // ---- the self-check: every plane as KiCad's fill will make it, and the pads each really joins
    std::vector<char> blocked(NF, 0);   // higher-priority regions' fill grown by the clearance
    out.planes.clear();
    auto open_mask = [&](std::vector<char> &m) {   // KiCad's least width: deflate and inflate by half of it
        double r = in.min_width / 2 - 1e-6; if (r <= f.h * 0.5) return;
        std::vector<char> nm(NF); for (size_t c = 0; c < NF; ++c) nm[c] = !m[c];
        auto d = edt_mm(nm, f); std::vector<char> core(NF, 0); for (size_t c = 0; c < NF; ++c) core[c] = m[c] && d[c] >= r;
        auto d2 = edt_mm(core, f); for (size_t c = 0; c < NF; ++c) m[c] = m[c] && d2[c] <= r + f.h * 0.75;
    };
    // KiCad fills a zone, takes its least width (deflate, inflate), knocks out the higher-priority zones of other nets
    // (their fill grown by the clearance) and then takes its least width again (ZONE_FILLER's post-knockout prune: a
    // bridge the knock-out leaves thinner than the least width is gone): so the same here
    // necks: copper of a plane thinner than its least width between an antipad (another net's via or through-hole
    // pad, with the clearance) and another antipad, or between an antipad and the zone's own edge (its outline, the
    // board's edge clearance, a higher-priority zone's knock-out).  KiCad's prune leaves such a pinch (its corners
    // chamfered); its DRC warns (connection width) when it is thinner than the board's minimum connection width.  Exact
    // for vias (circles); Z: the plane's copper before the antipads are cut out
    auto find_necks = [&](int net, const std::vector<char> &Z, std::vector<std::pair<V, double>> &necks) {
        const double least = in.min_width;
        // (a through-hole pad is the design's: measured by its shape against a via; two pads, or a pad and the edge, not)
        struct HA { V c; double r, clr; int pad; };
        std::vector<HA> hs; double rmax = 0;
        for (auto &H : holes) { if (H.net == net && H.net >= 0) continue; long c = f.cell(H.c); if (c < 0 || !Z[c]) continue;
            double cl = pair_clr(in, H.net, net); hs.push_back({H.c, H.r + cl, cl, H.pad}); rmax = std::max(rmax, H.r + cl); }
        if (hs.empty()) return;
        std::vector<char> nZ(NF); for (size_t c = 0; c < NF; ++c) nZ[c] = !Z[c];
        auto dB = edt_mm(nZ, f);
        // an antipad and the zone's edge
        const double lo = PRUNE_CLEAN * least;
        for (auto &h : hs) { if (h.pad >= 0) continue; double s = dB[f.cell(h.c)] - f.h / 2 - h.r; if (s > lo && s < least) necks.push_back({h.c, s}); }
        // two antipads
        const double cs = 2 * rmax + least; std::map<std::pair<long, long>, std::vector<int>> grid;
        for (size_t k = 0; k < hs.size(); ++k) grid[{(long)std::floor(hs[k].c.x / cs), (long)std::floor(hs[k].c.y / cs)}].push_back((int)k);
        for (size_t k = 0; k < hs.size(); ++k) { long gx = (long)std::floor(hs[k].c.x / cs), gy = (long)std::floor(hs[k].c.y / cs);
            for (long dy = -1; dy <= 1; ++dy) for (long dx = -1; dx <= 1; ++dx) { auto it = grid.find({gx + dx, gy + dy}); if (it == grid.end()) continue;
                for (int j : it->second) { if (j <= (int)k || (hs[k].pad >= 0 && hs[j].pad >= 0)) continue; double D = dist(hs[k].c, hs[j].c), gap = D - hs[k].r - hs[j].r;
                    if (hs[k].pad >= 0 || hs[j].pad >= 0) { const HA &v = hs[k].pad >= 0 ? hs[j] : hs[k], &p = hs[k].pad >= 0 ? hs[k] : hs[j]; gap = d_pt_shape(v.c, bd.pads[p.pad].shape) - v.r - p.clr; }
                    if (!(gap > lo && gap < least)) continue;
                    V M = hs[k].c + (hs[j].c - hs[k].c) * ((hs[k].r + gap / 2) / D); long c = f.cell(M);
                    if (c >= 0 && Z[c]) necks.push_back({M, gap}); } } }
    };
    auto check = [&](int net, std::vector<char> &m, PowerRegion &R, std::vector<V> *lost = nullptr, const std::vector<char> *Z0 = nullptr) {
        if (Z0) { std::vector<char> Z = *Z0; for (size_t c = 0; c < NF; ++c) if (blocked[c]) Z[c] = 0; std::vector<std::pair<V, double>> nk; find_necks(net, Z, nk);
            // KiCad's DRC measures a neck against the board's minimum connection width, not the zone's least width: one
            // at least that wide is a note (thin); unknown (0): every neck is reported
            for (auto &x : nk) (in.min_connection > 0 && x.second >= in.min_connection ? R.thin : R.necks).push_back(x); }
        open_mask(m);
        bool cut = false; for (size_t c = 0; c < NF; ++c) if (blocked[c] && m[c]) { m[c] = 0; cut = true; }
        if (cut) open_mask(m);
        std::vector<int> lab; label4(m, f.nx, f.ny, lab);
        auto comp_at = [&](V q, double r) { int got = -1; long c0 = f.cell(q); if (c0 >= 0 && lab[c0] >= 0) return lab[c0]; paint_disk(f, q, r, [&](size_t c) { if (got < 0 && lab[c] >= 0) got = lab[c]; }); return got; };
        groups(bd, pl, net, in.via_d, [&](V q) { return comp_at(q, in.via_d / 2); }, [&](const Pad &p) { return comp_at(p.c(), std::min(p.w, p.h) / 2); }, R.pads, R.unjoined, R.pieces);
        if (lost && R.pieces > 1) {   // its vias and through-hole pads outside the piece most of them are in
            std::vector<std::pair<V, int>> t; for (V q : vias_of[net]) t.push_back({q, comp_at(q, in.via_d / 2)});
            for (int pi : bd.byn[net]) if (bd.pads[pi].tht) t.push_back({bd.pads[pi].c(), comp_at(bd.pads[pi].c(), std::min(bd.pads[pi].w, bd.pads[pi].h) / 2)});
            std::map<int, int> cnt; for (auto &x : t) cnt[x.second] += 1;
            int best = -1, bc = -1; for (auto &[k, c] : cnt) if (k >= 0 && c > bc) { bc = c; best = k; }
            for (auto &x : t) if (x.second != best) lost->push_back(x.first);
        }
        // its clearance for the planes under it
        for (size_t c = 0; c < NF; ++c) if (m[c]) { int x = (int)(c % f.nx), y = (int)(c / f.nx);
            bool edge = (x == 0 || !m[c - 1]) || (x + 1 == f.nx || !m[c + 1]) || (y == 0 || !m[c - f.nx]) || (y + 1 == f.ny || !m[c + f.nx]);
            if (edge) paint_disk(f, f.at(c), pair_clr(in, net, bg) + f.h * 0.5, [&](size_t q) { blocked[q] = 1; }); else blocked[c] = 1; }
    };
    std::vector<int> ord(K); for (int i = 0; i < K; ++i) ord[i] = i;
    std::stable_sort(ord.begin(), ord.end(), [&](int a, int b) { return regs[a].prio > regs[b].prio; });
    std::vector<PowerRegion> res(K);
    for (int i : ord) {
        PowerRegion &R = res[i]; R.net = prep.rails[i]; R.outline = regs[i].loops; R.holes = regs[i].holes; R.priority = regs[i].prio; R.area = regs[i].area; R.width = prep.width[i]; R.note = note[i];
        if (rid[i] < 0) continue;
        std::vector<char> m(NF, 0);
        { std::vector<std::vector<V>> all = regs[i].loops; for (auto &hs : regs[i].holes) for (auto &H : hs) all.push_back(H);
          scan_fill(f, all, true, [&](size_t c) { m[c] = 1; }); }   // (even-odd: the holes stay empty)
        std::vector<char> Z(NF); for (size_t c = 0; c < NF; ++c) Z[c] = m[c] && inF[c];
        for (size_t c = 0; c < NF; ++c) if (m[c] && (!inF[c] || (hF[c] != -1 && hF[c] != rid[i]))) m[c] = 0;
        check(rid[i], m, R, nullptr, &Z);
        if (R.pieces > 1 && R.note.empty()) R.note = "its pour is in " + std::to_string(R.pieces) + " pieces once every other net's via is cut out of it (self-check)";
    }
    for (int i = 0; i < K; ++i) out.planes.push_back(res[i]);
    std::vector<V> lost;
    if (bg >= 0) {
        PowerRegion R; R.net = in.bg; R.width = in.bg_width;
        std::vector<char> Zb = inF; if (!bg_plugs.empty()) scan_fill(f, bg_plugs, true, [&](size_t c) { Zb[c] = 0; });
        // an antipad closer to the background's edge (the board's edge clearance, a region's knock-out) than its least
        // width: a plug from the via across that strip
        if (in.plugs) {
            std::vector<char> nz(NF); for (size_t c = 0; c < NF; ++c) nz[c] = !(Zb[c] && !blocked[c]);
            auto dB = edt_mm(nz, f); const double least = in.min_width; std::vector<std::vector<V>> more;
            for (auto &H : holes) { if (H.pad >= 0 || H.net == bg) continue; long c0 = f.cell(H.c); if (c0 < 0 || nz[c0]) continue;
                const double r = H.r + pair_clr(in, H.net, bg), sg = dB[c0] - f.h / 2 - r; if (!(sg > 1e-3 && sg < least)) continue;
                // the edge's nearest cell
                double best = 1e9; V at; paint_disk(f, H.c, dB[c0] + f.h, [&](size_t c) { if (nz[c]) { double d = dist(f.at(c), H.c); if (d < best) { best = d; at = f.at(c); } } });
                if (best > 1e8) continue;
                V u = (at - H.c) * (1.0 / std::max(best, 1e-9)), n(-u.y, u.x); double w = 0.8 * r; V e = at + u * (2 * f.h);
                std::vector<V> bar = {H.c - n * w, e - n * w, e + n * w, H.c + n * w}; if (loop_area(bar) < 0) std::reverse(bar.begin(), bar.end());
                more.push_back(bar); }
            if (!more.empty()) { for (auto &b : more) bg_plugs.push_back(b); bg_plugs = loops_union(bg_plugs);
                Zb = inF; scan_fill(f, bg_plugs, true, [&](size_t c) { Zb[c] = 0; }); }   // (even-odd: the holes apart, so each emptied)
        }
        std::vector<char> m(NF, 0); for (size_t c = 0; c < NF; ++c) m[c] = Zb[c] && !(hF[c] != -1 && hF[c] != bg);
        R.holes.assign(1, bg_plugs);
        check(bg, m, R, &lost, &Zb);
        R.note = bg_note; if (R.pieces > 1 && R.note.empty()) R.note = "the background is in " + std::to_string(R.pieces) + " pieces (self-check)";
        out.planes.push_back(R);
    }
    if (lost.empty() || K == 0 || attempt >= 2) break;
    for (V q : lost) paint_disk(g, q, bgprot_r + 0.5 * (attempt + 1), [&](size_t c) { bgprot[c] = 1; });
    }
    out.secs = now_s() - t0; if (dbg) fprintf(stderr, "power t done %.2f s\n", out.secs);
    return out;
}

}  // namespace fp
