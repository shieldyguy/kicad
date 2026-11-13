// field_json.cpp: the JSON edges: a scene from JSON, a plan to JSON (shapes in field/SCENE.md).
#include "field_json.h"
#include <cstdio>
#include <stdexcept>

namespace fp {

static V vec(const js::Value &a) { return V(a[0].num(), a[1].num()); }
static js::Value pts_json(const std::vector<V> &v);
static std::vector<V> vecs(const js::Value &a) { std::vector<V> o; for (auto &p : a.a) o.push_back(vec(p)); return o; }
static bool circum3(V a, V b, V c, V &ctr) {
    double d = 2 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if (std::fabs(d) < 1e-12) return false;
    double ux = ((a.x * a.x + a.y * a.y) * (b.y - c.y) + (b.x * b.x + b.y * b.y) * (c.y - a.y) + (c.x * c.x + c.y * c.y) * (a.y - b.y)) / d;
    double uy = ((a.x * a.x + a.y * a.y) * (c.x - b.x) + (b.x * b.x + b.y * b.y) * (a.x - c.x) + (c.x * c.x + c.y * c.y) * (b.x - a.x)) / d;
    ctr = V(ux, uy); return true;
}
static Prim prim_of(const js::Value &p) {
    if (p.has("line")) { auto &l = p["line"]; return Prim::line(V(l[0].num(), l[1].num()), V(l[2].num(), l[3].num())); }
    auto &a = p["arc"]; V s(a[0].num(), a[1].num()), m(a[2].num(), a[3].num()), e(a[4].num(), a[5].num()), c;
    if (p.has("c")) { auto &k = p["c"]; return Prim::arc_cse(V(k[0].num(), k[1].num()), s, e, k[2].num() > 0); }   // (exact: the centre as written)
    if (!circum3(s, m, e, c)) return Prim::line(s, e);
    return Prim::arc_cse(c, s, e, cross(m - s, e - m) > 0);
}
static int layer_bits(const js::Value &a, const Scene &s) {
    int bits = 0;
    for (auto &l : a.a) for (int k = 0; k < 3; ++k) if (l.str() == s.layer_names[k]) bits |= 1 << k;
    return bits;
}

Scene scene_from_json(const js::Value &j) {
    Scene s;
    for (auto &e : j["outline"].a) s.outline.push_back(prim_of(e));
    const js::Value &L = j["layers"];
    if (L.has("front")) s.layer_names[0] = L["front"].str();
    if (L.has("lane")) s.layer_names[1] = L["lane"].str();
    if (L.has("hop")) s.layer_names[2] = L["hop"].str();
    if (L.has("ground")) s.layer_names[3] = L["ground"].str();
    if (L.has("power")) s.power_layer = L["power"].str();
    const js::Value &R = j["rules"];
    s.rules.track = R["track"].num(0.2); s.rules.clearance = R["clearance"].num(0.14); s.rules.via = R["via"].num(0.45);
    s.rules.drill = R["drill"].num(0.2); s.rules.edge = R["edge"].num(0.5); s.rules.hole_clearance = R["hole_clearance"].num(0.15);
    for (auto &n : j["nets"].a) {
        NetIn ni; ni.name = n["name"].str(); const std::string &c = n["class"].str();
        ni.cls = c == "rail" ? NetIn::RAIL : c == "ground" ? NetIn::GROUND : NetIn::SIGNAL; ni.width = n["width"].num(0); ni.clearance = n["clearance"].num(0);
        s.nets.push_back(ni);
    }
    for (auto &p : j["pads"].a) {
        PadIn q; q.ref = p["ref"].str(); q.num = p["num"].str(); q.net = p["net"].str();
        q.x = p["at"][0].num(); q.y = p["at"][1].num(); q.fx = p["fp"][0].num(); q.fy = p["fp"][1].num();
        q.w = p["size"][0].num(); q.h = p["size"][1].num(); q.tht = p["tht"].boolean();
        const js::Value &g = p["shape"];
        if (g.has("circle")) { q.kind = PadIn::CIRCLE; q.a = V(g["circle"][0].num(), g["circle"][1].num()); q.r = g["circle"][2].num(); }
        else if (g.has("oval")) { auto &o = g["oval"]; q.kind = PadIn::OVAL; q.a = V(o[0].num(), o[1].num()); q.b = V(o[2].num(), o[3].num()); q.r = o[4].num(); }
        else { q.kind = PadIn::POLY; q.poly = vecs(g["poly"]); q.r = g["r"].num(0); }
        q.clearance = p["clearance"].num(0); q.back = p.has("side") && p["side"].str() == "B";
        s.pads.push_back(q);
    }
    for (auto &h : j["holes"].a) { s.hole_at.push_back(V(h[0].num(), h[1].num())); s.hole_d.push_back(h[2].num()); }
    for (auto &k : j["keepouts"].a) { Keepout ko; ko.layers = k.has("layers") ? layer_bits(k["layers"], s) : 7; ko.poly = vecs(k["poly"]); s.keepouts.push_back(ko); }
    for (auto &c : j["copper"].a) {
        CopperIn cu; cu.net = c["net"].str();
        if (c.has("via")) { cu.via = true; cu.at = vec(c["via"]); cu.size = c["size"].num(0.45); cu.layers = 7; }
        else { cu.layers = layer_bits(js::Value(), s); cu.layers = 0; for (int k = 0; k < 3; ++k) if (c["layer"].str() == s.layer_names[k]) cu.layers = 1 << k; cu.width = c["width"].num(0.2); for (auto &p : c["path"].a) cu.path.p.push_back(prim_of(p)); }
        s.copper.push_back(cu);
    }
    s.chart = chart_spec_from_json(j["chart"]);
    if (j.has("field")) s.field = field_spec_from_json(j["field"]);
    for (auto &m : j["marked"].a) s.marked.push_back(m.str());
    if (j.has("power_net")) s.power_net = j["power_net"].str();
    if (j.has("plane_nets")) for (auto &x : j["plane_nets"].a) s.plane_nets.push_back(x.str());
    if (j.has("track_nets")) for (auto &x : j["track_nets"].a) s.track_nets.push_back(x.str());
    if (j.has("parts")) for (auto &x : j["parts"].a) { PartIn pi; pi.ref = x["ref"].str(); if (x.has("fixed")) pi.fixed = x["fixed"].b ? 1 : 0; if (x.has("courtyard")) pi.courtyard = vecs(x["courtyard"]); pi.max_move = x["max_move"].num(-1); pi.back = x.has("side") && x["side"].str() == "B"; if (x.has("keep_clear")) pi.keep_clear = x["keep_clear"].b ? 1 : 0; s.parts.push_back(pi); }
    if (j.has("swappable")) for (auto &g : j["swappable"].a) { SwapGroup sg; sg.ref = g["ref"].str(); for (auto &x : g["pins"].a) sg.pins.push_back(x.str()); s.swappable.push_back(sg); }
    const js::Value &o = j["options"];
    s.opt.front_join = o["front_join"].num(3.0); s.opt.dogleg = o["dogleg"].boolean(true); s.opt.either = o["either"].boolean(true);
    s.opt.front_hops = o["front_hops"].boolean(true); s.opt.fan = o["fan"].boolean(true); s.opt.tree = o["tree"].boolean(true);
    s.opt.radius = o["radius"].num(0.5); s.opt.fan_radius = o["fan_radius"].num(0.3); s.opt.fan_slope = o["fan_slope"].num(0.6);
    s.opt.rounds = (int)o["rounds"].num(2); s.opt.tail_bias = o["tail_bias"].num(0); s.opt.tail_ref = o["tail_ref"].str();
    s.opt.via_cost = o["via_cost"].num(2.0);
    s.opt.incremental = (int)o["incremental"].num(0); s.opt.field_rounds = (int)o["field_rounds"].num(2); s.opt.ground_learned = o.has("ground_learned") ? o["ground_learned"].b : true; s.opt.retry_margin = o["retry_margin"].num(3.0);
    s.opt.lazy_either = o.has("lazy_either") ? o["lazy_either"].b : true; s.opt.steady = o["steady"].num(4.0); s.opt.spine_budget = (int)o["spine_budget"].num(120);
    s.opt.round_joins = o.has("round_joins") ? o["round_joins"].b : true; s.opt.join_radius = o["join_radius"].num(0.5);
    s.opt.egress = o.has("egress") ? o["egress"].b : true; s.opt.ground_matched = o.has("ground_matched") ? o["ground_matched"].b : false; s.opt.egress_guard = o.has("egress_guard") ? o["egress_guard"].b : false; s.opt.egress_reach = o["egress_reach"].num(2.5); s.opt.drag_rounds = (int)o["drag_rounds"].num(1); s.opt.rescue = o.has("rescue") ? o["rescue"].b : true; s.opt.rescue_rounds = (int)o["rescue_rounds"].num(0); s.opt.hub_inner_to_part = o.has("hub_inner_to_part") ? o["hub_inner_to_part"].b : true; s.opt.hub_escape = o.has("hub_escape") ? o["hub_escape"].b : false; s.opt.front_escape = (int)o["front_escape"].num(0); s.opt.centre_ring = o.has("centre_ring") ? o["centre_ring"].b : false; s.opt.hub_escape_ring = o.has("hub_escape_ring") ? o["hub_escape_ring"].b : false;
    s.opt.escape = o.has("escape") ? o["escape"].b : false; s.opt.escape_all = o.has("escape_all") ? o["escape_all"].b : false; s.opt.escape_soft = o.has("escape_soft") ? o["escape_soft"].b : true; s.opt.negotiate = (int)o["negotiate"].num(4); s.opt.negotiate_tries = (int)o["negotiate_tries"].num(12); s.opt.drag_negotiate_tries = (int)o["drag_negotiate_tries"].num(0); s.opt.drag_egress = o.has("drag_egress") ? o["drag_egress"].b : false; s.opt.round_patience = (int)o["round_patience"].num(0); s.opt.restarts = (int)o["restarts"].num(0); s.opt.pin_orders = (int)o["pin_orders"].num(0); s.opt.restart_vias = o.has("restart_vias") ? o["restart_vias"].b : true; s.opt.history = o["history"].num(1); s.opt.history_rounds = (int)o["history_rounds"].num(12); s.opt.quick_retries = o.has("quick_retries") ? o["quick_retries"].b : true; s.opt.quick_first = o.has("quick_first") ? o["quick_first"].b : true; s.opt.chart_rounds = (int)o["chart_rounds"].num(2); s.opt.budget_s = o["budget_s"].num(0); s.opt.keep_back_clear = o.has("keep_back_clear") ? o["keep_back_clear"].b : false; s.opt.plane_min_pads = (int)o["plane_min_pads"].num(8); s.opt.plane_grow = o["plane_grow"].num(3.0); s.opt.plane_neck = o["plane_neck"].num(0.3); s.opt.plane_min_width = o["plane_min_width"].num(0.2); s.opt.min_connection_width = o["min_connection_width"].num(0); s.opt.plane_background_width = o["plane_background_width"].num(1.0); s.opt.plane_bridge = o["plane_bridge"].num(0.4); s.opt.plane_sliver = o["plane_sliver"].num(1.0); s.opt.plane_antipad_gap = o["plane_antipad_gap"].num(0); s.opt.plane_close = o["plane_close"].num(4.0); s.opt.wide_search = o.has("wide_search") ? o["wide_search"].b : false; s.opt.negotiate_history = o.has("negotiate_history") ? o["negotiate_history"].b : false; s.opt.keep_escapes = o.has("keep_escapes") ? o["keep_escapes"].b : false; s.opt.negotiate_near = o.has("negotiate_near") ? o["negotiate_near"].b : false; s.opt.maze_last = o.has("maze_last") ? o["maze_last"].b : true; s.opt.maze_res = o["maze_res"].num(0.05); s.opt.maze_grow = o["maze_grow"].num(6.0); s.opt.maze_budget = (long)o["maze_budget"].num(1500000); s.opt.maze_soft = o["maze_soft"].num(4); s.opt.maze_depth = (int)o["maze_depth"].num(2); s.opt.maze_calls = (int)o["maze_calls"].num(40); s.opt.maze_rails = o.has("maze_rails") ? o["maze_rails"].b : true; s.opt.neck_rails = o.has("neck_rails") ? o["neck_rails"].b : true; s.opt.ground_maze_first = o.has("ground_maze_first") ? o["ground_maze_first"].b : true; s.opt.maze_bands = o.has("maze_bands") ? o["maze_bands"].b : true; s.opt.maze_plane_vias = o.has("maze_plane_vias") ? o["maze_plane_vias"].b : true; s.opt.front_way = o["front_way"].num(0.6); s.opt.front_way_signals = o.has("front_way_signals") ? o["front_way_signals"].b : false; s.opt.maze_ground_reach = o["maze_ground_reach"].num(3.0); s.opt.maze_weight = o["maze_weight"].num(1.0); s.opt.maze_cross_rails = o.has("maze_cross_rails") ? o["maze_cross_rails"].b : true; s.opt.maze_first = o.has("maze_first") ? o["maze_first"].b : true; s.opt.maze_orders = (int)o["maze_orders"].num(24); s.opt.maze_order_calls = (int)o["maze_order_calls"].num(40); s.opt.moves = o.has("moves") ? o["moves"].b : true; s.opt.move_max = o["move_max"].num(2.0); s.opt.move_reach = o["move_reach"].num(2.5); s.opt.move_trials = (int)o["move_trials"].num(8); s.opt.move_parts = (int)o["move_parts"].num(2); s.opt.maze_soft_weight = o["maze_soft_weight"].num(3); s.opt.maze_escape_len = o["maze_escape_len"].num(0.8); s.opt.maze_cells = o["maze_cells"].num(600000); s.opt.maze_halo = o["maze_halo"].num(0.6); s.opt.maze_halo_cost = o["maze_halo_cost"].num(2);
    s.opt.ground_first = o.has("ground_first") ? o["ground_first"].b : false; s.opt.front_rails = o["front_rails"].num(0);
    s.opt.ground_front = o.has("ground_front") ? o["ground_front"].b : true; s.opt.ground_front_reach = o["ground_front_reach"].num(8.0); if (!s.opt.rescue) s.opt.rescue_rounds = 0;
    return s;
}

static js::Value P2(V p) { js::Value a = js::Value::array(); a.push(p.x); a.push(p.y); return a; }

js::Value prim_json(const Prim &q) {
    js::Value o = js::Value::object(); js::Value a = js::Value::array();
    if (!q.arc) { a.push(q.a.x); a.push(q.a.y); a.push(q.b.x); a.push(q.b.y); o.set("line", a); return o; }
    V m = q.at(0.5);
    for (V p : {q.a, m, q.b}) { a.push(p.x); a.push(p.y); }
    o.set("arc", a);
    js::Value c = js::Value::array(); c.push(q.c.x); c.push(q.c.y); c.push(q.r); o.set("center_r", c);
    return o;
}

js::Value plan_to_json(const Plan &p, const Scene &s) {
    js::Value j = js::Value::object();
    j.set("version", 1);
    char dg[32]; snprintf(dg, sizeof dg, "%016llx", (unsigned long long)p.digest); j.set("digest", dg);
    j.set("chart", p.chart_name);
    js::Value sum = js::Value::object();
    sum.set("connections", p.done + p.joined); sum.set("done", p.done); sum.set("joined", p.joined);
    sum.set("signal_connections_of", p.signal_conn_of); sum.set("rounds", p.rounds); sum.set("retried", p.retried); sum.set("copper_unjoined", p.copper_unjoined); sum.set("ground_pads", p.ground_pads); sum.set("ground_unjoined", p.ground_unjoined); sum.set("ground_fronted", p.ground_fronted); sum.set("joins", p.joins); sum.set("joins_rounded", p.joins_rounded);
    j.set("summary", sum);
    js::Value room = js::Value::object();
    room.set("lanes_busiest_cut", p.lanes_busiest_cut); room.set("lanes_room_there", p.lanes_room_there);
    room.set("hops_busiest_cut", p.hops_busiest_cut); room.set("hops_room_there", p.hops_room_there);
    j.set("room", room);
    js::Value nets = js::Value::array();
    for (auto &n : p.nets) {
        js::Value o = js::Value::object();
        o.set("name", n.name); o.set("class", n.cls);
        o.set("terminals", n.terminals); o.set("joined", n.joined); o.set("attached", n.attached);
        o.set("spines", n.spines); o.set("branches", n.branches); o.set("doglegs", n.doglegs);
        if (n.marked) { o.set("marked", true); o.set("marked_ok", n.marked_ok); }
        if (n.spine_view >= 0) { o.set("spine", n.spine_view ? "hop" : "lane"); o.set("spine_level", n.spine_level); }
        js::Value tr = js::Value::array();
        for (auto &t : n.tracks) {
            js::Value x = js::Value::object(); x.set("layer", s.layer_names[t.layer]); x.set("width", t.width);
            js::Value pp = js::Value::array(); for (auto &q : t.path.p) pp.push(prim_json(q));
            x.set("path", pp); tr.push(x);
        }
        o.set("tracks", tr);
        js::Value vs = js::Value::array();
        for (auto &v : n.vias) { js::Value x = js::Value::object(); x.set("at", P2(v.at)); x.set("kind", v.kind); vs.push(x); }
        o.set("vias", vs);
        js::Value dots = js::Value::array();
        for (auto &v : n.vias) if (v.kind == "dot" || v.kind == "power") dots.push(P2(v.at));
        o.set("dots", dots);
        nets.push(o);
    }
    j.set("nets", nets);
    js::Value lo = js::Value::array();
    for (auto &l : p.left_out) {
        js::Value o = js::Value::object(); o.set("net", l.net); o.set("missing", l.missing); o.set("reason", l.reason);
        if (!l.ref.empty()) { o.set("ref", l.ref); o.set("pad", l.pad); }
        lo.push(o);
    }
    j.set("left_out", lo);
    { js::Value pls = js::Value::array();
      for (auto &q : p.planes) { js::Value o = js::Value::object(); o.set("net", q.net); o.set("layer", q.layer); o.set("pads", q.pads); o.set("unjoined", q.unjoined);
          if (!q.outline.empty()) { js::Value ol = js::Value::array(); for (auto &poly : q.outline) ol.push(pts_json(poly)); o.set("outline", ol);
              bool anyh = false; for (auto &hs : q.holes) if (!hs.empty()) anyh = true;
              if (anyh) { js::Value hl = js::Value::array(); for (auto &hs : q.holes) { js::Value h1 = js::Value::array(); for (auto &H : hs) h1.push(pts_json(H)); hl.push(h1); } o.set("holes", hl); } o.set("priority", q.priority); o.set("width", q.width); o.set("area_mm2", q.area); }
          else if (!q.holes.empty() && !q.holes[0].empty()) { js::Value hl = js::Value::array(), h1 = js::Value::array(); for (auto &H : q.holes[0]) h1.push(pts_json(H)); hl.push(h1); o.set("holes", hl); }   // (the background's plugs)
          if (q.pieces > 0) { o.set("pieces", q.pieces); o.set("min_width", q.min_width); }
          if (!q.necks.empty()) { js::Value nl = js::Value::array(); for (auto &[at, w] : q.necks) { js::Value o2 = js::Value::object(); o2.set("at", P2(at)); o2.set("width", w); nl.push(o2); } o.set("necks", nl); }
          if (!q.thin.empty()) { js::Value nl = js::Value::array(); for (auto &[at, w] : q.thin) { js::Value o2 = js::Value::object(); o2.set("at", P2(at)); o2.set("width", w); nl.push(o2); } o.set("thin", nl); }
          if (!q.note.empty()) o.set("note", q.note); pls.push(o); }
      j.set("planes", pls); }
    { js::Value nk = js::Value::array();
      for (auto &q : p.necks) { js::Value o = js::Value::object(); o.set("net", q.net); o.set("width", q.width); o.set("neck", q.neck); o.set("length", q.length); nk.push(o); }
      j.set("necks", nk); }
    { js::Value sk = js::Value::array(); for (auto &x : p.skipped) sk.push(x); j.set("skipped", sk); }
    {   // the parts moved (apply to the footprints: move by dx, dy mm, turn by rotate degrees about the footprint's origin)
        js::Value mv = js::Value::array();
        for (auto &m : p.moves) { js::Value o = js::Value::object(); o.set("ref", m.ref); o.set("dx", m.dx); o.set("dy", m.dy); o.set("rotate", m.rotate); o.set("reason", m.reason); mv.push(o); }
        j.set("moves", mv);
    }
    js::Value fans = js::Value::array();
    for (auto &f : p.fans) {
        js::Value o = js::Value::object(); o.set("ref", f.ref);
        js::Value pins = js::Value::array(), nn = js::Value::array();
        for (auto &x : f.pins) pins.push(x);
        for (auto &x : f.nets) nn.push(x);
        o.set("pins", pins); o.set("nets", nn);
        js::Value pat = js::Value::array(); pat.push(f.sg); pat.push(f.s); pat.push(f.slide); o.set("pattern", pat);
        o.set("fits", f.fits); o.set("depths", f.depths); fans.push(o);
    }
    j.set("fans", fans);
    if (!p.problems.empty() || p.lanes_built) {
        js::Value pr = js::Value::array();
        for (auto &q : p.problems) {
            js::Value o = js::Value::object(); o.set("kind", q.kind); o.set("at", P2(q.at)); o.set("level", q.level);
            if (q.count) o.set("count", q.count);
            o.set("what", q.what); pr.push(o);
        }
        j.set("problems", pr);
        js::Value gi = js::Value::object(); gi.set("lanes_built", p.lanes_built); gi.set("lane_build_s", p.lane_build_s); j.set("grid", gi);
        js::Value bs = js::Value::array();
        for (auto &b : p.bands) {
            js::Value o = js::Value::object(); o.set("band", b.band); o.set("from", b.from); o.set("to", b.to); o.set("lanes", b.lanes); o.set("pitch", b.pitch);
            js::Value pd = js::Value::array(); pd.push(b.alpha_plus); pd.push(b.alpha_minus); o.set("peel_deg", pd);
            o.set("ring_pitch", b.ring_pitch); o.set("first_ring", b.first_ring); o.set("arc_r_min", b.r_min); o.set("arc_r_max", b.r_max);
            o.set("funnel_mm", b.funnel_len); o.set("hub_order_crossings", b.hub_order_crossings); o.set("fan_order_crossings", b.fan_order_crossings); o.set("fan_far_row", b.fan_far); if (b.peeled) o.set("peeled", b.peeled);
            js::Value nt = js::Value::array(); for (auto &x : b.notes) nt.push(x); o.set("notes", nt);
            js::Value cr = js::Value::array();
            for (auto &c : b.crossings) { js::Value x = js::Value::object(); x.set("over", c.over); x.set("under", c.under); x.set("at", P2(c.at)); x.set("resolved", "spoke under the band"); cr.push(x); }
            o.set("crossings", cr);
            auto sw = [&](const std::vector<PinSwap> &v) {
                js::Value a = js::Value::array();
                for (auto &w : v) { js::Value x = js::Value::object(); x.set("kind", w.kind); x.set("ref", w.ref); js::Value pp = js::Value::array(); pp.push(w.pin_a); pp.push(w.pin_b); x.set("pins", pp);
                    js::Value nn = js::Value::array(); nn.push(w.net_a); nn.push(w.net_b); x.set("nets", nn); x.set("removes", w.removes); x.set("after", w.after); a.push(x); }
                return a;
            };
            o.set("swaps", sw(b.swaps)); o.set("swap_plan", sw(b.swap_plan)); o.set("crossings_after_plan", b.crossings_after_plan);
            bs.push(o);
        }
        if (!p.bands.empty()) j.set("bands", bs);
    }
    {
        js::Value pl = js::Value::object(); pl.set("removed_pct", p.plane.removed_pct); pl.set("longest_run_mm", p.plane.longest_run_mm);
        pl.set("run_from", P2(p.plane.run_from)); pl.set("run_to", P2(p.plane.run_to)); pl.set("antipads", p.plane.antipads); pl.set("merged_groups", p.plane.merged_groups);
        pl.set("layer", s.layer_names[3]); j.set("plane", pl);
    }
    for (int which = 0; which < 2; ++which) {
        const EgressReport &e = which ? p.egress_board : p.egress;
        js::Value o = js::Value::object(); o.set("demands", e.demands); o.set("matched", e.matched); o.set("sites", e.sites);
        o.set("ground_demands", e.ground_demands); o.set("ground_matched", e.ground_matched); o.set("site_pitch", e.site_pitch); o.set("secs", e.secs);
        js::Value t = js::Value::array();
        for (auto &x : e.tight) { js::Value a = js::Value::object(); a.set("ref", x.ref); a.set("pad", x.num); a.set("net", x.net); a.set("at", P2(x.at)); a.set("sites", x.sites); a.set("why", x.why); t.push(a); }
        o.set("tight", t);
        js::Value ts = js::Value::array();
        for (auto &x : e.tight_sets) { js::Value a = js::Value::object(); js::Value ps = js::Value::array(); for (auto &n : x.pads) ps.push(n); a.set("pads", ps);
            js::Value ss = js::Value::array(); for (auto &q : x.sites) ss.push(P2(q)); a.set("sites", ss); a.set("at", P2(x.at)); ts.push(a); }
        o.set("tight_sets", ts);
        js::Value mt = js::Value::array();   // each matched pad and its site
        for (auto &[pi, q] : e.match) if (pi >= 0 && pi < (int)s.pads.size()) { js::Value a = js::Value::array(); a.push(s.pads[pi].ref); a.push(s.pads[pi].num); a.push(q.x); a.push(q.y); mt.push(a); }
        o.set("match", mt);
        if (!which && p.egress_stale) o.set("stale", true);   // a drag's step: the plan before the drag's
        j.set(which ? "egress_board" : "egress", o);
    }
    {
        if (!p.wide.empty()) { js::Value w = js::Value::array(); for (auto &x : p.wide) w.push(x); j.set("wide", w); }
    }
    js::Value tm = js::Value::object();
    for (auto &[k, v] : p.timing) tm.set(k, v);
    j.set("timing_s", tm);
    return j;
}

// ---- the scene written back: scene_from_json(scene_to_json(s)) is s, every double to the bit (written with
// js::dump_exact; arcs carry their centre and turn as well as their three points)
static js::Value P2x(V p) { js::Value a = js::Value::array(); a.push(p.x); a.push(p.y); return a; }
static js::Value prim_exact(const Prim &q) {
    js::Value o = js::Value::object(); js::Value a = js::Value::array();
    if (!q.arc) { a.push(q.a.x); a.push(q.a.y); a.push(q.b.x); a.push(q.b.y); o.set("line", a); return o; }
    V m = q.at(0.5); for (V p : {q.a, m, q.b}) { a.push(p.x); a.push(p.y); }
    o.set("arc", a); js::Value c = js::Value::array(); c.push(q.c.x); c.push(q.c.y); c.push(q.sw > 0 ? 1 : -1); o.set("c", c);
    return o;
}
static js::Value pts_json(const std::vector<V> &v) { js::Value a = js::Value::array(); for (V p : v) a.push(P2x(p)); return a; }
static js::Value prims_json(const std::vector<Prim> &v) { js::Value a = js::Value::array(); for (auto &q : v) a.push(prim_exact(q)); return a; }
static js::Value layers_json(int bits, const Scene &s) { js::Value a = js::Value::array(); for (int k = 0; k < 3; ++k) if (bits & (1 << k)) a.push(s.layer_names[k]); return a; }

js::Value scene_to_json(const Scene &s) {
    js::Value j = js::Value::object();
    j.set("version", 1); j.set("units", "mm");
    j.set("outline", prims_json(s.outline));
    js::Value L = js::Value::object(); L.set("front", s.layer_names[0]); L.set("lane", s.layer_names[1]); L.set("hop", s.layer_names[2]); L.set("ground", s.layer_names[3]); if (!s.power_layer.empty()) L.set("power", s.power_layer); j.set("layers", L);
    if (!s.power_net.empty()) j.set("power_net", s.power_net);
    if (!s.plane_nets.empty()) { js::Value a = js::Value::array(); for (auto &x : s.plane_nets) a.push(x); j.set("plane_nets", a); }
    if (!s.track_nets.empty()) { js::Value a = js::Value::array(); for (auto &x : s.track_nets) a.push(x); j.set("track_nets", a); }
    js::Value R = js::Value::object(); R.set("track", s.rules.track); R.set("clearance", s.rules.clearance); R.set("via", s.rules.via);
    R.set("drill", s.rules.drill); R.set("edge", s.rules.edge); R.set("hole_clearance", s.rules.hole_clearance); j.set("rules", R);
    js::Value nets = js::Value::array();
    for (auto &n : s.nets) { js::Value o = js::Value::object(); o.set("name", n.name); o.set("class", n.cls == NetIn::RAIL ? "rail" : n.cls == NetIn::GROUND ? "ground" : "signal"); if (n.width != 0) o.set("width", n.width); if (n.clearance > 0) o.set("clearance", n.clearance); nets.push(o); }
    j.set("nets", nets);
    js::Value pads = js::Value::array();
    for (auto &q : s.pads) {
        js::Value o = js::Value::object(); o.set("ref", q.ref); o.set("num", q.num); o.set("net", q.net);
        o.set("at", P2x(V(q.x, q.y))); o.set("fp", P2x(V(q.fx, q.fy))); o.set("size", P2x(V(q.w, q.h))); o.set("tht", q.tht);
        if (q.clearance > 0) o.set("clearance", q.clearance);
        if (q.back) o.set("side", "B");
        js::Value g = js::Value::object();
        if (q.kind == PadIn::CIRCLE) { js::Value c = js::Value::array(); c.push(q.a.x); c.push(q.a.y); c.push(q.r); g.set("circle", c); }
        else if (q.kind == PadIn::OVAL) { js::Value c = js::Value::array(); c.push(q.a.x); c.push(q.a.y); c.push(q.b.x); c.push(q.b.y); c.push(q.r); g.set("oval", c); }
        else { g.set("poly", pts_json(q.poly)); if (q.r != 0) g.set("r", q.r); }
        o.set("shape", g); pads.push(o);
    }
    j.set("pads", pads);
    js::Value holes = js::Value::array(); for (size_t i = 0; i < s.hole_at.size(); ++i) { js::Value h = js::Value::array(); h.push(s.hole_at[i].x); h.push(s.hole_at[i].y); h.push(s.hole_d[i]); holes.push(h); }
    j.set("holes", holes);
    js::Value kos = js::Value::array(); for (auto &k : s.keepouts) { js::Value o = js::Value::object(); o.set("layers", layers_json(k.layers, s)); o.set("poly", pts_json(k.poly)); kos.push(o); }
    j.set("keepouts", kos);
    js::Value cu = js::Value::array();
    for (auto &c : s.copper) {
        js::Value o = js::Value::object(); o.set("net", c.net);
        if (c.via) { o.set("via", P2x(c.at)); o.set("size", c.size); }
        else { int L0 = 0; for (int k = 0; k < 3; ++k) if (c.layers & (1 << k)) { L0 = k; break; } o.set("layer", s.layer_names[L0]); o.set("width", c.width); o.set("path", prims_json(c.path.p)); }
        cu.push(o);
    }
    j.set("copper", cu);
    auto chart = [&](const ChartSpec &c) {
        js::Value o = js::Value::object(); o.set("type", c.type); o.set("angle", c.angle); o.set("origin", P2x(c.origin)); o.set("at", P2x(c.at)); o.set("R0", c.R0);
        if (!c.points.empty()) o.set("points", pts_json(c.points));
        o.set("tol", c.tol);
        if (!c.polyline.empty()) o.set("polyline", pts_json(c.polyline));
        o.set("radius", c.radius);
        if (!c.pieces.empty()) o.set("pieces", prims_json(c.pieces));
        o.set("vmin", c.vmin);
        js::Value pl = js::Value::object(); pl.set("at", P2x(c.place_at)); pl.set("rotate", c.place_rotate); pl.set("scale", c.place_scale); o.set("placement", pl);
        return o;
    };
    j.set("chart", chart(s.chart));
    if (!s.field.empty()) {
        js::Value f = js::Value::object(); f.set("blend", s.field.blend); f.set("least_radius", s.field.least_radius);
        js::Value sh = js::Value::array();
        for (auto &x : s.field.shapes) {
            js::Value o = js::Value::object(); o.set("id", x.id); o.set("type", x.type); o.set("at", P2x(x.at)); o.set("R0", x.R0);
            if (!x.points.empty()) o.set("points", pts_json(x.points));
            if (!x.polyline.empty()) o.set("polyline", pts_json(x.polyline));
            o.set("radius", x.radius); o.set("tol", x.tol);
            if (!x.pieces.empty()) o.set("pieces", prims_json(x.pieces));
            js::Value e = js::Value::array(); e.push(x.round0 ? "round" : "open"); e.push(x.round1 ? "round" : "open"); o.set("ends", e);
            o.set("inner", x.inner);
            if (x.strength != 1) o.set("strength", x.strength);
            if (x.band.on) {
                js::Value b = js::Value::object();
                if (x.band.fit) b.set("lanes", "fit"); else b.set("lanes", x.band.lanes);
                b.set("pitch", x.band.pitch); js::Value bn = js::Value::array(); for (auto &n : x.band.nets) bn.push(n); b.set("nets", bn);
                o.set("band", b);
            }
            sh.push(o);
        }
        f.set("shapes", sh);
        js::Value ga = js::Value::array();
        for (auto &g : s.field.gathers) {
            js::Value o = js::Value::object(); o.set("id", g.id); o.set("from", g.from); o.set("to", g.to); o.set("blend", g.blend);
            o.set("ring_pitch", g.ring_pitch); o.set("first_ring", g.first_ring); o.set("approach", g.approach);
            if (g.peel) o.set("peel", true);
            if (!g.nets.empty()) { js::Value nn = js::Value::array(); for (auto &n : g.nets) nn.push(n); o.set("nets", nn); }
            ga.push(o);
        }
        f.set("gathers", ga);
        j.set("field", f);
    }
    js::Value mk = js::Value::array(); for (auto &m : s.marked) mk.push(m); j.set("marked", mk);
    if (!s.parts.empty()) { js::Value ps = js::Value::array(); for (auto &x : s.parts) { js::Value o = js::Value::object(); o.set("ref", x.ref); if (x.fixed >= 0) o.set("fixed", x.fixed == 1); if (!x.courtyard.empty()) o.set("courtyard", pts_json(x.courtyard)); if (x.max_move >= 0) o.set("max_move", x.max_move); if (x.back) o.set("side", "B"); if (x.keep_clear >= 0) o.set("keep_clear", x.keep_clear == 1); ps.push(o); } j.set("parts", ps); }
    if (!s.swappable.empty()) { js::Value sw = js::Value::array(); for (auto &g : s.swappable) { js::Value o = js::Value::object(); o.set("ref", g.ref); js::Value ps = js::Value::array(); for (auto &x : g.pins) ps.push(x); o.set("pins", ps); sw.push(o); } j.set("swappable", sw); }
    const Options &op = s.opt; js::Value o = js::Value::object();
    o.set("front_join", op.front_join); o.set("dogleg", op.dogleg); o.set("either", op.either); o.set("front_hops", op.front_hops); o.set("fan", op.fan); o.set("tree", op.tree);
    o.set("radius", op.radius); o.set("fan_radius", op.fan_radius); o.set("fan_slope", op.fan_slope); o.set("rounds", op.rounds);
    o.set("tail_bias", op.tail_bias); o.set("tail_ref", op.tail_ref); o.set("via_cost", op.via_cost);
    o.set("field_rounds", op.field_rounds); o.set("incremental", op.incremental); o.set("retry_margin", op.retry_margin); o.set("ground_learned", op.ground_learned);
    o.set("lazy_either", op.lazy_either); o.set("spine_budget", op.spine_budget); o.set("rescue", op.rescue); o.set("rescue_rounds", op.rescue_rounds);
    o.set("drag_rounds", op.drag_rounds); o.set("steady", op.steady); o.set("round_joins", op.round_joins); o.set("join_radius", op.join_radius);
    o.set("egress", op.egress); o.set("ground_matched", op.ground_matched); o.set("egress_guard", op.egress_guard); o.set("egress_reach", op.egress_reach);
    o.set("hub_inner_to_part", op.hub_inner_to_part); o.set("hub_escape", op.hub_escape); o.set("front_escape", op.front_escape); o.set("centre_ring", op.centre_ring);
    o.set("hub_escape_ring", op.hub_escape_ring); o.set("escape", op.escape); o.set("escape_all", op.escape_all); o.set("escape_soft", op.escape_soft);
    o.set("negotiate", op.negotiate); o.set("negotiate_tries", op.negotiate_tries); o.set("drag_negotiate_tries", op.drag_negotiate_tries); o.set("drag_egress", op.drag_egress); o.set("round_patience", op.round_patience); o.set("restarts", op.restarts); o.set("pin_orders", op.pin_orders); o.set("restart_vias", op.restart_vias); o.set("history", op.history); o.set("history_rounds", op.history_rounds); o.set("quick_retries", op.quick_retries); o.set("quick_first", op.quick_first); o.set("chart_rounds", op.chart_rounds); o.set("budget_s", op.budget_s); o.set("keep_back_clear", op.keep_back_clear); o.set("plane_min_pads", op.plane_min_pads); o.set("plane_grow", op.plane_grow); o.set("plane_neck", op.plane_neck); o.set("plane_min_width", op.plane_min_width); o.set("min_connection_width", op.min_connection_width); o.set("plane_background_width", op.plane_background_width); o.set("plane_bridge", op.plane_bridge); o.set("plane_sliver", op.plane_sliver); o.set("plane_antipad_gap", op.plane_antipad_gap); o.set("plane_close", op.plane_close); o.set("wide_search", op.wide_search); o.set("negotiate_history", op.negotiate_history); o.set("keep_escapes", op.keep_escapes); o.set("negotiate_near", op.negotiate_near); o.set("maze_last", op.maze_last); o.set("maze_res", op.maze_res); o.set("maze_grow", op.maze_grow); o.set("maze_budget", (double)op.maze_budget); o.set("maze_soft", op.maze_soft); o.set("maze_depth", op.maze_depth); o.set("maze_calls", op.maze_calls); o.set("maze_rails", op.maze_rails); o.set("neck_rails", op.neck_rails); o.set("ground_maze_first", op.ground_maze_first); o.set("maze_bands", op.maze_bands); o.set("maze_plane_vias", op.maze_plane_vias); o.set("front_way", op.front_way); o.set("front_way_signals", op.front_way_signals); o.set("maze_ground_reach", op.maze_ground_reach); o.set("maze_weight", op.maze_weight); o.set("maze_cross_rails", op.maze_cross_rails); o.set("maze_first", op.maze_first); o.set("maze_orders", op.maze_orders); o.set("maze_order_calls", op.maze_order_calls); o.set("moves", op.moves); o.set("move_max", op.move_max); o.set("move_reach", op.move_reach); o.set("move_trials", op.move_trials); o.set("move_parts", op.move_parts); o.set("maze_soft_weight", op.maze_soft_weight); o.set("maze_escape_len", op.maze_escape_len); o.set("maze_cells", op.maze_cells); o.set("maze_halo", op.maze_halo); o.set("maze_halo_cost", op.maze_halo_cost); o.set("ground_first", op.ground_first); o.set("front_rails", op.front_rails); o.set("ground_front", op.ground_front); o.set("ground_front_reach", op.ground_front_reach);
    j.set("options", o);
    return j;
}
std::string scene_json_text(const Scene &s, int indent) { return js::dump_exact(scene_to_json(s), indent); }

std::string plan_json_text(const std::string &scene_text, int indent) {
    js::Value sj = js::parse(scene_text);
    Scene s = scene_from_json(sj);
    Plan p = plan(s);
    return js::dump(plan_to_json(p, s), indent);
}

}  // namespace fp
