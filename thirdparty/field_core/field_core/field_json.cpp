// field_json.cpp: the JSON edges: a scene from JSON, a plan to JSON (shapes in field/SCENE.md).
#include "field_json.h"
#include <cstdio>
#include <stdexcept>

namespace fp {

static V vec(const js::Value &a) { return V(a[0].num(), a[1].num()); }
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
    const js::Value &R = j["rules"];
    s.rules.track = R["track"].num(0.2); s.rules.clearance = R["clearance"].num(0.14); s.rules.via = R["via"].num(0.45);
    s.rules.drill = R["drill"].num(0.2); s.rules.edge = R["edge"].num(0.5); s.rules.hole_clearance = R["hole_clearance"].num(0.15);
    for (auto &n : j["nets"].a) {
        NetIn ni; ni.name = n["name"].str(); const std::string &c = n["class"].str();
        ni.cls = c == "rail" ? NetIn::RAIL : c == "ground" ? NetIn::GROUND : NetIn::SIGNAL; ni.width = n["width"].num(0);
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
    if (j.has("swappable")) for (auto &g : j["swappable"].a) { SwapGroup sg; sg.ref = g["ref"].str(); for (auto &x : g["pins"].a) sg.pins.push_back(x.str()); s.swappable.push_back(sg); }
    const js::Value &o = j["options"];
    s.opt.front_join = o["front_join"].num(3.0); s.opt.dogleg = o["dogleg"].boolean(true); s.opt.either = o["either"].boolean(true);
    s.opt.front_hops = o["front_hops"].boolean(true); s.opt.fan = o["fan"].boolean(true); s.opt.tree = o["tree"].boolean(true);
    s.opt.radius = o["radius"].num(0.5); s.opt.fan_radius = o["fan_radius"].num(0.3); s.opt.fan_slope = o["fan_slope"].num(0.6);
    s.opt.rounds = (int)o["rounds"].num(2); s.opt.tail_bias = o["tail_bias"].num(0); s.opt.tail_ref = o["tail_ref"].str();
    s.opt.via_cost = o["via_cost"].num(2.0);
    s.opt.incremental = (int)o["incremental"].num(0); s.opt.field_rounds = (int)o["field_rounds"].num(6); s.opt.ground_learned = o.has("ground_learned") ? o["ground_learned"].b : true; s.opt.retry_margin = o["retry_margin"].num(3.0);
    s.opt.lazy_either = o.has("lazy_either") ? o["lazy_either"].b : true; s.opt.steady = o["steady"].num(4.0); s.opt.spine_budget = (int)o["spine_budget"].num(120);
    s.opt.round_joins = o.has("round_joins") ? o["round_joins"].b : true; s.opt.join_radius = o["join_radius"].num(0.5); s.opt.drag_rounds = (int)o["drag_rounds"].num(1); s.opt.rescue = o.has("rescue") ? o["rescue"].b : true; s.opt.rescue_rounds = (int)o["rescue_rounds"].num(3); s.opt.hub_inner_to_part = o.has("hub_inner_to_part") ? o["hub_inner_to_part"].b : true;
    s.opt.escape = o.has("escape") ? o["escape"].b : false; s.opt.escape_all = o.has("escape_all") ? o["escape_all"].b : false; s.opt.escape_soft = o.has("escape_soft") ? o["escape_soft"].b : true; s.opt.negotiate = (int)o["negotiate"].num(4);
    s.opt.ground_first = o.has("ground_first") ? o["ground_first"].b : false;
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
    js::Value tm = js::Value::object();
    for (auto &[k, v] : p.timing) tm.set(k, v);
    j.set("timing_s", tm);
    return j;
}

std::string plan_json_text(const std::string &scene_text, int indent) {
    js::Value sj = js::parse(scene_text);
    Scene s = scene_from_json(sj);
    Plan p = plan(s);
    return js::dump(plan_to_json(p, s), indent);
}

}  // namespace fp
