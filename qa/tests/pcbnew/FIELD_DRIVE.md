# FieldDrive: Route Field without its window

FieldDrive (`test_field_drive.cpp`) runs Route Field headless from a JSON job: a board in,
layer roles and settings, any number of hubs and strokes (tails, bands, round or open ends),
the blend, Route, DRC with the zones refilled, parts moved and nets changed (the field plans
again as the generator tool would), a save and load, and a real `.kicad_pcb` out with a
`status.json` beside it.

It drives the same code the tool does: `FIELD_EDITOR` for the gestures (shapes do not belong
to parts: a part moved leaves them where they are), `FieldBuildScene` for the board as the
planner sees it, the vendored core (`thirdparty/field_core`) for the plan, `FieldMakeCopper`
for the copper, and `PCB_ROUTE_FIELD` for the field kept on the board.

For one field routed from the command line (an agent's usual way), see `ROUTE_FIELD_CLI.md`:
`kicad-cli pcb route-field`, on the same code (`pcbnew/generators/route_field_run.*`).

## Run

    cd kicad-b/build
    nice -n 19 ninja -j6 qa_pcbnew
    FIELD_JOB=/abs/job.json ./qa/tests/pcbnew/qa_pcbnew --run_test=FieldDrive/Job --log_level=message

- `FIELD_JOB` names the job. Without it, `FieldDrive/Job` does nothing.
- `FIELD_OUT=/abs/dir`, when set, is the out folder whatever the job says.
- `--log_level=message` prints one line per step.
- The other `FieldDrive/*` cases run the checked-in jobs in `qa/data/pcbnew/field_test` (a
  small 4-layer board made by `make_field_board.py`), writing under `build/field_drive_out`
  (or `FIELD_TEST_OUT`). They run with every `--run_test='Pns*,BraidDrive,FieldDrive'`.
- `FieldDrive/Playground` runs the playground's field jobs (G474 two hubs blended, G474 and
  Dock Mini hub plus stroke, G474 hub with a banded tail, Keys Mini hub with an S tail and its
  band) against the core's numbers, from `FIELD_PLAYGROUND` or
  `~/Desktop/shieldy/Dev-Embedded/braid-experiments/field-playground`; skipped when absent.
  The playground's band jobs predate named band nets: the case runs a copy of each with its
  band's nets named (the nets the old part rule gave).
- Checked-in jobs since core ceb8eba: `drive_open_stroke.json` (hubs and a stroke open at both
  ends, the core's `field_test_open_stroke`: 12/12 signal, 3/3 rail), `drive_drag.json` (a warm
  drag of a hub and of the blend dial, each ending in a cold plan, then Route),
  `drive_keys_mini.json` (Keys Mini hub + S tail + band, 32/32 signal, 9/9 rail) and
  `drive_keys_peel.json` (the same with P9 beside the band and a peel to it, 32/32). The Keys
  Mini inputs are copies in `field_test/keys-mini/` (`keys-mini-peel` adds P9, taking `/MK8` and
  `/BR8` off J4 as the core's `keys_peel` fixture does).
- The power-plane stack (core 9a1f30b): `drive_dock_power.json` (Dock Mini, a hub on U1: +5V
  gets In2.Cu, 35/35 ground and 11/11 +5V pads joined, R1 moved 0.5 mm) and
  `drive_g474_power.json` (G474, a hub on U1: +3V3 gets In2.Cu, 46/46 and 28/28; the board's
  copy in `field_test/g474/`), each routed, DRC with the zones refilled (0 errors, nothing of
  the field's nets unconnected) and reloaded (`PowerPlaneDock`, `PowerPlaneG474`);
  `drive_dock_power_zone.json` pours VBUS_C on In2.Cu first and names no stack: the default is
  the power plane for VBUS_C (`PowerPlaneByDefault`).

## Job

Coordinates are absolute KiCad millimetres, as the board file and the GUI show them. JSON `//`
comments are allowed.

    {
      "board":     "in.kicad_pcb",         // relative paths: to the job file's folder
      "out_dir":   "dir",                  // optional; default ./field_drive_<job name>
      "out_board": "out.kicad_pcb",        // optional; relative: to out_dir
      "layers":    {"front": "F.Cu", "ground": "In1.Cu", "lane": "In2.Cu", "hop": "B.Cu"},
      "settings":  {"pitch": 0, "track": 0, "clearance": 0, "via": 0, "drill": 0,
                    "min_radius": 0.5, "hub_radius": 10, "bend_radius": 0,
                    "marked_nets": "USB_*", "marked_classes": "", "rounds": 4,
                    "move_parts": true, "budget_s": 60, "keep_back_clear": false,
                    "stack": "", "power_net": "", "plane_nets": "", "track_nets": "",
                    "plane_grow": 3, "plane_neck": 0.3, "plane_min_width": 0.2,
                    "plane_background_width": 1, "plane_bridge": 0.4,
                    "plane_sliver": 1, "plane_close": 4, "plane_antipad_gap": 0,
                    "rail_widths": {"+5V": 0.5}},
      "steps": [ ... ]
    }

`layers` and `settings` are optional and may also be steps. Lengths are mm; 0 is "from the
rules". Layers left out take the defaults of the stack (below). The board's `.kicad_pro` (net
classes) and `.kicad_dru` (custom rules) are loaded from beside it.

### The stack

`stack` picks the layer stack (the pane's Stack, kicad-cli `--stack`):

- `"lanes-in2"`: parts F.Cu, ground the first inner layer holding a ground pour (else any pour),
  lanes the next free inner layer (In2), hops B.Cu, every rail routed as tracks.
- `"power-plane"`: parts and hops F.Cu, lanes B.Cu, ground In1.Cu as before, and the other inner
  layer (In2) a plane for one rail (`power_net`; empty: the net of a zone already on that layer,
  else the rail with the most pads, as the core takes it). The rail is planned as the ground is: a
  via to its plane from each pad (cluster), no tracks; its pads are counted on the plane, not as
  rail connections. The scene sends `layers.power` (and `power_net` when named or poured). When
  the board has no zone for a plane the plan counts on (the power plane, or a ground never
  poured), Route adds one over the board's Edge.Cuts box (thermal pads, 0.2 mm, as the
  playground's ground zone), in the same commit as the copper; a zone already there is used.
  The power planning phase (core 7553165): besides that background, every rail at least four
  lane pitches wide and every rail with 8 or more pads gets a region of In2 (`plane_nets` and
  `track_nets`, space or comma separated, pin rails either way; the pane's Region nets and Track
  nets). Route makes each region's outlines zones of its net at the plan's priority (above the
  background), the field's own (group members, as its tracks), in the same commit, replacing the
  last Route's. A region that cannot be joined at its rail's width is routed as tracks and said.
  Pours (core e8fd116): the regions' corridors are planned together, then each region grows
  into the free layer up to `plane_grow` mm (3; below 0, the pane's Fill: as far as it reaches),
  outlines smooth; other nets' vias keep off the corridors. The core then fills every plane of
  the layer as KiCad will and counts its pads' joined groups (`pieces`; 1: all joined). The
  zones are made as it checked them: min thickness `plane_min_width` (0.2), pads solid (vias of
  the zone's net join a solid fill anyway), clearance the scene's rule; the regions' priorities
  are distinct (the smaller region higher), shifted above any zone of the background's net there
  that is the person's. The background zone Route adds on the power layer is made the same way.
  `plane_neck` (0.3) is a region's least width where it necks. Core 6093742 keeps the
  background whole: it gets its own paths to every via of its, `plane_background_width` (1) wide
  or its rail's width, that no region pours over; planes join by at least `plane_bridge` (0.4)
  where room is short; background narrower than `plane_sliver` (1) beside a region, or that
  none of its vias reaches, goes to the region; a region's bays up to `plane_close` (4; 0 off)
  are filled. A region's outline may hold holes (`planes[].holes`, one list per outline): each
  becomes a hole of that outline's zone. Core 6fa69e4 plugs: two antipads of other nets closer
  than `plane_min_width` get a hole between them (a bar from centre to centre) in the region's
  holes and in the background's; the background (no outline) carries them as `holes` (one list),
  made holes of the whole-layer zone. Core 42cb336 hands holes out clean (overlapping plugs
  unioned, a plug across a region's outline a notch in it, so a region may have more, notched
  loops; `holes[k]` parallel to `outline[k]`, never overlapping): still one zone per loop with
  its holes, the plugin's own hole union kept as a safety net. The self-check's necks (copper
  under the least width but over 0.7 of it, kept by KiCad's fill) split by the board's minimum
  connection width, sent from its design settings as the scene option `min_connection_width`
  (core 42cb336; 0: none): under it each plane's `necks` (`at`, `width`) and a `plane neck`
  problem (KiCad's DRC warns: connection width), from it up to the least width each plane's
  `thin` (same form), a note KiCad passes. `plane_antipad_gap` (0: off; 0.22 on) has the
  router keep vias' antipads out of that band instead. All of these are in the field file, the
  CLI and the pane (beside Region growth).
- `""` (the default): the power plane when an inner layer already holds a copper zone of a net
  other than ground (that layer, and that zone's net), else lanes on In2. The pane says which and
  why (the line under Layers, and the first note).

Every stack: a pad (or footprint) whose own clearance is larger than the rule (a fiducial's
0.6 mm) sends it as the pad's `clearance`.

### Steps

| step | does |
|---|---|
| `{"hub": "U1"}` | Another hub, at U1's position (it stays there if U1 moves). Its id is `hub1`, `hub2`, ... in the order dropped. |
| `{"hub": [x, y]}` | Another hub at a point. |
| `{"stroke": [[x,y], [x,y], ...]}` | Another stroke (`stroke1`, ...): the pen's points clicked in order, then Enter. A first point on a hub's handle (within 0.5 mm) pulls a tail out of that hub; a last point on one makes the stroke its tail. A tail has a band when its settings name nets (`"band": ["NET", ...]`). Two points: a straight stroke; more: a bent one (smooth through the points, or with a bend radius > 0 straight runs with rounded corners; a band is never smooth). Result: `id`, `tail_of`, `band`, `band_nets`. |
| `{"stroke": {"points": [...], ...shape settings}}` | The same, with the stroke's own settings (below). |
| `{"shape": {"id": "hub1", ...shape settings}}` | A shape's own settings, as the pane's Shape section sets them. |
| `{"blend": 6}` | The blend dial, mm (0: crisp seams). |
| `{"band": {"id": "stroke1", "nets": ["NET", ...]}}` | J on a tail with those nets' pads selected: its band's nets replaced (an empty list: J with nothing selected on a band, the band gone). Result: `band`. |
| `{"toggle_round": "stroke1"}` | S on a stroke: both ends round or open. |
| `{"peel": {"band": "stroke1", "nets": [...], "approach": 0.6}}` | Shift+J on a pad of each net named, with the band selected: that net leaves the band on the way (or rides it again). It leaves for its pad nearest the band (not its hub pin, not on the part the band ends on), outermost on that pad's side (one bend of 45 degrees or less, straight in). Kept in the description (`peels` on the stroke: `{"nets": [...], "approach": 0.6}`). Result: `on`, `peeled`. |
| `{"drag": {"point": ["hub1", 0], "path": [[x,y], ...]}}`, `{"drag": {"shape": "stroke1", "path": [[dx,dy], ...]}}`, `{"drag": {"blend": [mm, ...]}}` | A drag as the tool runs it: each move planned warm (`fp::Planner::set_warm(true)`: every net's last lane and dots first, one round), the last point (or blend value) is where it is let go, planned cold. Result: `steps` (each warm plan: `connections`, `needed`, `left_out`, `seconds`, `reused`), `release` (the cold plan), `warm_median_s`. |
| `{"move_shape": ["stroke1", dx, dy]}`, `{"delete_shape": "hub2"}` | A shape dragged whole, or deleted (a hub's tails become free strokes). |
| `{"move_point": [shape, index, x, y]}` | A handle dragged (an end dropped on a hub's handle: the stroke becomes its tail). |
| `{"route": true}` | Plan and commit: the field (`PCB_ROUTE_FIELD`, created or updated) and its copper. The result: `layers`, `rules` used, `ground`, `signals`, `rails`, `marked`, `notes`, `connections` of `needed` (`signal_of`, `rail_of`), `room` (lanes and hops used at the busiest cut, and room there), `tracks`, `vias`, `left_out` (net, reason, a pad when one pad is the trouble), `plan_s`, `timing_s`, `planner_reused`, `warm` (false: Route plans cold), `plane` (`removed_pct` of the ground plane the antipads cut, `longest_slot_mm`, `layer`), `joins` and `joins_rounded` (hop-to-lane and stub-to-dot joins at a via, and how many got a fillet), `copper_unjoined` (the core's self-check), `self_check_unjoined` (the self-check before commit, `fp::copper_joins`: connections a net claims that its copper does not make are not counted and the net is left out), `signal_missing`, `rail_missing`, `stack` (`lanes-in2` or `power-plane`), `stack_words`, `power_net`, `planes` (each plane the plan counts on: `net`, `layer`, `kind` ground, power or region, `pads`, `unjoined`, `joined`; a region of the power layer, the power planning phase, also `priority`, `width`, `area_mm2`, `outlines`, `holes`, `note`; the background's plugs as `holes`; a checked plane's `pieces`, `min_width`, and `necks` and `thin` (`at`, `width`) when it has any), `zones_added` (`net`, `layer` of each plane zone Route added), `region_zones` (`net`, `layer`, `priority` of each region zone: the field's own, replacing the last Route's), `rails_as_tracks` (`net`, `why`: rails the planning phase wanted on the power layer but routed as tracks), `wide_rails` (lanes-in2: the rails that want a power layer), `plane_nets` and `track_nets` (the rails pinned, as sent), `moves` (parts the plan moved, each `ref`, `dx`, `dy`, `rotate`, the engine's `reason` and the pane's `words`, e.g. "R1 moved 0.5 mm down: lands MCU_USB_DM"; the footprints are moved on the board with the copper; `move_parts` false in the settings: none), `rail_widths` (each rail's `net` and `width`), `net_clearances` (nets whose class keeps a clearance larger than the rule), `necks` (rails laid narrower: `net`, `width`, `neck`, `length`), `skipped` (stages the budget left out), `budget_s`, `keep_back_clear`, `back_terminals` (surface pads on B.Cu routed there), `back_obstacles`. The core's own plan JSON goes to `plan_N.json` in the out folder. |
| `{"drc": true}` / `{"drc": {"refill_zones": true}}` | KiCad's DRC in process (refilling every copper zone first when asked): `errors`, `by_kind`, `warnings`, `field_copper` (errors touching the field's copper), `unconnected` per class (signal, rail, ground, plane (the power plane's rail), other) and `unconnected_nets`, and `signal_connected` of `signal_of`, `rail_connected` of `rail_of`, as KiCad counts them. |
| `{"move_footprint": ["U1", dx, dy]}`, `{"rotate_footprint": ["U1", deg]}`, `{"flip_footprint": ["R2"]}` (to the other side, about its position) | A part moved; then fields whose parts moved or whose pads' nets changed plan again (`fields_checked`: `rebuilt`, `changed`, `why`, numbers). |
| `{"pad_net": ["J1.3", "NET"]}` | A pad's net changed, as Update PCB would (the net made when new); fields checked as above. |
| `{"keepout": [x0, y0, x1, y1]}` | A rule area on every copper layer, no tracks, no vias. |
| `{"zone": {"net": "+3V3", "layer": "In2.Cu"}}` | A copper zone over the board's box, as a person pours a plane. |
| `{"regenerate": true}` | The field planned again on demand (`regenerated`). A plan that would be worse (more connections missing, or more left out) is not put in: the old copper stays, the field needs attention, `why` says why. |
| `{"reload": true}` | Saved to `reload.kicad_pcb` and loaded again: `same_description`, `same_copper`, `members`, `needs_replan` (false: nothing changed), `zones` (each copper zone as `NET@LAYER`). |

Shape settings (lengths mm; left out: the planner's choice): `round` (true, or
`[first, last]`), `band` (the band's nets by name; empty: no band), `peels`
(`[{"nets": [...], "approach": 0.6}]`), `bend` (corner radius), `inner` (lanes nearer than this
unused), `band_pitch`, `ring_pitch`, `first_ring`, `peel` (the gather's least radius),
`approach` (the fan's straight into a pad), `fan` (the band ends this far before its end
part's first row of pads), `strength` (unitless, default 1, hubs and strokes; core e5150b6: a
point belongs to the shape with the least distance / strength, so a weaker hub beside a stronger
one owns a well the stronger one's lanes wrap round; the pane's Strength box, 0.05 to 10; written
to the field only when not 1).

Where a band's nets end is read from their pads, not stored: a net's pin at the hub is its pad
nearest the hub; the band ends on the part, of those holding the riding nets' other pads and
under the stroke's end or within 5 mm of it, with the most of the band's nets; a peeled net
leaves for its pad nearest the band. A field saved before this (snaps, `"band": true`, peels by
part) is converted once when it meets its board (`FieldMigrate`): the old rule names the nets,
then the parts are let go.

A lone hub, or a lone stroke with open ends, plans as the chart the first version planned (bit
for bit); anything more is a field, planned through `fp::Planner::set_field`. The route result
then also has `field`, `shapes`, `blend`, `problems` (kind, words, and `box` in mm where the
pane's click zooms to; the first 80), `problem_kinds` (counts of all), `bands` (the core's band
reports: lanes, peel angles, radii, `hub_order_crossings`, `crossings` (over, under, at),
`swaps`, `swap_plan`, `crossings_after_plan`, `peeled`, notes) and `band_lines` (the pane's
words for each band, with the pin swaps that would remove its crossings: words only, nothing
is swapped).

Problem kinds the pane lists (each with a click-to-zoom box): the core's `saddle`, `lanes cut`,
`fold arcs`, `dead end(s)`, `pad in inner zone`, `pad on a seam`, `band`, `left out` (a net
that failed, where and why: crowded at a hub's centre, both sides of a band, a lane cut at a
saddle, or the room taken by copper planned before it), `plane slot` (antipads merged into a
slot of 4 mm or more in the ground plane; the box spans the slot); and KiCad's
`band crossing at the hub` (one per crossing, the core's over and under nets) and
`order crossing at the fan` (pad order against the band's, net by net).

A step that does not go through says `"ok": false` and `why`; the test fails only for a
malformed job or an exception.

## Warm and cold plans in the tool

While a handle, a whole stroke or the blend dial is dragged, every move asks the worker for a
warm plan (0.04 to 0.3 s on these boards); the pane says it is a quick plan. Letting go asks for
a cold plan (every round). Route commits only a cold plan (a warm one still showing is planned
again cold first), and only after the self-check: a signal net counts only the joins its copper
really makes. A warm plan may route slightly fewer nets; the cold one counts.

## status.json

`steps` (each step and its result) and `field`: name, `status` (ok or attention),
`attention`, `connections`, `needed`, `left_out`, `items`, and the `description` as the board
file keeps it.

## The board file

A field is saved as a plain group of its tracks and vias with its description in the custom
property `kicad_route_field` (as a braid is, under `kicad_braid`): KiCad without Route Field
reads the copper as a group and keeps the property when it saves; this fork reads the group
back as the field.
