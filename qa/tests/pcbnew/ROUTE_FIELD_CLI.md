# kicad-cli pcb route-field: Route Field with no window

The same route as the tool's Route button (the scene, a cold plan, the self-check, the copper),
then the zones refilled and KiCad's DRC on the result. Shared code: `pcbnew/generators/route_field_run.*`
(FieldDrive uses it too, see FIELD_DRIVE.md). The live trace under `~/Library/Caches/kicad-braid` is
never written by this command.

## Command

    kicad-cli pcb route-field BOARD.kicad_pcb [-f FIELD.json] [-o OUT.kicad_pcb]
        [--report REPORT.json] [--plan PLAN.json] [--scene SCENE.json]
        [--save-field] [--strict] [--overwrite-input] [--no-move-parts]
        [--stack lanes-in2|power-plane] [--power-net NET]
        [--plane-nets NET,NET] [--track-nets NET,NET]
        [--plane-grow MM|fill] [--plane-neck MM] [--plane-min-width MM]
        [--plane-background-width MM] [--plane-bridge MM] [--plane-sliver MM]
        [--plane-close MM] [--plane-antipad-gap MM]
        [--budget SECONDS] [--progress] [--keep-back-clear]

Example (from `kicad-b/build`):

    kicad/KiCad.app/Contents/MacOS/kicad-cli pcb route-field \
        ../qa/data/pcbnew/field_test/keys-mini/keys-mini.kicad_pcb \
        -f ../qa/data/pcbnew/field_test/field_keys_mini.json \
        -o /tmp/keys/routed.kicad_pcb --report /tmp/keys/report.json --save-field

- `-f/--field`: the field description. Without it, the field saved in the board (the first
  Route Field on it) is routed; with neither, exit 1.
- `-o/--output`: the routed board. Default `BOARD-routed.kicad_pcb` beside the input. The input
  is never written unless `-o` names it and `--overwrite-input` is given (else exit 4). The
  input's `.kicad_pro` and `.kicad_dru` are copied beside the output when none are there yet.
- `--save-field`: the output keeps the field (shapes, settings, copper as one group, as the tool
  saves it), so the editor shows the shapes. Without it the copper goes in as plain tracks and
  vias (a field the board held is replaced by them), except when the field came from the board
  (no `-f`): then that field is updated in place.
- `--report`: the JSON report (below). Written on failure too, with `ok: false` and `why`.
- `--plan`: the field engine's plan JSON. `--scene`: the exact scene it planned
  (`fp::scene_json_text`), replayable outside KiCad.
- `--no-move-parts`: leave every part where it is (the field's `move_parts` setting turned off
  for this run). Without it the field's own setting holds, on by default: see Moving parts.
- `--stack`: the layer stack (see The stack); without it the field's own setting, by default the
  board's. `--power-net NET`: the power plane's rail, the background (the power-plane stack).
  `--plane-nets A,B` / `--track-nets A,B`: rails pinned to a region of the power layer, or to
  tracks, whatever the planning phase's rule says (see Power planning). Without them the field's
  own settings (`plane_nets`, `track_nets`; empty by default).
  `--plane-grow MM` (or `fill`, or a negative number: as far as it reaches): how far each region
  grows past its corridors and vias into the free layer; `--plane-neck MM`: a region's least
  width where it necks; `--plane-min-width MM`: the power layer's zones' least width (their min
  thickness; the engine's self-check fills with it); `--plane-background-width MM`: the
  background's own paths to every via of its, this wide (or its rail's width, if wider), never
  poured over by a region; `--plane-bridge MM`: the narrowest copper a plane joins through where
  room is short (a margin over `--plane-min-width`); `--plane-sliver MM`: background narrower
  than this beside a region, or that none of its vias reaches, is given to the region;
  `--plane-close MM`: a region's inward bays up to this radius are filled (compact pours; 0
  off); `--plane-antipad-gap MM`: the router keeps two vias' antipads (or a via's and a
  through-hole pad's) out of the band where KiCad's fill would leave a neck, up to this gap
  (0.22 does; 0 off: the engine plugs such a gap with a hole instead, and no net is lost to
  moved vias). Without them the field's own settings (`plane_grow` 3, `plane_neck` 0.3,
  `plane_min_width` 0.2, `plane_background_width` 1, `plane_bridge` 0.4, `plane_sliver` 1,
  `plane_close` 4, `plane_antipad_gap` 0); the pane shows them all beside Region growth (the
  last as Via antipad gap).
  A region's outline may have holes (the engine's `planes[].holes`): its zone gets them as
  holes, so the background inside is not poured over; the report's region planes count them
  (`holes`). The background (no outline) may carry holes too (core 6fa69e4: its plugs, bars
  between two antipads closer than `plane_min_width`, and across a strip that narrow at its
  edge): holes of the whole-layer zone, counted in its plane's `holes`. A region's holes may
  hold plugs as well. Core 42cb336 hands the holes out clean: overlapping plugs unioned, a plug
  across a region's outline cut from it as a notch (so an outline loop may be notched and a
  region may have more loops), `holes[k]` parallel to `outline[k]` and never overlapping. Each
  outline loop is still one zone with its own holes. The plugin merges a zone's holes and cuts
  them from its outline before it is made all the same (a safety net: KiCad fills a zone whose
  holes overlap wrongly, a clearance error against the next zone).
- The board's minimum connection width (Board Setup > Constraints, KiCad's DRC
  `connection_width` check; 0.127 mm is common) goes to the engine as the scene option
  `min_connection_width` (core 42cb336; 0: the board has none). It splits the necks (below).
- `--budget SECONDS`: a wall-clock budget for the plan. At the budget the engine returns the
  best plan so far and names the stages it did not run (`skipped`: e.g. `rounds after 1`, `maze`,
  `negotiation`, `part moves`); that plan is routed as any other. Default 0: none. The field's own
  `budget_s` setting (the editor's Budget, 60 s by default) is not used here.
- `--progress`: the engine's stages to stderr as they pass, one line each,
  `progress STAGE LANDED OF SECONDS` (connections landed so far, of all, seconds into the plan;
  STAGE may hold spaces: the numbers are the last three words). Kept in the report's `progress`.
- `--keep-back-clear`: parts on the back keep their courtyards clear of other nets' copper on the
  back layer and of vias (costly; off by default, else the field's `keep_back_clear`).
- `--strict`: exit 5 when nets are left out, DRC finds errors, KiCad finds the field's nets
  (signal, rail, ground, the power plane's) unconnected, a checked plane and KiCad's fill
  disagree, or a plane of the power layer has a neck (below; its thin places do not fail). The board and report are still
  written.

Exit codes: 0 planned and written (even with nets left out); 1 bad arguments or no field; 3 the
board or field file does not read, the board does not fit (it needs four copper layers: the
same layer discovery as the tool), or
nothing was routed (the planner's reason); 4 an output cannot be written or would overwrite the
input; 5 `--strict` failed.

## The field file

The JSON FIELD_DEF saves (version 3), with points in millimetres (absolute board coordinates,
as the GUI shows them). `"units": "nm"` takes the board file's own form (the
`kicad_route_field` property's text, points in nanometres). Every key but `shapes` is optional;
left out means the tool's default. `//` comments are allowed.

    {
      "version": 3,
      "units": "mm",
      "blend": 0,
      "layers": {"front": "", "ground": "", "lane": "", "hop": ""},
      "settings": {"via": 0.6, "drill": 0.32},
      "shapes": [
        {"kind": "hub", "id": "hub1", "points": [[46, 70]], "inner": 5.2},
        {"kind": "stroke", "id": "stroke1", "from": "hub1",
         "points": [[46, 70], [114, 70], [114, 28], [199, 70]],
         "bend": 20, "fan": 18,
         "band": ["/BR4", "/SCAN0", "/MK4"],
         "peels": [{"nets": ["/MK4"], "approach": 0.6}]}
      ]
    }

- A hub: one point. A stroke: two or more. `"from": "hub1"` makes a stroke that hub's tail (its
  first point is put on the hub). Only a tail has a band; `band` names its nets in order;
  `peels` names band nets that leave it on the way.
- Stroke keys: `round` (`[first, last]` or one bool), `bend`, `band_pitch`, `ring_pitch`,
  `first_ring`, `peel`, `approach`, `fan`; any shape: `inner`, `strength` (unitless, default 1:
  a point belongs to the shape with the least distance / strength; a weaker hub owns a well the
  stronger one's lanes wrap round). Lengths mm; -1 or 0 the planner's choice, as in
  FIELD_DRIVE.md.
- `settings`: `pitch`, `track`, `clearance`, `via`, `drill` (0: from the rules), `min_radius`,
  `hub_radius`, `bend_radius`, `marked_nets`, `marked_classes`, `rail_widths` (`{"+5V": 0.5}`),
  `rounds`, `move_parts` (true by default), `budget_s` (60 by default; kicad-cli takes
  `--budget` instead), `keep_back_clear` (false by default), `stack` (`lanes-in2`, `power-plane`, empty: the
  default), `power_net`. `layers`: layer names; empty takes the default.
- Fixtures, each the field of a FieldDrive job: `qa/data/pcbnew/field_test/field_*.json`
  (`field_keys_*` go with `keys-mini/*.kicad_pcb`, `field_dock.json` with
  `dock-mini/dock-mini.kicad_pcb`, the rest with `field_test.kicad_pcb`).

## Moving parts

When a cold plan would leave a net out, the field engine may move a small part near it (3 or
fewer surface pads; a locked footprint, or one with a through pad or hole, never moves) 0.5 to
2 mm along the board's axes, re-plan the moved board, and keep the move when fewer nets are
left out. The plan's copper is then the moved board's, so the move is applied to the footprint
in the output board with the copper. The scene sends every footprint's courtyard (the box of its
side's CrtYd) so a move keeps clear of the other parts. Each move is printed:

    Route Field: R1 moved 0.5 mm down: lands MCU_USB_DM

and listed in the report's `moves`. Routing the output again starts from the moved board: when
it completes nothing moves (no drift). A replan made because the board changed (the field's
regenerate) never moves parts; only Route (the tool's, or this command) does. Example: the Dock
fixture (`dock-mini/dock-mini.kicad_pcb` with `field_dock.json`) moves R1 0.5 mm down and routes
48 of 48; with `--no-move-parts` MCU_USB_DM is left out.

## The stack

Two layer stacks, each on a 4-layer board:

- `lanes-in2`: parts F.Cu, ground plane In1.Cu, lanes In2.Cu, hops B.Cu; every rail is routed as
  tracks.
- `power-plane`: parts and hops F.Cu (they share it), ground plane In1.Cu, a power plane In2.Cu,
  lanes B.Cu. One rail gets the plane: `--power-net`, else the net of a zone already on In2, else
  the rail with the most pads. Its pads get a via each to the plane, like the ground's; the other
  rails are tracks. When the board has no zone for that net on that layer, one is added over the
  board's Edge.Cuts box (thermal pads, 0.2 mm clearance and width, islands removed: as the
  playground boards' ground zone) and refilled before DRC with the others; a zone already there is
  used as it is. A ground plane that was never poured is added the same way.

The default (no `--stack`, nothing saved with the field): `power-plane` when an inner layer
already holds a copper zone of a net other than ground (that zone's layer and net), else
`lanes-in2`. Layer names are the board's own (an Altium import's "Inner 2" works). Printed:

    Route Field: signal 34 of 34, rail 4 of 4, ground pads 35 of 35, +5V plane (In2.Cu) pads 11 of 11; 0 left out; DRC 0 errors, 0 unconnected; 5.0 s
    Route Field: Power plane on In2.Cu; lanes on B.Cu, hops on F.Cu, ground plane In1.Cu
    Route Field: added a +5V zone on In2.Cu

### Power planning (core 7553165)

On the power-plane stack the engine decides, before any routing, which rails get the power layer:
the background (`--power-net`, else the net of a zone already there, else the rail with the most
pads: KiCad sends none and the engine picks) and a region each for every rail at least four lane
pitches wide and every rail with 8 or more pads; `--plane-nets` / `--track-nets` pin rails either
way (only rails: a name that is not one is noted and left). A region is its pads grown into disks
and joined by corridors at least the rail's width (a minimum spanning tree), claimed widest
first; its rail's pads get a via each into it, as the ground's. A region its pads cannot join at
its width (another region in the way) is not made: that rail is routed as tracks and said
(`rails_as_tracks`, kind `power layer` in the problems).

Pours (core e8fd116): the region rails' corridors are planned together (with the background, so
none cuts another off), other nets' vias kept off them; after routing each region grows into the
free layer up to `--plane-grow` (3 mm; `fill`: as far as it reaches), a clearance from its
neighbours, its outline traced smooth. Then the engine fills every plane of the layer as KiCad
will (outline, edge clearance, other nets' vias and holes, higher zones, the least width) and
counts the groups its pads fall in: `pieces` (1: all joined; KiCad will find pieces - 1
unconnected items on the net). A plane in pieces is a problem (kind `power layer`) and left out.

Each region becomes copper zones on the power layer, one per outline, for its net, at the plan's
priority (distinct, 1..n, the smaller region higher; shifted above any zone of the background's
net there that is the person's), made as the engine checked it: min thickness `plane_min_width`,
the scene's clearance, pads joined solid (vias of its net join a solid fill), islands removed.
The background zone Route adds on the power layer is made the same way. They are the field's own (members of the Route Field group, as its tracks
are): a new Route replaces them, never piles them up; with `--save-field` they stay in the field.
The background's zone is added over the board as before when none is there. A rail already
poured on that layer by a zone of the person's is used as it is. Region rails are not among the
rails' connections (`rail` of): their pads are counted on their plane, like the background's.
Printed:

    Route Field: region VBUS_C on In2.Cu: 4 of 4 pads, 61 mm2, 1 outlines, width 0.25 mm, priority 1, 1 piece, KiCad 0 unconnected (matches)
    Route Field: background +5V on In2.Cu: 11 of 11 pads, 1 piece, KiCad 0 unconnected (matches)
    Route Field: VBUS routed as tracks: wanted a region of the power layer, but ...

The cross-check: after the zones are filled, KiCad's unconnected items on each checked plane's
net are counted and compared with the plan (`plane_match`: pieces - 1 equals KiCad's count). A
mismatch is a problem (kind `plane match`, printed `Route Field: problem: ...`), and a
`--strict` failure; so is a plane in pieces (printed the same way).

Necks (core 6fa69e4) and thin places (core 42cb336): the engine's self-check finds, on the
antipads as circles, each place a plane of the power layer would be poured narrower than its
least width (`plane_min_width`) but wider than 0.7 of it, between two antipads or an antipad and
the zone's edge: KiCad's fill keeps that copper. Its DRC warns of it (connection width) only
under the board's minimum connection width (`min_connection_width`). Those under it are necks:
the plane's `necks` (`{at: [x, y], width}`, mm), a problem (kind `plane neck`, printed `Route
Field: problem: ...`) and a `--strict` failure (`NET plane: N necks under the board's minimum
connection width`). Those from it up to the least width are thin: the plane's `thin` (same
form), a note, not a problem and not a `--strict` failure. (A board with no minimum: every such
place is a neck, as before.) The pane's result line for the plane says how many of each and the
narrowest. With the plugs there should be no necks.

On `lanes-in2` the engine names the wide rails that would rather be a power layer's regions
(`wide_rails`, printed as a line).

A pad (or footprint) whose own clearance is larger than the rule (a fiducial's 0.6 mm) is sent
with it, on either stack.

## Clearance, rails, the back

- The rule's clearance is the Default net class's (or the board minimum, or the field's
  `clearance`). A net class with a larger clearance (mains: 3 mm) is that net's own: the scene
  sends it per net (`clearance` on the net) and the engine keeps the larger of two nets'
  clearances between their copper. The class no longer widens every net. A net the planner does
  not route (one pad) keeps its class's clearance as its pads' own.
- A rail: a net named in `rail_widths`, or whose class's track is wider than Default's, at that
  width. A rail that does not fit at its width is laid narrower where it must and widened back
  where it fits: each such stretch is a neck, printed

      Route Field: +3V3 necks from 2 to 1.4 mm for 29.2 mm

  and listed in `necks`. The rails and their widths are printed (`Route Field: rails ...`).
- Surface pads on B.Cu are terminals there (side `B` in the scene) when B.Cu is one of the
  field's layers (the hops on lanes-in2, the lanes on power-plane) and is named B.Cu; parts on the
  back are sent with side `B`. Surface pads on other layers stay obstacles.

## The report

- `ok`, `board`, `output`, `copied`, `field_source` (file or board), `field_saved`,
  `fields_on_board`, `strict`, `strict_failures` (why `--strict` would fail; empty: it passes),
  `move_parts` (whether the planner was let move parts), `stack`, `planes` (as in the summary).
- `moves`: the parts the plan moved, each `{ref, dx, dy, rotate, reason, words}` (mm, KiCad's
  axes, y down; `rotate` degrees about the footprint's origin, 0 for now; `reason` the engine's,
  `words` the line printed). Empty when nothing moved.
- `summary`: `signal`, `rail`, `ground` (ground pads reaching the plane), `connections`, each
  `{done, of}`; `stack`; `necks` (each `net`, `width`, `neck`, `length`, mm); `skipped` (the
  stages not run); `rails` (each `net`, `width`); `budget_s` (0: none); `planes` (each plane: `net`, `layer`, `kind` ground, power or region,
  pads `done` of `of`; a region's `area_mm2`, `width`, `priority`, `outlines`, `note`; `holes`
  (a region's, or the background's plugs); a checked plane of the power layer's `pieces`,
  `min_width`, `necks`, `thin`, `kicad_unconnected`, `plane_match`);
  `zones_added` (`net`, `layer`); `region_zones` (count); `rails_as_tracks` (`net`, `why`);
  `wide_rails` (the lanes-in2 stack's note; empty: none); `left_out` (count), `moves` (count), `problems`
  (count), `drc_errors`, `drc_by_kind`, `unconnected` (per class: signal, rail, ground, plane,
  other), `kicad_signal_connected`,
  `kicad_rail_connected` (as KiCad counts them after the refill), `plane_match` (each checked
  plane: `net`, `pieces`, `kicad_unconnected`, `match`).
- `timing_s`: `load`, `route`, `refill`, `drc`, `save`, `total`.
- `progress`: with `--progress`, each line printed: `stage`, `landed`, `of`, `seconds`.
- `route`: what the pane says, as FieldDrive's route step (FIELD_DRIVE.md): `layers`, `rules`,
  `ground`, `rails` (names), `rail_widths` (`net`, `width`), `net_clearances` (`net`,
  `clearance`: the nets whose class's is larger than the rule), `necks`, `skipped`, `budget_s`,
  `keep_back_clear`, `back_terminals` (surface pads on B.Cu routed there), `back_obstacles`,
  `connections` of `needed`, `signal_of`, `signal_missing`, `rail_of`,
  `rail_missing`, `ground_pads`, `ground_unjoined`, `stack`, `stack_words`, `power_net`, `planes`
  (`net`, `layer`, `kind`, `pads`, `unjoined`, `joined`; a region's `priority`, `width`,
  `area_mm2`, `outlines`, `note`; `holes`; `necks` and `thin` (`at`, `width`) when it has any; a checked
  plane's `pieces`, `min_width`, and after the DRC
  `kicad_unconnected`, `plane_match`), `zones_added`, `region_zones` (`net`, `layer`, `priority` of
  each region zone made), `rails_as_tracks`, `wide_rails`, `plane_nets`, `track_nets`, `left_out` (each `net`, the engine's `reason`,
  `missing` or `pad`, `at` and `box` in mm), `problems` (all of them: `kind`, `what`, `box`),
  `problem_kinds`, `bands`, `band_lines`, `plane` (`removed_pct`, `longest_slot_mm`, `layer`,
  `slot_box`), `joins`, `joins_rounded`, `self_check_unjoined`, `tracks`, `vias`, `items`,
  `plan_s`, `timing_s` (the engine's phases, `moves` and `power` among them), `notes`, `moves` (as above).
- `drc`: `errors`, `by_kind`, `warnings`, `violations` (the first 100: `kind`, `words`, `at`,
  `field_copper`), `field_copper` (errors touching the field's copper), `unconnected` per class,
  `unconnected_total`, `unconnected_nets`, `unconnected_by_net`, `signal_connected` of `signal_of`, `rail_connected`
  of `rail_of`, `refilled_zones`.
- `field`: the field routed, in the field file's form (mm): run it again with `-f`.
