# BraidDrive: the braid router without its window

BraidDrive (`test_braid_drive.cpp`) runs the braid router headless from a JSON job: pads and a
spine in, edits step by step, a picture and a status file after any step you ask for, accept,
and a real `.kicad_pcb` out. Each run replays the whole job from scratch on the board as it is
on disk, so it is deterministic: iterate by editing the job and running it again.

It drives the same `PNS::BRAID_PLACER` the GUI does, through the same calls (draw clicks,
finish, `MoveSpineVertex`, `InsertSpineVertex`, `NudgeStage`, regroup, undo, accept), so what
the snapshot says is what the tool's message panel would say.

## Run

    cd kicad/build
    nice -n 19 ninja -j6 qa_pcbnew
    BRAID_JOB=/abs/job.json ./qa/tests/pcbnew/qa_pcbnew --run_test=BraidDrive/Job --log_level=message

- `BRAID_JOB` names the job. Without it, `BraidDrive/Job` does nothing.
- `BRAID_OUT=/abs/dir`, when set, is the out folder whatever the job says.
- `BRAID_PROFILE=1`: each step's result gets `profile`, the bundle builds' time per phase.
- `--log_level=message` prints one line per step (ok, or why not) and one per bundle.
- `BraidDrive/Example` runs the checked-in example below to a temporary folder; it runs with
  every `--run_test='Pns*,BraidDrive'` so the driver cannot rot.

The test fails only for a malformed job (bad JSON, unknown step, missing key) or an exception.
A step that does not go through is a result, not a failure: see "Failed steps".

## Job

Coordinates are **absolute KiCad millimetres**, as the board file and the GUI show them (not
the board-local numbers of `make_board.py`; add its `OX, OY`). Spine vertices are numbered
**from 0**; stages **from 1**, as the tool says "join stage 2". JSON `//` comments are allowed.

    {
      "board":     "in.kicad_pcb",      // relative paths: to the job file's folder
      "out_dir":   "dir",               // optional; relative: to the job file's folder;
                                        // default ./braid_drive_<job name>
      "out_board": "out.kicad_pcb",     // optional; relative: to out_dir
      "bundles": [
        { "name": "A",
          "pads": ["J1"],               // every pad of a footprint, or named pads ["J1.1", ...];
                                        // of pads sharing a number, "J1.3@B.Cu" (the one on
                                        // that layer) or "J1.3#2" (the second in the footprint)
          "layer": "F.Cu",              // optional: the front (start) layer, F.Cu by default;
                                        // start pads on another layer start there (the spine
                                        // step's result says "layer" and a "note")
          "layer_pair": ["F.Cu", "In2.Cu"],   // optional: the routing layer pair (the frame's);
                                              // none by default: the other layer falls back
                                              // to the opposite outer layer
          "steps": [ ... ] } ] }

The board's `.kicad_pro` (net classes: track width, clearance, via size) and `.kicad_dru`
(custom rules, e.g. no blind vias) are loaded from beside it.

### Steps

Each step is an object with one key.

| step | does |
|---|---|
| `{"spine": [[x,y], [x,y], ...]}` | First time: start at the first vertex, click the rest, finish drawing; editing begins (nothing committed). Later: replace the whole spine in one edit. |
| `{"snapshot": "a-1"}` | Write `a-1.json`, `a-1.svg` (and `a-1.png` when `rsvg-convert` is on PATH). |
| `{"move": [index, x, y]}` | Move spine vertex `index`. |
| `{"insert": [x, y]}` or `[x, y, reach_mm]` | Insert a vertex at the foot of (x, y) on the nearest drawn segment, if within `reach` (2 mm by default) of the spine or the bundle. The status records the new index. |
| `{"remove": index}` | Remove a vertex (a spine keeps two). |
| `{"nudge": [stage, mm]}` | Ask stage `stage` (from 1) to sit `mm` along the spine from where the layout puts it; it lands on the nearest legal spot (the status records where). 0 takes the nudge back. |
| `{"regroup": {"net": "A3", "to": "stage 2"}}` | Regroup a net: `"stage N"` (join that stage, or stay in it if it is the net's own), `"alone"` (dive alone, a new stage), `"front"` (stay on the front layer), `"current"`. Works for any bundle net, a front-layer one too. |
| `{"regroup": {"net": "A3", "option": 2}}` | The same, by an option index from a snapshot's `regroup_handles`. |
| `{"lane_gap": mm}` | The copper gap between lanes where no via is near; 0 is the clearance, less is raised to it. |
| `{"track_width": mm}` | Every bundle track's width; 0 is the net class's, less than the rules' minimum is raised to it. The step's result says the width used (`used_mm`). |
| `{"via_diameter": mm}`, `{"via_drill": mm}` | The bundle's vias; 0 is the rules' via. Raised to the rules' minimums, the diameter to the drill plus the board's least annular ring both sides. The lanes spread to the via pitch at the vias, so the diameter moves the spread width. |
| `{"ramp_slope": x}` | How steeply the lanes spread at vias and close again: the outermost lane's rise over run, 1 (the default) is 45 degrees; taken between 0.05 and 1. Gentler is a longer ramp. |
| `{"uniform_pitch": true}` | One pitch throughout (the via pitch the whole way, no spreads). |
| `{"through_vias_only": true}` | Through vias only, whatever the layer pair; `false` allows blind and buried; `"board"` (the default) follows the board: through only when it has no blind or buried via. `used` says which. |
| `{"unfill_zones": true}` | Drop every copper zone's fill (before the bundle's `spine` step, or after an accept). `zones`: how many. |
| `{"delete": {"via_at": [x, y]}}`, `{"delete": {"track_at": [x, y]}}`, `{"delete": {"net": "GND", "within": [x0, y0, x1, y1]}}` | Delete the via over the point, the tracks over it, or a net's vias standing in the box and tracks lying in it, as a designer clears a corridor (before the bundle's `spine` step). `deleted` lists them; nothing there fails the step. |
| `{"drc": true}` | KiCad's DRC on the board as it is, in process (tens of ms on a cut-down board): `errors`, `by_kind`, `warnings`, and `accepted_copper` (errors touching accepted bundles). A bundle in hand is not in the board. `{"drc": {"refill_zones": true}}` fills every copper zone again first (`refilled_zones`): stale fills give false errors. After an `accept` the board's steps (`drc`, `unfill_zones`, `delete`, and the braid steps `regenerate`, `pad_net`, `move_footprint`) still run; any other step is recorded with `skipped`. |
| `{"min_bend_radius": mm}` | The least radius the bundle's corners turn on; 0 (the default) is the bundle's own (half its width plus a pitch), and less than that is raised to it. The result's `used_mm` is the corner radius used. |
| `{"crossing_slope": x}` | How quickly nets swap lanes in a stage: the crossing's steepest slope as a fraction of what the spacing allows, 0.9 (the default, the shortest crossing) down to 0.15; beyond is clamped (`used`). Less is a longer crossing. |
| `{"crossing_lead": mm}` | A straight lead before and after a stage's vias, beyond what keeps the crossing clear of them; 0 (the default) adds none. |
| `{"fan_style": "curved"}` or `"45"` | The fans' shape: curved (the default) or once at 45 degrees. |
| `{"fan_min_radius": mm}` | The tightest a curved fan track bends; 0 is one track pitch (the default). `used_mm` says what is used. |
| `{"fan_stagger": x}` | How much later a net shifting less starts to spread toward its pad, 0 (all together) to 0.9; 0.2 by default; clamped (`used`). |
| `{"fan_handle": x}` | The fan curves' handles as a share of the distance they span, 0.1 (tight) to 0.5 (loose); 1/3 by default; clamped (`used`). |
| `{"fan_pad_run": mm}` | The straight run out of a pad before a curved fan turns; 0 by default. |
| `{"arcs": true \| false}` | The copper's curves as arc tracks (on, the default): the corners arcs concentric with the spine's, the ramps, crossings, fans and peels arcs fitted within the chord error (3 um) of their curves, tangent where they meet. `false`: short straight segments, as before arcs. One edit step. A snapshot's `copper` counts `arcs`, `segments`, `body_pieces`, `fan_pieces` and `pieces_per_net`. |
| `{"via_fan": true \| false}` | The via fan: pads off the bundle's layer reached by vias near them; on by default. |
| `{"other_layer": "B.Cu"}` | The bundle's other layer (vias span the pair; blind or buried when the board allows). |
| `{"peel_offs": true}` | Nets leave along the way (on by default): each net goes to its first pad beside the spine (within 12 mm of it) and peels off there, the rest carrying on. `false`: every net rides to its pad nearest the spine's end, as before peel-offs. |
| `{"exit": {"net": "A3", "at": 20}}` | Where a net leaves: `mm` along the bundle's rounded spine (`exits[].s_mm`; it lands as near as its side's order, its crossing and the spine's ends allow; the result's `s_mm` says where), `"end"` (it rides to the end and fans out there, its destination then its pad nearest the end), or `"auto"` (where the router puts it). One edit step. |
| `{"narrowing": "far_edge"}` | Where nets leave, the rest carry on and the body is checked as narrower (`far_edge`, the default), or is checked at its full width all the way (`fixed`, the prototype's fixed lanes). |
| `{"peel_length": mm}` | Same-side exits at least this far apart; 0 (the default) is three track pitches. `used_mm` says what is used. |
| `{"layer_change": {"at": mm, "to": "B.Cu"}}` | The whole bundle changes layer at `mm` along its rounded spine: every net vias to the bundle's other layer there (the lanes spread for the row) and carries on there to its pads, the end fan arriving on that layer. `to` must be the other layer (set `other_layer` first). Stages stand before it. `"none"` takes it back. The result's `s_mm` is where it stands (clamped to the body). One edit step: undo takes it back, a move or `"none"` is a step of its own (the GUI: V over the bundle, a pill on the spine dragged along it, double-clicked away; the panel's "Change layer" puts it half way). |
| `{"undo": n}`, `{"redo": n}` | Step back or forward through the edits made while editing. The result's `layer_change_mm` is the layer change asked for after the step (null: none). |
| `{"accept": true}` | Commit. Refused bundles record why and stop. Accepted copper goes into the board as real tracks and vias, members of a braid named as the bundle (see "Braids"; `{"accept": {"generator": false}}` for loose copper), and the router's world is synced again, so later bundles see it as obstacles. `braid`: the braid as accepted. |

### Failed steps

A step fails on a bad vertex index, a stage that is not there, a regroup option that is closed
or not offered, an unknown layer, a negative length or an unknown fan style, nothing to undo, a
refused accept, or any step before the first `spine`. The failure goes into `status.json` with its reason, a snapshot
`<bundle>-failed` is written (when there is a bundle to show), the bundle is dropped, and the
run goes on with the next bundle.

## Output (out_dir)

- `status.json`: per bundle, every step with `ok`, its reason when not, and what it returned
  (`vertex` for insert, `nudged_mm`, the regroup `options` and `chosen`, `tracks`/`vias`/
  `tracks_per_layer` for accept, by standard layer names, with `layer_names` the board's own where it has its own, `ms`); then `accepted`, `failed`, `why`.
- `board.svg` / `.png`: the whole board at the end, accepted bundles in layer colours and
  named, footprints labelled.
- `out_board` (when asked): the board with every accepted bundle, saved by KiCad's own writer,
  with the source's `.kicad_pro` (and `.kicad_dru`) copied beside it under the new name. It
  loads in pcbnew and in `kicad-cli` (`pcb drc`, `pcb export svg`).
- One `.json` + `.svg` (+ `.png`) per snapshot.

## Reading a snapshot

The picture and the JSON go together: vertex numbers in the picture are `spine[].index` and
the `move`/`remove` index; `S1`, `S2`... in the picture are `stages[].stage` and the `nudge`
stage. Regroup handles (dive vias that have somewhere open to go) are ringed teal with their
net named. Collisions are circled (magenta: body, grey: fans). The grey line is the spine as
drawn; the dashed black line is the bundle's rounded spine.

JSON fields (all positions `[x, y]` in board mm, `s_mm` arclength along the bundle):

| field | what |
|---|---|
| `status` | every line of the tool's message panel, `label` and `text`, collisions counted |
| `accept` | `refused` and `why` (empty when accepting would go through) |
| `editing`, `stale`, `fits`, `undo_steps`, `redo_steps` | state; `stale`: the spine as it is gives no bundle and the last one is shown (cannot be accepted) |
| `nets` | bundle nets, in bundle order |
| `counts` | nets, vias, stages, detours, underpasses, left_out |
| `copper` | the tracks' pieces: `arcs`, `segments` (straight), `body_pieces`, `fan_pieces` (fans and peels), `pieces_per_net` |
| `problems` | `kind` (CORNER, SQUEEZED, BLOCKED_BOTH, NO_VIA_SPOT, OVERRUN, FAN_ROOM, UNSETTLED: the lanes did not spread at a via spot and one pitch throughout did worse, PAD_LAYER), `words`, `from`/`to`/`at`, `s_mm` |
| `collisions` | `total`, `body`, `fans`, and `list`: where (body/fan), net, piece (segment/via), layer, from/to or at, and `hits` (`what`: "pad J1.3", "hole H2", "track", "via", "bundle piece", "keepout X", "board edge"; its `kind`: pad, segment, via, hole, keepout, zone, board edge, or the item's class; net, layers) |
| `left_out` | nets a fan or a peel could not reach cleanly: net, end (start / end / exit), where the copper stops, pad. They stay ratsnest; accepting is not refused for them (but is when no net at all would be connected) |
| `connected` | `nets` fully connected (both ends reached) `of` the nets asked for: the status's first line says the same |
| `destinations` | per bundle net: the `pad` it is built to ("U1 pad 3 (P3)"), `at`, `first_beside_spine` (chosen as the first pad along the spine), `sent_to_end`, `leaves_along_the_way` |
| `not_reached` | nets whose destination lies further than 12 mm from the spine: `net`, `pad`, `off_spine_mm`; not built, named in the status ("B7 ends at R12 pad 1, 31.0 mm from the spine: not reached") |
| `exits` | per net leaving by a side, in the order they leave (the picture's green numbers): `number`, `net`, `side` (`left` or `right` of the spine's direction as seen on screen), `s_mm` (where it leaves along the spine), `wants_s_mm`, `at` (on the spine), `lane` (where its peel starts), `pad`, `layer`, `drawn` (false: left out at its exit for a problem), `peel` (how it reached its pad: STRAIGHT, SHAPED, HOP, DOWN, WALKED, NONE, LEFT_OUT) |
| `stretches` | the spine cut where the nets in the bundle change: `s_mm`, `stage` (0: none; else the stage whose window it is), `nets` in lane order (and `nets_after` in a stage window) |
| `exit_problems` | `kind` (inside, late, crowded, past end), `net`, `s_mm`, `at`, `by_mm`, `outside` (INSIDE: the nets between it and its edge), `words` (the status's sentence); hatched in the picture |
| `runs` | per net: its pads, how each fan reached its pad (STRAIGHT, SHAPED, HOP, DOWN, WALKED, NONE), whether it dives |
| `track_mm_per_layer`, `via_count` | copper totals |
| `width_mm` | `plain` (bundle width on tight stretches), `at_vias` (spread), the two pitches, `lane_gap`, `lane_gap_raised`, `uniform_pitch`, `uniform_fallback` (one pitch because the spreads did not settle and that had fewer problems), `spreads` |
| `sizes` | `track_width_mm` and `track_width_min_mm` (the rules'), `via_diameter_mm`, `via_drill_mm`, `via_min_mm` (diameter, drill), `clearance_mm` and `via_clearance_mm` (the rules' between the bundle nets, custom rules too), `mixed_widths` (each net its class's width; `runs[].width_mm`), `ramp_slope`, `ramp_mm` (a spread's ramp length) |
| `shape` | `min_bend_radius_mm` (asked; 0 the bundle's own), `own_bend_radius_mm`, `corner_radius_mm` (used), `crossing_slope`, `crossing_slope_used` (steeper than asked where the spine had no room for the crossings as gentle; the status's Spacing line says so), `crossing_lead_mm`, and `fan`: `style` ("curved" or "45"), `min_radius_mm` (used), `stagger`, `handle`, `pad_run_mm`, and the pad entry numbers the panel sets (`via_fan`, `via_fan_rows`, `via_fan_margin_mm`, `via_fan_shifts`, `via_fan_candidates`, `escape_spots`, `via_in_pad`, `facing_rows`, `arcs`); `row_alongside` (`on`, `pads`, `angle_deg`); `destination_reach_mm` |
| `hints` | `arrival`: per end where arriving from the other side would need fewer stage vias, `end` (start/end), `vias` (now), `mirrored_vias` (BRAID_PLAN with that end's order reversed); `underpass`: per underpass going round the end of its crossing track would avoid, `underpass` (index), `at`, `vias` (two a net), `net`, `track_end`, `end_distance_mm` (from the bundle's edge), `tracks`. Empty when there is no cheaper way; the status says the same in words (`Approach`, `Underpass`) |
| `plan` | the plan text ("F.Cu A1 A2; B.Cu (A3 A6) (A8)"), hand-made groups in use or dropped |
| `stages` | per stage: number, window `from`/`to`, `s_mm`, nets diving, `nudge_mm` |
| `spine` | the drawn vertices with their indices; `length_mm` the bundle's |
| `detours`, `underpasses` | where; detours with the obstacle they pass and the shift |
| `regroup_handles` | per handle: net, `at`, and every option: `option` index, `kind`, `words`, `target_stage`, `vias`, `stages`, `open`, `why` (closed) |
| `layers` | front, other, where the other came from (chosen / layer pair / fallback), `via_type`, `via_span`, the pair in words |
| `layer_change` | `asked_mm` (null: none asked) and `s_mm` (where the bundle has it, clamped to the body; null when it has none) |
| `ms` | the last rebuild and collision count, milliseconds |

A good loop: snapshot after drawing, read `accept.why`, `problems` and `collisions.list`, move
or insert vertices away from what is hit, snapshot again; accept when `accept.refused` is false.

## Worked example: band A of the 2-layer test board

`qa/data/pcbnew/braid_test/drive_example.json`: J1 -> J2, eight nets shuffled, holes H1
(88, 57) and H2 (112, 66) near the way. J1's pads run from (52, 52) down at 2.54 mm, so their
middle is y = 60.89; the spine runs from 3 mm right of J1 to 3 mm left of J2.

    {
      "board": "braid_test.kicad_pcb",
      "out_board": "braid_test_bandA.kicad_pcb",
      "bundles": [
        { "name": "A",
          "pads": ["J1"],
          "steps": [
            {"spine": [[55, 60.89], [145, 60.89]]},
            {"snapshot": "a-drawn"},
            {"insert": [130, 60.89]},
            {"move": [1, 130, 61.89]},
            {"snapshot": "a-bent"},
            {"undo": 1},
            {"snapshot": "a-undone"},
            {"accept": true}
          ] } ] }

Run it to a folder of your own:

    BRAID_OUT=/abs/out BRAID_JOB=$PWD/../qa/data/pcbnew/braid_test/drive_example.json \
        ./qa/tests/pcbnew/qa_pcbnew --run_test=BraidDrive/Job --log_level=message

Result: every step ok; `a-drawn` reads "8 nets, 8 vias, 2 stages", plan
"F.Cu A1 A2 A4 A5; B.Cu (A3 A6 A7) (A8)", 0 collisions, every pad reached, 3.2 mm wide on
plain stretches and 6.4 mm at the vias; accepted as 308 track segments and 8 through vias.
`kicad-cli pcb drc` on the saved board finds no clearance or short violations and band A's
eight nets connected; what it does report (footprint library warnings, the board's own
dangling obstacle tracks and vias, bands B and C unrouted) is the unrouted board's too.

## Worked example: peel-offs on the bus

`qa/data/pcbnew/braid_peel/drive_peel.json` on the peel test board (`make_peel_board.py`): band
P, J1 -> J2, a 10-net bus; P1-P3 leave on the left (above, as drawn left to right) to U1, P8-P10
on the right to U2 further along, P4-P7 ride on to J2. Steps: draw, move P1's exit to 20 mm,
send P10 to the end, undo both, peel-offs off and back on, accept. `BraidDrive/PeelExample`
runs it as a test (to `BRAID_OUT` when set, else a temporary folder) and checks the snapshots.

    BRAID_OUT=/abs/out BRAID_JOB=$PWD/../qa/data/pcbnew/braid_peel/drive_peel.json \
        ./qa/tests/pcbnew/qa_pcbnew --run_test=BraidDrive/Job --log_level=message

Result: `p-drawn` has six exits (three a side, the outermost first), "10 of 10 nets connected",
no collisions and no exit problems; the saved board `braid_peel_bus.kicad_pcb` loads in
`kicad-cli pcb drc`.

## Braids: an accepted bundle as a living object

`{"accept": true}` makes the bundle a **braid** (`PCB_BRAID`, a generator named as the bundle):
its tracks and vias are its members, and it keeps what shaped them (start pads, spine, stages and
regroupings, peel exits, the layer change, the chosen other layer, every panel value, detour
hints), so it can be edited again and built again. `{"accept": {"generator": false}}` leaves
loose copper, as before.

A bundle entry may edit an accepted braid again instead of drawing one:

    { "name": "A2", "reopen": "A",        // a braid by name, or its index from 0
      "steps": [ {"insert": [130, 60.89]}, {"move": [1, 130, 61.89]}, {"accept": true} ] }

Editing begins at once on the braid's definition, its own copper out of the way of the checks
(as the GUI's double-click on a braid does); the steps are the editing steps above; the accept
replaces the braid's copper in place (the same braid, the same UUID). A reopened braid not
accepted keeps its copper.

Board steps on braids (run with no bundle in hand, before a spine or after an accept):

| step | does |
|---|---|
| `{"regenerate": "A" \| 0 \| "all"}` | Update: build the braid again from its definition against the board as it is. The same copper is a no-op (`changed: false`); a bundle not clean or worse than before (a net left out that was connected, a collision, refused) keeps the old copper and the braid **needs attention**, the reason with it |
| `{"pad_net": {"pad": "J1.3", "net": "A5"}}` or a list | change pads' nets, all at once (a pin swap, as Update PCB from schematic does), then the braids check themselves |
| `{"move_footprint": {"ref": "J2", "by": [dx, dy]}}` | move a footprint, then the braids check themselves |
| `{"delete": {"pad": "J1.3"}}` | delete a pad, then the braids check themselves |

"Check themselves" is what pcbnew does after every change (`GENERATOR_TOOL::CheckBraids`): a
braid whose pads changed (a start or destination pad's net or place, or a pad gone) is built
again when the new bundle is clean and no worse, in the same undo step as the change; else it
keeps its copper and needs attention. The same change is not tried again until the pads change
again. The step's result has `braids_checked` (or `regenerated`): per braid `rebuilt`,
`changed`, `why`, and `digest` (a hash of its copper: equal digests, equal copper).

Snapshots, the accept's result (`braid`) and `status.json` (`braids`) describe each braid:
`members`, `tracks`, `vias`, `status` (`ok` or `attention`) and `attention` (why), `front`,
`other`, `nets` and `connected` (counts as built), `spine`, `digest`, and `start_pads`: per start
pad its `net` now, its destination (`to`) and whether it `reaches` it through copper of its own
net; `reached` counts them.

In the saved board a braid is a plain group with its definition in a custom property
(`kicad_braid`): KiCad without the braid router reads its copper as a group of tracks and vias
and keeps the property. Worked examples: `qa/data/pcbnew/braid_test/drive_braid.json` (accept,
regenerate, reopen and bend, a pin swap at J1) and `drive_braid_attention.json` (J2 moved, a
start pad deleted: needs attention).

## Rivers: one braid for most of a board

A bundle entry with `"river"` instead of `"pads"` builds a **river** (`PNS::BRAID_RIVER_BUILD`,
`pcbnew/router/pns_braid_river.h`; the model is in its header): one spine across the board, and
every signal net with pads within reach of it routed along it, each net in the river only between
where it joins and where it leaves. It is an experiment beside the braid, not through the placer:
no editing steps, no detours; the copper goes into the board at once as loose tracks, arcs and
vias, and the entry's `steps` are the board's (`drc`, ...).

Nothing is drawn dirty. Every piece is probed against the board as the placer's probes do (the
router's world: pads, holes, other copper, keepouts, the edge, by the board's rules) and checked
against the river's other nets; each event tries its candidates (front curve with other handles,
then the back layer with a via beside the pad) and a net none of whose joins or leaves comes
clean is left out with its reason (`nets[].why`, `problems` "left out"). The river is planned
again without the nets left out, round after round, and the best round is kept. A spine that
ends nearer its connector than its fan needs has the fan moved into the river ("fan room").

    { "name": "R",
      "river": {
        "start": "J1",                   // the start footprint: its pads fan into the river
        "end": "J2",                     // the end footprint
        "exclude": ["GND", "+3V3"],      // nets left to pours (default ["GND"])
        "nets": ["A1", "A2"],            // optional: only these
        "spine": [[66, 85], [95, 85], [110, 83], [139, 85]],
        // optional, mm unless said: track_width, clearance, via_diameter, via_drill (0: the
        // Default net class), corner_radius, lead (0.6: a peel starts this many pad distances
        // before its pad), reach (25: pads further from the spine are not the river's),
        // local_length (6: a net all on one side within this is local, not the river's),
        // cross_length (10: a net from one side to the other with its pads nearer than this
        // along the river crosses under it), event_gap, reuse_gap, end_room, extra_lanes,
        // free_start_order (true), arcs (true), handle (0.45), hole_to_hole (the board's),
        // probes (true: see the board), rounds (12), fan_room (true: move a short fan into
        // the river; false: only say so), leave_out (net names kept out), draw_dirty (false;
        // diagnosis: draw what is not clean, one round, and list it in problems)
        // lane_probe (true: plan round blocked lanes, report the room), detours (true), orders (3),
        // max_extra_lanes (6), power (nets riding at their class width), power_width,
        // skip_connected (true: nets an earlier river connected are not taken again),
        // bank (false; true: a trunk river, banks only: every pad a terminal where it stands,
        // straight feet, no fans, crossings, detours or planning round blocks)
        "swaps": {"parts": ["J1", "J2"],  // pin-swap advice: these parts' pads swap freely
                  "free": {"U1": ["3", "4", "5"]},   // a part's equivalent pins ("all")
                  "steps": 10,           // the best single swaps (ranked), and a sequence
                  "apply": 0}            // make the sequence's first N on the board, build again
      },
      "steps": [ {"drc": {"refill_zones": true}} ] }

The result is the entry's first step (`status.json`) and `<name>-river.json` in the out folder:
`plan` in words, `summary` (`signal_nets`, `river_nets`, `nets_connected` by the board's own
connectivity, `by_status` river / crossing / local / unreached, `lanes` against `density` (the
least any lane assignment can have), `widest_mm` against `least_width_mm`, `planned_vias`,
`greedy_vias` (before the improving moves), `vias`, `dives`, `unresolved`, `tracks`, `arcs`,
`pieces`, `build_ms`, `rounds`, `best_round`, `fan_s_mm`), `problems`, `nets` (per net its
status, `why` when left out, lane, interval and events: kind, side, `s_mm`, pad, `dives`, `vias`,
`crossed`), `profile` (per mm along the spine: nets in the river, lanes in use, width) and with
`swaps` a `swap_advice` (`ranked` and `sequence`: pads, nets, planned vias before and after;
with `apply`, `before` and `applied`, the summary then being the river after the swaps).

Worked example: `qa/data/pcbnew/braid_river/drive_river.json` on the board
`make_river_board.py` writes (47 signal nets, an LQFP-48 and three SOICs about a 100 x 70 mm
two-layer board, a GND pour on the back):

    BRAID_OUT=/abs/out BRAID_JOB=$PWD/../qa/data/pcbnew/braid_river/drive_river.json \
        ./qa/tests/pcbnew/qa_pcbnew --run_test=BraidDrive/Job --log_level=message


## What the driver cannot do that the GUI can

- Drag in between: a drag is many frames; the driver makes each edit at once (the end state
  is the same, and so is the undo step). A peel handle's drag snaps to spots a track pitch
  apart; `exit` takes the arclength as asked.
- Choose a regrouping by dropping on a point: it chooses by stage, kind or option index.
- Draw with the head following the mouse before finishing (no preview frames), or go back to
  drawing from editing; replace the spine with a later `spine` step instead.
- Cycle the other layer with +/-: name the layer.
- Interactive router options outside the braid (shove, walkaround of other modes), zone refill,
  and the GUI's own undo of an accepted bundle or an edit session: rerun the job without the
  step (`BraidDrive/BraidUndoRedoSwap` checks the generator's side of undo).
