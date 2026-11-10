#!/usr/bin/env python3
"""Writes braid_peel.kicad_pcb: a playground for peel-offs in KiCad's Route Braid mode.

Nets leave a bundle along the way, each to a pad of its own beside the spine.  Two copper
layers, left to right, after braid-router's testboard/make_board.py:

  P  J1 -> U1, U2, J2   a 10-net bus: P1-P3 leave on the left (above the path) at U1,
                        P8-P10 on the right (below it) at U2 further along, P4-P7 ride on to J2
  Q  J3 -> U3, J4       6 nets: Q4, in the middle of the bundle, leaves on the left first, so it
                        crosses Q1-Q3 (a stage) before its exit
  R  J5 -> U4, J6       5 nets: R4 must cross R1-R3 to leave on the left near the end; B.Cu
                        copper under the bundle most of the way leaves room for the stage only
                        after it, which then ends after R4 must leave (INSIDE)
  S  J7 -> U5, U6, J8   4 nets: S4's pad lies behind an F.Cu wall (its peel hops to B.Cu and
                        back); S3's pad is walled in on both layers (left out)
  T  J9 -> J10          4 nets on a castellated header, two pads of each net on J9: the far end
                        is J10, never the twin on J9

Run it again to reset the board to unrouted.  Board coordinates in the comments are local;
the file adds OX, OY.
"""
import pathlib
import uuid

OX, OY = 40.0, 40.0          # board origin on the sheet
PITCH = 2.54


def build():
    W, H = 165.0, 160.0
    out, nets = [], [""]

    def u(): return str(uuid.uuid4())
    def net(name):
        if name not in nets: nets.append(name)
        return nets.index(name)
    def xy(x, y): return f"{OX + x:.4f} {OY + y:.4f}"

    def footprint(ref, value, x, y, pads, name):
        s = [f'  (footprint "braid:{name}" (layer "F.Cu") (uuid "{u()}") (at {xy(x, y)})',
             f'    (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (uuid "{u()}") (effects (font (size 1 1) (thickness 0.15))))',
             f'    (property "Value" "{value}" (at 0 -4.5 0) (layer "F.Fab") (uuid "{u()}") (effects (font (size 1 1) (thickness 0.15))))']
        s += pads + ["  )"]
        out.append("\n".join(s))

    def smd(i, px, py, n, sx=2.4, sy=1.2):
        nn = f'(net {net(n)} "{n}")'
        return (f'    (pad "{i}" smd roundrect (at {px:.3f} {py:.3f}) (size {sx} {sy}) '
                f'(layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.25) {nn} (uuid "{u()}"))')

    def column(ref, value, x, y, names):
        """Connector pads down the board, PITCH apart: the bundle's ends."""
        pads = [smd(i + 1, 0, i * PITCH, n) for i, n in enumerate(names)]
        footprint(ref, value, x, y, pads, f"SMD_1x{len(names)}")

    def row(ref, value, x, y, names):
        """A part's pads across the board, PITCH apart, long axis up and down: where nets
        peel off to."""
        pads = [smd(i + 1, i * PITCH, 0, n, 0.8, 1.6) for i, n in enumerate(names)]
        footprint(ref, value, x, y, pads, f"SMD_row{len(names)}")

    def hole(ref, x, y, d=3.2):
        footprint(ref, f"hole {d}mm", x, y,
                  [f'    (pad "" np_thru_hole circle (at 0 0) (size {d} {d}) (drill {d}) (layers "*.Cu" "*.Mask") (uuid "{u()}"))'],
                  f"Hole_{d}mm")

    def track(x1, y1, x2, y2, layer, n, w=0.25):
        out.append(f'  (segment (start {xy(x1, y1)}) (end {xy(x2, y2)}) (width {w}) (layer "{layer}") (net {net(n)}) (uuid "{u()}"))')

    def box(x0, y0, x1, y1, layer, n, w=0.4):
        track(x0, y0, x1, y0, layer, n, w); track(x1, y0, x1, y1, layer, n, w)
        track(x1, y1, x0, y1, layer, n, w); track(x0, y1, x0, y0, layer, n, w)

    def text(s, x, y):
        out.append(f'  (gr_text "{s}" (at {xy(x, y)}) (layer "F.SilkS") (uuid "{u()}") (effects (font (size 1.5 1.5) (thickness 0.2)) (justify left)))')

    L, R = 12.0, 152.0

    # Band P: the bus.  J1's pads from y 12 down; their middle is the spine's line.
    p = [f"P{i}" for i in range(1, 11)]
    column("J1", "P start", L, 12, p)
    mid = 12 + 4.5 * PITCH
    row("U1", "P1-P3 leave left", 44, mid - 9.5, p[0:3])
    row("U2", "P8-P10 leave right", 88, mid + 9.5, p[9:6:-1])
    column("J2", "P4-P7 end", R, mid - 1.5 * PITCH, p[3:7])
    text("P: 10-net bus, 3 leave left at U1, 3 right at U2, 4 ride on to J2", 30, 4)

    # Band Q: the net that leaves first starts in the middle
    q = [f"Q{i}" for i in range(1, 7)]
    y0 = 52
    column("J3", "Q start", L, y0, q)
    mid = y0 + 2.5 * PITCH
    row("U3", "Q4 leaves left first", 56, mid - 9.5, ["Q4"])
    column("J4", "Q end", R, mid - 2 * PITCH, ["Q1", "Q2", "Q3", "Q5", "Q6"])
    text("Q: Q4 crosses Q1-Q3 before it leaves", 30, y0 - 7)

    # Band R: R4 leaves left near the end from the middle of the bundle; B.Cu copper under
    # the bundle most of the way leaves room for its stage only after it, too late
    r = [f"R{i}" for i in range(1, 6)]
    y0 = 80
    column("J5", "R start", L, y0, r)
    mid = y0 + 2 * PITCH
    row("U4", "R4 leaves left", 57, mid - 8.0, ["R4"])
    column("J6", "R end", 66, mid - 1.5 * PITCH, ["R1", "R2", "R3", "R5"])
    track(14, mid, 52, mid, "B.Cu", "OBS_RB", 4.0)
    text("R: R4 must leave from inside: B.Cu under the bundle, no room for its stage", 30, y0 - 6)

    # Band S: a peel behind an F.Cu wall (it hops), and a pad walled in (left out)
    s = [f"S{i}" for i in range(1, 5)]
    y0 = 108
    column("J7", "S start", L, y0, s)
    mid = y0 + 1.5 * PITCH
    row("U5", "S4 behind an F.Cu wall", 62, mid + 9.0, ["S4"])
    track(48, mid + 5.5, 80, mid + 5.5, "F.Cu", "WALL_F", 0.4)
    row("U6", "S3 walled in", 108, mid + 9.0, ["S3"])
    box(105.5, mid + 6.5, 110.5, mid + 11.5, "F.Cu", "WALL_S3")
    box(105.5, mid + 6.5, 110.5, mid + 11.5, "B.Cu", "WALL_S3")
    column("J8", "S end", R, mid - 0.5 * PITCH, ["S1", "S2"])
    text("S: S4 hops a wall, S3 is walled in", 30, y0 - 6)

    # Band T: a castellated header, each net on two pads of J9 (the edge and the inside): a net's
    # far end is never its twin on its own part
    t = [f"T{i}" for i in range(1, 5)]
    y0 = 135
    pads = []
    for i, n in enumerate(t):
        pads.append(smd(2 * i + 1, 0, i * PITCH, n))
        pads.append(smd(2 * i + 2, -3.0, i * PITCH, n, 1.2, 1.2))
    footprint("J9", "T start, twin pads", L, y0, pads, "Castellated_1x4")
    column("J10", "T end", R, y0, t)
    text("T: twin pads on J9 (castellated): the far end is J10", 30, y0 - 6)

    # Corner mounting holes
    for k, (hx, hy) in enumerate(((4, 4), (W - 4, 4), (4, H - 4), (W - 4, H - 4))):
        hole(f"H{k + 1}", hx, hy)

    out.append(f'  (gr_rect (start {xy(0, 0)}) (end {xy(W, H)}) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (uuid "{u()}"))')

    head = '''(kicad_pcb (version 20240108) (generator "braid_peel") (generator_version "8.0")
  (general (thickness 1.6))
  (paper "A4")
  (layers
    (0 "F.Cu" signal) (31 "B.Cu" signal)
    (34 "B.Paste" user) (35 "F.Paste" user)
    (36 "B.SilkS" user "B.Silkscreen") (37 "F.SilkS" user "F.Silkscreen")
    (38 "B.Mask" user) (39 "F.Mask" user)
    (44 "Edge.Cuts" user)
    (46 "B.CrtYd" user "B.Courtyard") (47 "F.CrtYd" user "F.Courtyard")
    (48 "B.Fab" user) (49 "F.Fab" user)
  )
  (setup (pad_to_mask_clearance 0))
'''
    netlines = "\n".join(f'  (net {i} "{n}")' for i, n in enumerate(nets))
    return head + netlines + "\n" + "\n".join(out) + "\n)\n", len(nets) - 1


def main():
    here = pathlib.Path(__file__).parent
    board, count = build()
    (here / "braid_peel.kicad_pcb").write_text(board)
    pro = here / "braid_peel.kicad_pro"

    if not pro.exists():
        pro.write_text('{\n  "meta": { "filename": "%s", "version": 1 }\n}\n' % pro.name)

    print("wrote", here / "braid_peel.kicad_pcb", count, "nets")


if __name__ == "__main__":
    main()
