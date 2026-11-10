#!/usr/bin/env python3
"""Writes pads_board.kicad_pcb: the end cases of the braid trial on real boards, cut down to the
footprints involved, for the placer's tests (test_pns_braid_placer.cpp, PnsBraidPadsBoard).

Two copper layers, through vias, left to right:

  V  J1 -> J2   10 nets onto an FPC-like row on B.Cu only, 0.5 mm apart (the CM5's J802 end):
                every net changes layer near the pads, closer together than a via pitch, with
                other copper either side of the way in (the via fan must stagger)
  D  J3 -> J4   four differential pairs, D0_P/D0_N .. D3_P/D3_N, the pairs' order changed at
                the end (D1 D0 D3 D2): the pairs that cross dive in stages, each pair together
  F  J5 -> J6   two rows facing each other 9 mm apart, in the same order (the ISA fingers to a
                74LS245 of interf_u): shorter than any body with fans at both ends

Run it again to reset the board to unrouted.  Board coordinates in the comments are local;
the file adds OX, OY.
"""
import pathlib
import uuid

OX, OY = 40.0, 40.0
PITCH = 1.27


def build():
    W, H = 110.0, 100.0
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

    def smd(i, px, py, n, sx=1.2, sy=0.6, side="F"):
        nn = f'(net {net(n)} "{n}")'
        return (f'    (pad "{i}" smd roundrect (at {px:.3f} {py:.3f}) (size {sx} {sy}) '
                f'(layers "{side}.Cu" "{side}.Paste" "{side}.Mask") (roundrect_rratio 0.25) {nn} (uuid "{u()}"))')

    def column(ref, value, x, y, names, pitch=PITCH, sx=1.2, sy=0.6, side="F"):
        pads = [smd(i + 1, 0, i * pitch, n, sx, sy, side) for i, n in enumerate(names)]
        footprint(ref, value, x, y, pads, f"SMD_1x{len(names)}_{side}")

    def track(x1, y1, x2, y2, layer, n, w=0.25):
        out.append(f'  (segment (start {xy(x1, y1)}) (end {xy(x2, y2)}) (width {w}) (layer "{layer}") (net {net(n)}) (uuid "{u()}"))')

    def text(s, x, y):
        out.append(f'  (gr_text "{s}" (at {xy(x, y)}) (layer "F.SilkS") (uuid "{u()}") (effects (font (size 1.5 1.5) (thickness 0.2)) (justify left)))')

    # Band V: J1's column 1.27 mm apart; J2's FPC row on B.Cu, 0.5 mm apart, centred on it
    v = [f"V{i}" for i in range(1, 11)]
    y0 = 12
    column("J1", "V start", 12, y0, v)
    mid = y0 + 4.5 * PITCH
    column("J2", "V end, B.Cu", 60, mid - 4.5 * 0.5, v, 0.5, 1.2, 0.3, "B")

    # Other copper either side of the way in, on both layers
    for side in (-1, 1):
        for layer in ("F.Cu", "B.Cu"):
            track(55.0, mid + side * 3.9, 61.5, mid + side * 3.9, layer, "WALL_V", 1.0)

    text("V: onto B.Cu pads 0.5 mm apart: the via fan", 10, y0 - 7)

    # Band D: four pairs, the pairs' order changed at the end
    pairs = [(f"D{k}_P", f"D{k}_N") for k in range(4)]
    y0 = 45
    column("J3", "D start", 12, y0, [n for p in pairs for n in p])
    mid = y0 + 3.5 * PITCH
    column("J4", "D end", 92, y0, [n for k in (1, 0, 3, 2) for n in pairs[k]])
    text("D: four pairs, order D1 D0 D3 D2 at the end", 10, y0 - 7)

    # Band F: two rows facing each other 9 mm apart, the same order
    f = [f"F{i}" for i in range(1, 9)]
    y0 = 75
    column("J5", "F fingers", 12, y0, f, 2.54, 2.0, 1.2)
    column("J6", "F part", 21, y0, f, 2.54, 2.0, 1.2)
    text("F: facing rows 9 mm apart", 10, y0 - 7)

    out.append(f'  (gr_rect (start {xy(0, 0)}) (end {xy(W, H)}) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (uuid "{u()}"))')

    head = '''(kicad_pcb (version 20240108) (generator "braid_pads") (generator_version "8.0")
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
    (here / "pads_board.kicad_pcb").write_text(board)
    pro = here / "pads_board.kicad_pro"

    if not pro.exists():
        pro.write_text('{\n  "meta": { "filename": "%s", "version": 1 }\n}\n' % pro.name)

    print("wrote", here / "pads_board.kicad_pcb", count, "nets")


if __name__ == "__main__":
    main()
