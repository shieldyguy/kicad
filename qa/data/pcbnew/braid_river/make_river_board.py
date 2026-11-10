#!/usr/bin/env python3
"""Writes braid_river.kicad_pcb: a believable small two-layer board for the braid river, one braid
routing most of a board.

Board local coordinates (the file adds OX, OY = 50, 50), 100 x 70 mm, y down:

  J1   a 1x28 2.0 mm header on the left edge, the river's start (pin 1 at the top)
  J2   a 1x26 header on the right edge, its end
  U1   an LQFP-48 above the river's start half; bottom row and the lower side pins to the river
  U3   an SOIC-8 above the far half, its bottom row to the river
  U2   an SOIC-20 below the start half, its top row to the river
  U4   an SOIC-14 below the far half
  R1-R4  series resistors (0603, along the river) below it: J1 -> Rk.1, Rk.2 -> J2
  R5 R6  I2C pull-ups above it (pad 2 to +3V3): SDA and SCL are three-pad nets J1, Rk, U1
  C1-C4  decoupling (GND, +3V3), not the river's
  H1-H4 mounting holes at the corners, H5 H6 in the river's way
  GND   a B.Cu pour over the whole board; GND and +3V3 are not the river's

Signal nets (47):
  A1-A8   J1 -> U1 bottom row (a little shuffled at U1)
  T1-T6   J1 -> J2 straight through (shuffled at J2)
  D1-D6   U1 -> J2
  B1-B4   J1 -> U2,   E1-E4  U2 -> J2
  S1-S4   J1 -> R1-R4.1,  S1o-S4o  R1-R4.2 -> J2
  SDA SCL J1 -> R5/R6.1 -> U1           (three pads)
  M1 M2   U1 -> U3 -> J2                (three pads)
  N1 N2   J1 -> U2 -> U4                (three pads)
  X1 X2   U1 -> U4 across the river,  Y1 Y2  U3 -> U4 across the river
  Z1      U4 -> J2
Writes braid_river_pads.json too: every pad's absolute position, for drawing spines.
"""
import json
import math
import pathlib
import uuid

OX, OY = 50.0, 50.0
W, H = 100.0, 70.0

out, nets = [], [""]
pads_abs = {}


_count = [0]


def _u():
    _count[0] += 1
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"braid-river-{_count[0]}"))


def net(name):
    if name not in nets:
        nets.append(name)
    return nets.index(name)


def xy(x, y):
    return f"{OX + x:.4f} {OY + y:.4f}"


def rot(px, py, a):
    r = math.radians(a)
    return px * math.cos(r) + py * math.sin(r), -px * math.sin(r) + py * math.cos(r)


def footprint(ref, value, x, y, padlist, name, a=0.0, body=None):
    """padlist: (number, px, py, net, kind, sx, sy, drill)"""
    s = [f'  (footprint "river:{name}" (layer "F.Cu") (uuid "{_u()}") (at {xy(x, y)} {a:g})',
         f'    (property "Reference" "{ref}" (at 0 0 {a:g}) (layer "F.SilkS") (uuid "{_u()}") (effects (font (size 0.8 0.8) (thickness 0.12))))',
         f'    (property "Value" "{value}" (at 0 1 {a:g}) (layer "F.Fab") (uuid "{_u()}") (effects (font (size 0.8 0.8) (thickness 0.12))))']
    if body:
        bx, by = body
        s.append(f'    (fp_rect (start {-bx / 2:.3f} {-by / 2:.3f}) (end {bx / 2:.3f} {by / 2:.3f}) (stroke (width 0.1) (type default)) (fill none) (layer "F.Fab") (uuid "{_u()}"))')
    for (num, px, py, n, kind, sx, sy, drill) in padlist:
        nn = f' (net {net(n)} "{n}")' if n else ""
        if kind == "smd":
            s.append(f'    (pad "{num}" smd roundrect (at {px:.3f} {py:.3f} {a:g}) (size {sx} {sy}) '
                     f'(layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.25){nn} (uuid "{_u()}"))')
        elif kind == "tht":
            s.append(f'    (pad "{num}" thru_hole circle (at {px:.3f} {py:.3f} {a:g}) (size {sx} {sx}) (drill {drill}) '
                     f'(layers "*.Cu" "*.Mask"){nn} (uuid "{_u()}"))')
        elif kind == "npth":
            s.append(f'    (pad "" np_thru_hole circle (at {px:.3f} {py:.3f}) (size {sx} {sx}) (drill {sx}) '
                     f'(layers "*.Cu" "*.Mask") (uuid "{_u()}"))')
        dx, dy = rot(px, py, a)
        if num:
            pads_abs[f"{ref}.{num}"] = [round(OX + x + dx, 3), round(OY + y + dy, 3), n]
    s.append("  )")
    out.append("\n".join(s))


def header(ref, x, y, names, pitch=2.0):
    pl = [(i + 1, 0, i * pitch, n, "tht", 1.5, 1.5, 0.9) for i, n in enumerate(names)]
    footprint(ref, f"1x{len(names)} {pitch} mm", x, y, pl, f"PinHeader_1x{len(names)}")


def lqfp48(ref, x, y, bottom, right, left, top):
    """bottom: 12 nets left to right; right: 12 top to bottom; left: 12 top to bottom; top 12."""
    pl = []
    e, p = 4.3, 0.5
    k = 1
    for i, n in enumerate(left):          # 1-12 down the left
        pl.append((k, -e, -2.75 + i * p, n, "smd", 1.5, 0.3, 0)); k += 1
    for i, n in enumerate(bottom):        # 13-24 along the bottom
        pl.append((k, -2.75 + i * p, e, n, "smd", 0.3, 1.5, 0)); k += 1
    for i, n in enumerate(reversed(right)):   # 25-36 up the right
        pl.append((k, e, 2.75 - i * p, n, "smd", 1.5, 0.3, 0)); k += 1
    for i, n in enumerate(reversed(top)):     # 37-48 along the top, right to left
        pl.append((k, 2.75 - i * p, -e, n, "smd", 0.3, 1.5, 0)); k += 1
    footprint(ref, "LQFP-48", x, y, pl, "LQFP-48_7x7mm_P0.5mm", body=(7, 7))


def soic(ref, x, y, top, bottom, e, pitch=1.27):
    """Rows along x: top row left to right, bottom row left to right; pads 0.6 x 1.5."""
    n = len(top)
    pl = []
    k = 1
    x0 = -(n - 1) * pitch / 2
    for i, nn in enumerate(bottom):
        pl.append((k, x0 + i * pitch, e, nn, "smd", 0.6, 1.5, 0)); k += 1
    for i, nn in enumerate(reversed(top)):
        pl.append((k, -x0 - i * pitch, -e, nn, "smd", 0.6, 1.5, 0)); k += 1
    footprint(ref, f"SOIC-{2 * n}", x, y, pl, f"SOIC-{2 * n}", body=((n - 1) * pitch + 1.2, 2 * e - 2.0))


def r0603(ref, x, y, n1, n2, a=0.0):
    pl = [(1, -0.8, 0, n1, "smd", 0.8, 0.95, 0), (2, 0.8, 0, n2, "smd", 0.8, 0.95, 0)]
    footprint(ref, "0603", x, y, pl, "R_0603", a, body=(1.6, 0.8))


holes = [0]


def hole(x, y, d=3.2):
    holes[0] += 1
    footprint(f"H{holes[0]}", f"hole {d}", x, y, [("", 0, 0, "", "npth", d, d, d)], f"Hole_{d}")


# ---- nets
A = [f"A{i}" for i in range(1, 9)]
T = [f"T{i}" for i in range(1, 7)]
D = [f"D{i}" for i in range(1, 7)]
B = [f"B{i}" for i in range(1, 5)]
E = [f"E{i}" for i in range(1, 5)]
S = [f"S{i}" for i in range(1, 5)]
So = [f"S{i}o" for i in range(1, 5)]

# J1 top to bottom: what goes up first, then through, then down
j1 = (["GND", "SDA", "SCL"] + A + T + S + ["N1", "N2"] + B + ["GND"])
header("J1", 4.0, 8.0, j1)                                  # 28 pins, y 8 .. 62

# J2 top to bottom
j2 = (["GND"] + [D[i] for i in (0, 1, 3, 2, 4, 5)] + ["M1", "M2"] + [T[i] for i in (0, 2, 1, 3, 5, 4)]
      + E + ["Z1"] + So + ["GND"])
header("J2", 96.0, 10.0, j2)                                # 26 pins, y 10 .. 60

# U1 above the start half: bottom row A (shuffled) then D1-D4; right side, lower half: D5 D6, M1 M2,
# X1 X2; left side, lower: SDA SCL
lqfp48("U1", 34.0, 15.0,
       bottom=[A[i] for i in (1, 0, 2, 4, 3, 5, 7, 6)] + D[0:4],
       right=["+3V3", "GND", "", "", "", "", D[4], D[5], "M1", "M2", "X1", "X2"],
       left=["+3V3", "GND", "", "", "", "", "", "", "", "", "SDA", "SCL"],
       top=["GND", "+3V3"] + [""] * 10)

# U3 above the far half: bottom row M1 M2 Y1 Y2
soic("U3", 70.0, 14.0, top=["+3V3", "", "", "GND"], bottom=["M1", "M2", "Y1", "Y2"], e=2.7)

# U2 below the start half: top row B1-B4 N1 N2 E1-E4
soic("U2", 34.0, 55.0, top=B + ["N1", "N2"] + E, bottom=["GND"] + [""] * 8 + ["+3V3"], e=4.65)

# U4 below the far half: top row X1 X2 Y1 Y2 N1 N2 Z1
soic("U4", 73.0, 56.0, top=["X1", "X2", "Y1", "Y2", "N1", "N2", "Z1"],
     bottom=["GND"] + [""] * 5 + ["+3V3"], e=2.7)

# Series resistors below the river, in a column, along it
for k in range(4):
    r0603(f"R{k + 1}", 58.0, 48.0 + 2.4 * k, S[k], So[k])

# I2C pull-ups above the river's start
r0603("R5", 21.0, 26.5, "SDA", "+3V3", a=90)
r0603("R6", 23.0, 26.5, "SCL", "+3V3", a=90)

# Decoupling, out of the river's way
r0603("C1", 27.0, 8.0, "+3V3", "GND", a=90)
r0603("C2", 41.0, 8.0, "+3V3", "GND", a=90)
r0603("C3", 76.0, 14.0, "+3V3", "GND", a=90)
r0603("C4", 46.0, 55.0, "+3V3", "GND", a=90)

# Mounting holes: the corners, and two in the river's way
for hx, hy in ((3.5, 3.5), (96.5, 3.5), (3.5, 66.5), (96.5, 66.5)):
    hole(hx, hy)
hole(47.0, 25.0)       # H5, above the river's bend
hole(57.0, 43.0)       # H6, below it

out.append(f'  (gr_rect (start {xy(0, 0)}) (end {xy(W, H)}) (stroke (width 0.15) (type default)) (fill none) (layer "Edge.Cuts") (uuid "{_u()}"))')

# A GND pour on the back, the whole board
pts = " ".join(f"(xy {xy(px, py)})" for px, py in ((0.5, 0.5), (W - 0.5, 0.5), (W - 0.5, H - 0.5), (0.5, H - 0.5)))
out.append(f'''  (zone (net {net("GND")}) (net_name "GND") (layer "B.Cu") (uuid "{_u()}") (name "GND") (hatch edge 0.5)
    (connect_pads (clearance 0.3)) (min_thickness 0.2) (filled_areas_thickness no)
    (fill yes (thermal_gap 0.4) (thermal_bridge_width 0.4))
    (polygon (pts {pts})))''')

head = '''(kicad_pcb (version 20240108) (generator "braid_river") (generator_version "8.0")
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

if __name__ == "__main__":
    here = pathlib.Path(__file__).parent
    netlines = "\n".join(f'  (net {i} "{n}")' for i, n in enumerate(nets))
    (here / "braid_river.kicad_pcb").write_text(head + netlines + "\n" + "\n".join(out) + "\n)\n")
    pro = here / "braid_river.kicad_pro"
    if not pro.exists():
        pro.write_text('{\n  "meta": { "filename": "braid_river.kicad_pro", "version": 1 }\n}\n')
    (here / "braid_river_pads.json").write_text(json.dumps(pads_abs, indent=0))
    signal = [n for n in nets[1:] if n not in ("GND", "+3V3")]
    print("wrote", here / "braid_river.kicad_pcb", len(nets) - 1, "nets,", len(signal), "signal")
