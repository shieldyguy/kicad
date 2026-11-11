"""make_field_board.py: the small 4-layer board the FieldDrive tests route (field_test.kicad_pcb).

A 40 x 30 mm board: U1 a 16-pin SOIC-like part in the middle, J1 an 8-pin through-hole header on
the left, R1..R4 0603 resistors on the right, C1 a decoupler; a GND zone on In1.Cu (the ground
plane); +3V3 in the "Power" net class (0.4 mm), so it is a rail.  Run it again to regenerate:

    python3 make_field_board.py      -> field_test.kicad_pcb, field_test.kicad_pro
"""
import json, os, uuid

HERE = os.path.dirname(os.path.abspath(__file__))
U = lambda: str(uuid.uuid5(uuid.NAMESPACE_URL, 'field_test/%d' % next(_n)))
_n = iter(range(1, 100000))

nets = ['']
def net(name):
    if name not in nets: nets.append(name)
    return '(net %d "%s")' % (nets.index(name), name)

fps = []

def footprint(name, ref, at, pads, rot=0):
    p = []
    for (num, kind, shape, x, y, w, h, n, extra) in pads:
        layers = '"*.Cu" "*.Mask"' if kind == 'thru_hole' else '"F.Cu" "F.Paste" "F.Mask"'
        drill = ' (drill 1.0)' if kind == 'thru_hole' else ''
        p.append('    (pad "%s" %s %s (at %g %g%s) (size %g %g)%s (layers %s)%s %s (uuid "%s"))'
                 % (num, kind, shape, x, y, (' %g' % rot) if rot else '', w, h, drill, layers, extra, net(n) if n else '', U()))
    fps.append('  (footprint "field:%s" (layer "F.Cu") (uuid "%s") (at %g %g%s)\n'
               '    (property "Reference" "%s" (at 0 -3 0) (layer "F.SilkS") (uuid "%s") (effects (font (size 1 1) (thickness 0.15))))\n'
               '    (property "Value" "%s" (at 0 3 0) (layer "F.Fab") (uuid "%s") (effects (font (size 1 1) (thickness 0.15))))\n%s\n  )'
               % (name, U(), at[0], at[1], (' %g' % rot) if rot else '', ref, U(), name, U(), '\n'.join(p)))

RR = '(roundrect_rratio 0.25)'
# U1: 2 x 8, pitch 1.27, rows 5.4 apart
u1 = []
left = ['S1', 'S2', 'S3', 'S4', 'S5', 'S6', 'S7', 'S8']
right = ['GND', '+3V3', 'T1', 'T2', 'T3', 'T4', 'GND', '+3V3']
for i in range(8):
    u1.append((str(i + 1), 'smd', 'roundrect', -2.7, -4.445 + 1.27 * i, 1.5, 0.6, left[i], RR))
for i in range(8):
    u1.append((str(16 - i), 'smd', 'roundrect', 2.7, -4.445 + 1.27 * i, 1.5, 0.6, right[i], RR))
footprint('SOIC16', 'U1', (20, 15), u1)
# J1: 1 x 8 header, pitch 2.54
footprint('Header_1x8', 'J1', (5, 6.11), [(str(i + 1), 'thru_hole', 'circle' if i else 'rect', 0, 2.54 * i, 1.7, 1.7, left[i], '') for i in range(8)])
# J2: power in
footprint('Header_1x2', 'J2', (5, 27), [('1', 'thru_hole', 'rect', 0, 0, 1.7, 1.7, '+3V3', ''), ('2', 'thru_hole', 'circle', 2.54, 0, 1.7, 1.7, 'GND', '')])
# R1..R4: 0603 to GND
for k in range(4):
    footprint('R_0603', 'R%d' % (k + 1), (33, 9 + 3 * k), [('1', 'smd', 'roundrect', -0.8, 0, 0.9, 0.95, 'T%d' % (k + 1), RR), ('2', 'smd', 'roundrect', 0.8, 0, 0.9, 0.95, 'GND', RR)])
# C1: decoupler
footprint('C_0603', 'C1', (27, 24), [('1', 'smd', 'roundrect', -0.8, 0, 0.9, 0.95, '+3V3', RR), ('2', 'smd', 'roundrect', 0.8, 0, 0.9, 0.95, 'GND', RR)])

W, H = 40, 30
edges = '\n'.join('  (gr_line (start %g %g) (end %g %g) (stroke (width 0.1) (type solid)) (layer "Edge.Cuts") (uuid "%s"))' % (a + (U(),))
                  for a in [(0, 0, W, 0), (W, 0, W, H), (W, H, 0, H), (0, H, 0, 0)])
zone = '''  (zone (net %d) (net_name "GND") (layer "In1.Cu") (uuid "%s") (hatch edge 0.5)
    (connect_pads (clearance 0.2))
    (min_thickness 0.2)
    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))
    (polygon (pts (xy 0 0) (xy %g 0) (xy %g %g) (xy 0 %g)))
  )''' % (nets.index('GND') if 'GND' in nets else net('GND') and nets.index('GND'), U(), W, W, H, H)

head = '''(kicad_pcb (version 20240108) (generator "field_test") (generator_version "8.0")
  (general (thickness 1.6))
  (paper "A4")
  (layers
    (0 "F.Cu" signal) (1 "In1.Cu" power) (2 "In2.Cu" signal) (31 "B.Cu" signal)
    (34 "B.Paste" user) (35 "F.Paste" user)
    (36 "B.SilkS" user "B.Silkscreen") (37 "F.SilkS" user "F.Silkscreen")
    (38 "B.Mask" user) (39 "F.Mask" user)
    (44 "Edge.Cuts" user)
    (46 "B.CrtYd" user "B.Courtyard") (47 "F.CrtYd" user "F.Courtyard")
    (48 "B.Fab" user) (49 "F.Fab" user)
  )
  (setup (pad_to_mask_clearance 0))
'''
body = '\n'.join(fps)
text = head + '\n'.join('  (net %d "%s")' % (i, n) for i, n in enumerate(nets)) + '\n' + body + '\n' + edges + '\n' + zone + '\n)\n'
open(os.path.join(HERE, 'field_test.kicad_pcb'), 'w').write(text)

pro = {
    "board": {"design_settings": {"rules": {"min_clearance": 0.15, "min_track_width": 0.2, "min_via_diameter": 0.45,
                                            "min_through_hole_diameter": 0.2, "min_copper_edge_clearance": 0.5,
                                            "min_hole_clearance": 0.2, "min_hole_to_hole": 0.25, "min_via_annular_width": 0.1}}},
    "meta": {"filename": "field_test.kicad_pro", "version": 1},
    "net_settings": {
        "classes": [
            {"name": "Default", "clearance": 0.15, "track_width": 0.2, "via_diameter": 0.45, "via_drill": 0.2,
             "diff_pair_gap": 0.25, "diff_pair_width": 0.2, "microvia_diameter": 0.3, "microvia_drill": 0.1, "wire_width": 6, "bus_width": 12,
             "line_style": 0, "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)", "priority": 2147483647},
            {"name": "Power", "clearance": 0.15, "track_width": 0.4, "via_diameter": 0.45, "via_drill": 0.2,
             "diff_pair_gap": 0.25, "diff_pair_width": 0.2, "microvia_diameter": 0.3, "microvia_drill": 0.1, "wire_width": 6, "bus_width": 12,
             "line_style": 0, "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)", "priority": 0}],
        "meta": {"version": 4},
        "netclass_patterns": [{"netclass": "Power", "pattern": "+3V3"}]},
}
json.dump(pro, open(os.path.join(HERE, 'field_test.kicad_pro'), 'w'), indent=2)
print('wrote field_test.kicad_pcb with', len(nets) - 1, 'nets')
