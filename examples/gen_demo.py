#!/usr/bin/env python3
"""Generate the synthetic demo board: a 1.0 mm BGA wired to a connector.

    python3 examples/gen_demo.py [OUTDIR] [--bytes N]

Writes demo.kicad_pcb (KiCad 7 format, opens in KiCad 7 and later),
demo.kicad_pro (net classes) and demo.kicad_dru (neck-down rule in the BGA).
The board is invented for testing; it is not a real product.
"""

import json
import math
import os
import sys
import uuid

LAYERS = """  (layers
    (0 "F.Cu" signal)
    (1 "In1.Cu" signal)
    (2 "In2.Cu" signal)
    (31 "B.Cu" signal)
    (32 "B.Adhes" user "B.Adhesive")
    (33 "F.Adhes" user "F.Adhesive")
    (34 "B.Paste" user)
    (35 "F.Paste" user)
    (36 "B.SilkS" user "B.Silkscreen")
    (37 "F.SilkS" user "F.Silkscreen")
    (38 "B.Mask" user)
    (39 "F.Mask" user)
    (40 "Dwgs.User" user "User.Drawings")
    (41 "Cmts.User" user "User.Comments")
    (42 "Eco1.User" user "User.Eco1")
    (43 "Eco2.User" user "User.Eco2")
    (44 "Edge.Cuts" user)
    (45 "Margin" user)
    (46 "B.CrtYd" user "B.Courtyard")
    (47 "F.CrtYd" user "F.Courtyard")
    (48 "B.Fab" user)
    (49 "F.Fab" user)
  )"""


STACKUP = """    (stackup
      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01) (epsilon_r 3.8))
      (layer "F.Cu" (type "copper") (thickness 0.035))
      (layer "dielectric 1" (type "prepreg") (thickness 0.2) (material "FR4") (epsilon_r 4.3) (loss_tangent 0.02))
      (layer "In1.Cu" (type "copper") (thickness 0.0175))
      (layer "dielectric 2" (type "core") (thickness 1.065) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
      (layer "In2.Cu" (type "copper") (thickness 0.0175))
      (layer "dielectric 3" (type "prepreg") (thickness 0.2) (material "FR4") (epsilon_r 4.3) (loss_tangent 0.02))
      (layer "B.Cu" (type "copper") (thickness 0.035))
      (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01) (epsilon_r 3.8))
      (copper_finish "ENIG")
      (dielectric_constraints no)
    )"""


def U():
    return str(uuid.uuid4())


def q(s):
    return '"%s"' % s


class Gen:
    def __init__(self, nbytes=2, swap_pairs=False):
        self.swap_pairs = swap_pairs
        self.nets = [""]
        self.fps = []
        self.nbytes = nbytes

    def net(self, name):
        if name not in self.nets:
            self.nets.append(name)
        return self.nets.index(name)

    def netref(self, name):
        return "(net %d %s)" % (self.net(name), q(name)) if name else ""

    def footprint(self, lib, ref, x, y, rot, pads, court, layer="F.Cu"):
        r = (" %g" % rot) if rot else ""
        cx0, cy0, cx1, cy1 = court
        s = ['  (footprint %s (layer %s) (tstamp %s) (at %g %g%s)' % (q(lib), q(layer), U(), x, y, r),
             '    (fp_text reference %s (at 0 %g%s) (layer "F.SilkS") (tstamp %s) (effects (font (size 0.8 0.8) (thickness 0.12))))'
             % (q(ref), cy0 - 0.8, r, U()),
             '    (fp_text value %s (at 0 %g%s) (layer "F.Fab") (tstamp %s) (effects (font (size 0.8 0.8) (thickness 0.12))))'
             % (q(lib.split(":")[-1]), cy1 + 0.8, r, U()),
             '    (attr smd)',
             '    (fp_rect (start %g %g) (end %g %g) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd") (tstamp %s))'
             % (cx0, cy0, cx1, cy1, U())]
        for (num, kind, shape, px, py, w, h, net, drill) in pads:
            ang = (" %g" % rot) if rot else ""
            lay = '"*.Cu" "*.Mask"' if kind == "thru_hole" else ('"F.Cu" "F.Paste" "F.Mask"' if kind == "smd" else '"*.Cu" "*.Mask"')
            dr = " (drill %g)" % drill if drill else ""
            s.append('    (pad %s %s %s (at %g %g%s) (size %g %g)%s (layers %s) %s (tstamp %s))'
                     % (q(num), kind, shape, px, py, ang, w, h, dr, lay, self.netref(net), U()))
        s.append("  )")
        self.fps.append("\n".join(s))

    def build(self):
        nb = self.nbytes
        # ---- nets
        sig = []
        for b in range(nb):
            sig += ["/D%d" % (8 * b + i) for i in range(8)]
        pairs = ["/DQS%d" % b for b in range(nb)] + ["/CK"]
        # ---- U1: 12x12 BGA, 1.0 mm pitch, 0.45 mm balls, at (22, 32)
        bx, by, n = 22.0, 32.0, 12
        names = [r for r in "ABCDEFGHJKLM"]
        assign = {}
        # signals and pairs on the right half: outer column (col 11), then col 10, rows 0..11
        slots = [(r, c) for c in (11, 10, 9) for r in range(n)]
        # pairs need two adjacent balls in the outer column, stacked vertically
        pi = 0
        used = set()
        prow = [1, 5, 9]
        for k, p in enumerate(pairs):
            r = prow[k % len(prow)]
            c = 11 if k < 3 else 10
            assign[(r, c)] = p + "_P"
            assign[(r + 1, c)] = p + "_N"
            used |= {(r, c), (r + 1, c)}
        free = [s for s in slots if s not in used]
        # order signals so each byte sits next to its strobe
        for i, s_ in enumerate(sig):
            assign[free[i]] = s_
        pads = []
        for r in range(n):
            for c in range(n):
                px, py = (c - (n - 1) / 2) * 1.0, (r - (n - 1) / 2) * 1.0
                netn = assign.get((r, c))
                if netn is None:
                    netn = "GND" if (r + c) % 3 == 0 else ("+1V0" if (r + c) % 3 == 1 else "")
                    # inner balls only: outer free balls stay unconnected
                pads.append(("%s%d" % (names[r], c + 1), "smd", "circle", px, py, 0.45, 0.45, netn, 0))
        self.footprint("mars:BGA144_1.0mm", "U1", bx, by, 0, pads, (-6.6, -6.6, 6.6, 6.6))
        # ---- J1: 2 x 20 SMD connector at 0.8 mm pitch, rotated 90 deg, at (58, 32)
        jx, jy = 58.0, 32.0
        # row 0 (odd pins): pairs as P, N neighbours with a ground between pairs; row 1 (even pins): data
        row0 = []
        for p in pairs:
            # N, P keeps P on the same side as at the BGA; --swap-pairs reverses it (needs swap vias)
            row0 += ([p + "_P", p + "_N"] if self.swap_pairs else [p + "_N", p + "_P"]) + ["GND"]
        row0 += sig[len(sig) // 2:]
        row1 = sig[:len(sig) // 2]
        row0 += ["GND"] * (20 - len(row0))
        row1 += ["GND"] * (20 - len(row1))
        order = [row0[i // 2] if i % 2 == 0 else row1[i // 2] for i in range(40)]
        jp = []
        for i in range(40):
            row = i % 2
            col = i // 2
            px = (col - 9.5) * 0.8
            py = -1.5 if row == 0 else 1.5
            jp.append((str(i + 1), "smd", "rect", px, py, 0.45, 1.6, order[i], 0))
        # interleave: pairs on row 0 neighbours, signals spread over both rows
        self.footprint("mars:Conn_2x20_0.8mm", "J1", jx, jy, 90, jp, (-8.6, -2.6, 8.6, 2.6))
        # ---- obstacles: a decoupling column and mounting holes
        for i in range(4):
            y = 22.0 + i * 6.0
            self.footprint("mars:C_0402", "C%d" % (i + 1), 40.0, y, 90,
                           [("1", "smd", "roundrect", -0.48, 0, 0.56, 0.62, "+1V0", 0),
                            ("2", "smd", "roundrect", 0.48, 0, 0.56, 0.62, "GND", 0)], (-0.95, -0.5, 0.95, 0.5))
        for i, (hx, hy) in enumerate(((4, 4), (66, 4), (4, 56), (66, 56))):
            self.footprint("mars:MountingHole_2.2mm", "H%d" % (i + 1), hx, hy, 0,
                           [("", "np_thru_hole", "circle", 0, 0, 2.2, 2.2, "", 2.2)], (-1.6, -1.6, 1.6, 1.6))
        return sig, pairs

    def write(self, out):
        sig, pairs = self.build()
        os.makedirs(out, exist_ok=True)
        lines = ['(kicad_pcb (version 20221018) (generator mars_demo)',
                 '  (general (thickness 1.6))', '  (paper "A4")', LAYERS,
                 '  (setup', STACKUP, '    (pad_to_mask_clearance 0))']
        for i, nm in enumerate(self.nets):
            lines.append("  (net %d %s)" % (i, q(nm)))
        lines += self.fps
        lines.append('  (gr_rect (start 0 0) (end 70 60) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (tstamp %s))' % U())
        lines.append('  (zone (net %d) (net_name "GND") (layer "In1.Cu") (tstamp %s) (hatch edge 0.5) (connect_pads (clearance 0.2)) (min_thickness 0.2) (filled_areas_thickness no) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts (xy 0.5 0.5) (xy 69.5 0.5) (xy 69.5 59.5) (xy 0.5 59.5))))'
                     % (self.net("GND"), U()))
        lines.append(")")
        open(os.path.join(out, "demo.kicad_pcb"), "w").write("\n".join(lines) + "\n")
        pro = {
            "board": {"design_settings": {"rules": {"min_clearance": 0.09, "min_track_width": 0.09,
                                                    "min_via_diameter": 0.45, "min_through_hole_diameter": 0.2,
                                                    "min_hole_to_hole": 0.25, "min_hole_clearance": 0.2, "min_copper_edge_clearance": 0.3}}},
            "meta": {"filename": "demo.kicad_pro", "version": 1},
            "net_settings": {
                "classes": [
                    {"name": "Default", "clearance": 0.15, "track_width": 0.2, "via_diameter": 0.45, "via_drill": 0.2,
                     "diff_pair_width": 0.11, "diff_pair_gap": 0.125, "diff_pair_via_gap": 0.25,
                     "microvia_diameter": 0.3, "microvia_drill": 0.1, "wire_width": 6, "bus_width": 12,
                     "line_style": 0, "schematic_color": "rgba(0,0,0,0.000)", "pcb_color": "rgba(0,0,0,0.000)"},
                    {"name": "DATA", "clearance": 0.15, "track_width": 0.15, "via_diameter": 0.45, "via_drill": 0.2,
                     "diff_pair_width": 0.11, "diff_pair_gap": 0.125, "diff_pair_via_gap": 0.25,
                     "microvia_diameter": 0.3, "microvia_drill": 0.1, "wire_width": 6, "bus_width": 12,
                     "line_style": 0, "schematic_color": "rgba(0,0,0,0.000)", "pcb_color": "rgba(0,0,0,0.000)"},
                    {"name": "PAIR", "clearance": 0.15, "track_width": 0.11, "via_diameter": 0.45, "via_drill": 0.2,
                     "diff_pair_width": 0.11, "diff_pair_gap": 0.125, "diff_pair_via_gap": 0.25,
                     "microvia_diameter": 0.3, "microvia_drill": 0.1, "wire_width": 6, "bus_width": 12,
                     "line_style": 0, "schematic_color": "rgba(0,0,0,0.000)", "pcb_color": "rgba(0,0,0,0.000)"},
                ],
                "meta": {"version": 3},
                "net_colors": None,
                "netclass_assignments": None,
                "netclass_patterns": [{"netclass": "DATA", "pattern": "/D*"},
                                      {"netclass": "PAIR", "pattern": "/DQS*"},
                                      {"netclass": "PAIR", "pattern": "/CK_*"}],
            },
        }
        # KiCad's pattern matcher is a wildcard: '/D*' also catches /DQS*, so the PAIR patterns come first
        pro["net_settings"]["netclass_patterns"] = pro["net_settings"]["netclass_patterns"][1:] + pro["net_settings"]["netclass_patterns"][:1]
        json.dump(pro, open(os.path.join(out, "demo.kicad_pro"), "w"), indent=2)
        dru = """(version 1)
# DRC rules for the mars demo board (typical low-cost 4-layer fab limits)
(rule "Track width"
  (constraint track_width (min 0.09mm)))
(rule "Via"
  (constraint via_diameter (min 0.45mm))
  (constraint hole_size (min 0.2mm)))
(rule "Hole to hole"
  (constraint hole_to_hole (min 0.25mm)))
(rule "Edge"
  (constraint edge_clearance (min 0.3mm)))
(rule "Data neck-down in the BGA"
  (condition "A.NetClass == 'DATA' && A.intersectsCourtyard('U1')")
  (constraint track_width (min 0.1mm))
  (constraint clearance (min 0.1mm)))
(rule "Pairs"
  (condition "A.inDiffPair('/DQS*') || A.inDiffPair('/CK')")
  (constraint diff_pair_gap (min 0.12mm) (opt 0.125mm) (max 0.13mm))
  (constraint diff_pair_uncoupled (max 6mm)))
(rule "BGA field"
  (condition "A.intersectsCourtyard('U1')")
  (constraint clearance (min 0.1mm)))
"""
        open(os.path.join(out, "demo.kicad_dru"), "w").write(dru)
        return sig, pairs


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else os.path.join(os.path.dirname(__file__), "demo")
    nb = 2
    if "--bytes" in sys.argv:
        nb = int(sys.argv[sys.argv.index("--bytes") + 1])
    sig, pairs = Gen(nb, swap_pairs="--swap-pairs" in sys.argv).write(out)
    print("wrote %s: %d single nets, %d pairs" % (out, len(sig), len(pairs)))
