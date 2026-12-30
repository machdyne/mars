#!/usr/bin/env python3
"""Board-wide changes for JLCPCB JLC06161H-3313, zone fill and KiCad DRC. Needs KiCad's pcbnew
Python module (7.x); this step is not part of mars.

    assemble.py --routed work/noir-ddr-deskewed.kicad_pcb work/noir-v1.kicad_pro work/noir-noddr.kicad_pcb work/out
    assemble.py --hand   work/noir-v1.kicad_pcb           work/noir-v1.kicad_pro work/noir-noddr.kicad_pcb work/hand

--routed: the DDR3 is already routed at JLC widths (mars). --hand: the original hand routing is
kept and only its widths change (no centreline moves). Both get: the stackup of the third
argument, USB and DDMI pair widths for the new stackup, the two In2 keep-outs under U1/U2 replaced
by one GND fill (In3 is 0.109 mm from In2 on this stackup, so In2 is its reference plane), the
project rules, a zone fill and KiCad's DRC report (drc.rpt).
"""
import json, os, re, sys

MARS = "--routed" in sys.argv          # SRC already has the DDR3 re-routed for this stackup (mars output)
if "--routed" not in sys.argv and "--hand" not in sys.argv:
    sys.exit(__doc__)
SRC, PRO, STACK, OUT = [a for a in sys.argv[1:] if not a.startswith("--")][:4]
GND_IN2 = [(126.225, 116.55), (160.5, 116.55), (160.5, 134.0), (126.225, 134.0)]   # FPGA + DDR3 area
os.makedirs(OUT, exist_ok=True)
s = open(SRC).read()

# stackup block from a board that already carries the JLC06161H-3313 stackup
def block(text, key):
    i = text.index("(" + key)
    d, k = 0, i
    while True:
        d += text[k] == "("; d -= text[k] == ")"
        k += 1
        if d == 0:
            return i, k
a, b = block(s, "stackup"); c, d = block(open(STACK).read(), "stackup")
s = s[:a] + open(STACK).read()[c:d] + s[b:]
s = re.sub(r"\(general\s*\(thickness [\d.]+\)", "(general\n    (thickness 1.6)", s, count=1)

nets = dict((int(n), nm) for n, nm in re.findall(r'^\s*\(net (\d+) "([^"]*)"\)', s, re.M))
ddr = lambda n: n.startswith("/DRAM_") and not re.search("VDD|VREF|VTT|ZQ", n)
count = {}

def width_for(net, layer, w):
    if ddr(net) and MARS:
        # routed at JLC widths already; In3 has its own width for the same impedance
        return 0.1153 if layer.startswith("In") and abs(w - 0.1267) < 1e-4 and not re.search(r"_[PN]$", net) else None
    if ddr(net):
        if re.search(r"_[PN]$", net):
            return 0.125            # pitch stays 0.275: 0.125/0.15 is the same impedance as JLC's 0.1113/0.125
        return 0.1153 if layer.startswith("In") else 0.1267
    if re.match(r"/USB\d_(CONN_)?D[PN]$", net) and abs(w - 0.1798) < 1e-4:
        return 0.1545               # pitch stays 0.33: as JLC's 0.1283/0.125 (90 ohm)
    if re.match(r"/DVIC?_(CK|D\d)_[PN]$", net) and abs(w - 0.14622) < 1e-4:
        return 0.1191               # pitch stays 0.296: as JLC's 0.1080/0.15 (100 ohm)
    return None

def seg(m):
    line = m.group(0)
    net = nets.get(int(re.search(r"\(net (\d+)\)", line).group(1)), "")
    layer = re.search(r'\(layer "([^"]+)"\)', line).group(1)
    w = float(re.search(r"\(width ([\d.]+)\)", line).group(1))
    nw = width_for(net, layer, w)
    if nw is None:
        return line
    count[(w, nw)] = count.get((w, nw), 0) + 1
    return re.sub(r"\(width [\d.]+\)", "(width %g)" % nw, line)

# a segment or arc with its fields, written on one line (KiCad) or one field per line (mars)
s = re.sub(r"\((?:segment|arc)\s(?:[^()]|\([^()]*\))*\)", seg, s)
# one via per spot and net (a branch from a pad that already has a via)
seen, keep = set(), []
for line in s.split("\n"):
    m = re.match(r"\s*\(via \(at ([\d.-]+) ([\d.-]+)\).*\(net (\d+)\)", line)
    if m:
        k = (round(float(m.group(1)), 3), round(float(m.group(2)), 3), m.group(3))
        if k in seen:
            continue
        seen.add(k)
    keep.append(line)
s = "\n".join(keep)
nv = len(re.findall(r"^\s*\(via .*\(size 0\.4\) \(drill 0\.2\)", s, re.M))
s = re.sub(r"^(\s*\(via .*)\(size 0\.4\) \(drill 0\.2\)", r"\1(size 0.45) (drill 0.2)", s, flags=re.M)
out = os.path.join(OUT, "noir.kicad_pcb")
open(out, "w").write(s)
for k, v in sorted(count.items()):
    print("width %g -> %g: %d segments/arcs" % (k[0], k[1], v))
print("vias 0.4/0.2 -> 0.45/0.2: %d" % nv)

pro = json.load(open(PRO))
r = pro["board"]["design_settings"]["rules"]
r.update(min_track_width=0.09, min_clearance=0.09, min_via_diameter=0.45, min_hole_clearance=0.2,
         min_copper_edge_clearance=0.2, min_through_hole_diameter=0.2)
for nc in pro["net_settings"]["classes"]:
    nc["via_diameter"], nc["via_drill"] = 0.45, 0.2
    if nc["name"] == "DDR3":
        nc.update(clearance=0.12, track_width=0.1267, diff_pair_width=0.125, diff_pair_gap=0.15)
    if nc["name"] == "USB":
        nc.update(track_width=0.1545, diff_pair_width=0.1545, diff_pair_gap=0.1753)
    if nc["name"] == "DDMI":
        nc.update(track_width=0.1191, diff_pair_width=0.1191, diff_pair_gap=0.1771)
json.dump(pro, open(os.path.join(OUT, "noir.kicad_pro"), "w"), indent=2)

import pcbnew
b = pcbnew.LoadBoard(out)
gnd = b.FindNet("GND")
# In2 under U1/U2: the two keep-outs go; one GND fill over the whole DDR3 area instead (In3 is
# 0.109 mm from In2 on this stackup, so In2 is its reference plane). Power fills keep precedence.
for z in list(b.Zones()):
    if z.IsOnLayer(pcbnew.In2_Cu):
        if z.GetIsRuleArea():
            b.Remove(z)
        elif z.GetAssignedPriority() >= 2:
            z.SetAssignedPriority(z.GetAssignedPriority() + 1)
z = pcbnew.ZONE(b)
z.SetLayer(pcbnew.In2_Cu)
z.SetNet(gnd)
z.SetAssignedPriority(2)
pts = pcbnew.VECTOR_VECTOR2I()
for x_, y_ in GND_IN2:
    pts.append(pcbnew.VECTOR2I(pcbnew.FromMM(x_), pcbnew.FromMM(y_)))
z.AddPolygon(pts)
z.SetLocalClearance(pcbnew.FromMM(0.1)); z.SetMinThickness(pcbnew.FromMM(0.1))
z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
b.Add(z)
print("In2: keep-outs under U1/U2 replaced by one GND fill")
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(out, b)
pcbnew.WriteDRCReport(b, os.path.join(OUT, "drc.rpt"), pcbnew.EDA_UNITS_MILLIMETRES, True)
