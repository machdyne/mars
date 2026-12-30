#!/usr/bin/env python3
"""Prepare noir v1 for re-routing on JLCPCB JLC06161H-3313.

    prepare.py work/noir-v1.kicad_pcb work/noir-noddr.kicad_pcb

Writes the board with JLC's stackup, all 0.4/0.2 mm vias enlarged to 0.45/0.2 mm (JLC's size
without surcharge), and the routing of the 50 DDR3 signal nets removed. Plain text edits on the
KiCad file; nothing else is touched.
"""
import os
import re
import sys

src, out = sys.argv[1:3]
here = os.path.dirname(os.path.abspath(__file__))
s = open(src).read()

DDR = re.compile(r"^/DRAM_(DQ\d+|[LU]DM|[LU]DQS_[PN]|CK_[PN]|A\d+|BA\d|RAS#|CAS#|WE#|CS#|CKE|ODT|RESET#)$")


def block(text, key):
    i = text.index("(" + key)
    d, k = 0, i
    while True:
        d += text[k] == "("
        d -= text[k] == ")"
        k += 1
        if d == 0:
            return i, k


a, b = block(s, "stackup")
s = s[:a] + open(os.path.join(here, "jlc06161h-3313.stackup")).read().strip() + s[b:]
s = re.sub(r"\(general\s*\(thickness [\d.]+\)", "(general\n    (thickness 1.6)", s, count=1)

nets = dict((int(n), nm) for n, nm in re.findall(r'^\s*\(net (\d+) "([^"]*)"\)', s, re.M))
ddr = {n for n, nm in nets.items() if DDR.match(nm)}
kept, removed, grown = [], 0, 0
for line in s.split("\n"):
    m = re.match(r"\s*\((segment|arc|via) .*\(net (\d+)\)", line)
    if m and int(m.group(2)) in ddr:
        removed += 1
        continue
    if m and m.group(1) == "via" and "(size 0.4) (drill 0.2)" in line:
        line = line.replace("(size 0.4) (drill 0.2)", "(size 0.45) (drill 0.2)")
        grown += 1
    kept.append(line)
open(out, "w").write("\n".join(kept))
print("%d DDR3 nets: %d tracks and vias removed; %d vias enlarged to 0.45/0.2 mm" % (len(ddr), removed, grown))
