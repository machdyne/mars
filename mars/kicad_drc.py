"""Run KiCad's own DRC on a board and summarise it for the routed nets.

Uses ``kicad-cli pcb drc`` (KiCad 8 and later) when available, otherwise
KiCad's ``pcbnew`` Python module (KiCad 7). The board's .kicad_pro and
.kicad_dru must sit next to it with the same base name.

    python3 -m mars.kicad_drc BOARD [NET_REGEX]
"""

import collections
import os
import re
import shutil
import subprocess
import sys
import tempfile


def run(board, report=None):
    report = report or tempfile.mktemp(suffix=".rpt")
    cli = shutil.which("kicad-cli")
    if cli:
        p = subprocess.run([cli, "pcb", "drc", "--schematic-parity", "-o", report, board],
                           capture_output=True, text=True)
        if p.returncode == 0 or os.path.exists(report):
            if os.path.exists(report):
                return open(report).read()
    import pcbnew   # KiCad 7: no 'pcb drc' in kicad-cli
    b = pcbnew.LoadBoard(board)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.WriteDRCReport(b, report, pcbnew.EDA_UNITS_MILLIMETRES, True)
    return open(report).read()


def summarise(text, nets=None):
    """Counter of (violation type, 'routed'|'other') and the routed items' text."""
    rx = re.compile(nets) if nets else None
    c = collections.Counter()
    items = []
    for it in re.split(r"\n(?=\[)", text):
        m = re.match(r"\[(\w+)\]", it)
        if not m:
            continue
        names = re.findall(r"\[([^\]]*)\]", it)[1:]
        hit = bool(rx and any(rx.search(n) for n in names))
        c[(m.group(1), "routed" if hit else "other")] += 1
        if hit:
            items.append(it.strip())
    return c, items


if __name__ == "__main__":
    t = run(sys.argv[1])
    c, items = summarise(t, sys.argv[2] if len(sys.argv) > 2 else None)
    for k, v in sorted(c.items(), key=lambda x: -x[1]):
        print(v, *k)
    for it in items:
        print(it)
