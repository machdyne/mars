#!/bin/sh
# The whole noir example: fetch, prepare, route, de-skew, assemble, check. One to two hours on two cores (most of it in step 2).
set -e
cd "$(dirname "$0")"
MARS="python3 -m mars"
export PYTHONPATH="$(cd ../.. && pwd)${PYTHONPATH:+:$PYTHONPATH}"
SEEDS=${SEEDS:-4}
PAR=${PAR:-2}

./fetch.sh
python3 prepare.py work/noir-v1.kicad_pcb work/noir-noddr.kicad_pcb

# 1. the three pairs; 2. the single-ended nets and the CK termination. Each step tries a few
#    seeds and keeps the best board by the job's own checks.
$MARS route 1-pairs.toml --seeds "$SEEDS" --parallel "$PAR" --work work/seeds1
$MARS route 2-single-ended.toml --seeds "$SEEDS" --parallel "$PAR" --work work/seeds2 || true
$MARS deskew check.toml work/noir-ddr.kicad_pcb -o work/noir-ddr-deskewed.kicad_pcb

# board-wide changes, zone fill and KiCad DRC (needs KiCad's pcbnew module)
python3 assemble.py --routed work/noir-ddr-deskewed.kicad_pcb work/noir-v1.kicad_pro work/noir-noddr.kicad_pcb work/out
python3 assemble.py --hand   work/noir-v1.kicad_pcb           work/noir-v1.kicad_pro work/noir-noddr.kicad_pcb work/hand

# the reports: totals first, then every finding (work/*.txt); KiCad's own DRC is in work/*/drc.rpt
report() { $MARS check "$1" "$2" > "$3" || true; grep -E "^mars check|^  [a-z]|^[a-z ]+: [0-9]+$" "$3"; }
echo "== mars =="; report check.toml work/out/noir.kicad_pcb work/check-mars.txt
echo "== hand routing =="; report check-hand.toml work/hand/noir.kicad_pcb work/check-hand.txt
