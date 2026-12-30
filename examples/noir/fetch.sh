#!/bin/sh
# Get noir (CERN-OHL-P, github.com/machdyne/noir) at the commit this example was made with.
set -e
cd "$(dirname "$0")"
if [ ! -d noir ]; then
    git clone https://github.com/machdyne/noir noir
fi
git -C noir checkout -q dd30826b3abc40a135b90f8b4e599d6cb1db8cf9
mkdir -p work
cp noir/pcb/noir_v1/noir.kicad_pcb work/noir-v1.kicad_pcb
cp noir/pcb/noir_v1/noir.kicad_pro work/noir-v1.kicad_pro
echo "noir v1 board in work/noir-v1.kicad_pcb"
