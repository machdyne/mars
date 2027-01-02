# noir: a DDR3 interface between two BGAs

[noir](https://github.com/machdyne/noir) is an open-hardware FPGA board: an
ECP5 in a 256-ball BGA (U1) and a DDR3 memory in a 96-ball BGA (U2), both at
0.8 mm pitch, 50 DDR3 nets between them. It was routed by hand for a 6-layer
process that is no longer offered. This example routes the DDR3 again for
JLCPCB's standard 6-layer stackup JLC06161H-3313 and puts the result next to
the hand routing, moved to the same stackup.

The board is not part of this repository. `fetch.sh` clones it at a fixed
commit.

```sh
./run.sh                 # SEEDS=4 PAR=2 by default; one to two hours on two cores
```

## What the script does

| step | file | what happens |
|---|---|---|
| fetch | `fetch.sh` | clones noir, copies the v1 board to `work/` |
| prepare | `prepare.py` | JLC stackup, 0.45/0.2 mm vias, DDR3 routing removed |
| 1 | `1-pairs.toml` | CK, LDQS and UDQS as trunk and stubs, each to a delay target |
| 2 | `2-single-ended.toml` | 43 data and address nets and the CK termination, lengths inside the negotiation |
| de-skew | `mars deskew` | small bumps on the shorter track of each pair |
| assemble | `assemble.py` | In3 width, USB and DDMI widths, GND fill on In2 under the DDR3, zone fill, KiCad DRC |
| check | `check.toml`, `check-hand.toml` | the same checks on the mars board and on the hand routing |

`assemble.py` needs KiCad's `pcbnew` Python module (KiCad 7). It is not part
of mars. Everything before it runs without KiCad.

## The rules

- Layers: F.Cu, In3.Cu and B.Cu carry signals. In1 and In4 are ground. On this
  stackup In3 is 0.109 mm from In2, so In2 becomes ground under the DDR3 area.
- Widths from JLCPCB's impedance calculator: 0.1267 mm single-ended on F and B,
  0.1153 mm on In3, pairs 0.1113 mm with a 0.125 mm gap.
- Vias 0.45/0.2 mm, in the BGA balls where needed.
- Timing for 800 Mb/s: data within ±25 ps of its strobe, address and control
  within ±130 ps of CK. Delays count layer velocity and via barrels.

## Two things the job files do not tell you

**The strobe targets were found by trial.** Step 1 gives LDQS a target of
104 ps and UDQS 59 ps. Those numbers are the middle of where the data nets of
each byte land when they are routed. mars does not plan pairs and buses
together: the first attempt used 94 ps and 55 ps, and step 2 then left one or
two data nets a few picoseconds too long on every seed. UDQS cannot be made
much longer than 57 ps where it is: a target of 62 ps fails in step 1.

**Not every seed works.** Step 2 is tried with several seeds and the best
board is kept. `run.sh` exits with the check reports of both boards; read
them, and KiCad's `work/out/drc.rpt`, before trusting the result.

## Results

See [Hand routing and mars](../../README.md#hand-routing-and-mars) in the main
README for the numbers this example produced when 0.4.0 was released.

noir is licensed under CERN-OHL-P by its authors. The files in this directory
are part of mars (0BSD).
