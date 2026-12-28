# mars

mars is an auto-router for KiCad boards. It routes the nets you choose
(typically a memory bus or a parallel interface), matches their lengths in
groups, routes differential pairs as truly coupled pairs, and finishes every
corner with a tangent arc. The result is written back into the `.kicad_pcb`.

![demo](docs/img/demo.png)

*The synthetic demo board: a 1.0 mm BGA wired to a connector. There are 16 data
nets in two length groups (±2 mm, each matched to its strobe) and 3 coupled pairs.
Every corner is an arc. Red is F.Cu, yellow In2.Cu, blue B.Cu.*

## What it does

- **Negotiated-congestion routing** (PathFinder) on an octilinear grid with
  through vias. Several rule classes can be routed together, each with its own
  width, clearance, via and allowed layers.
- **Rules from KiCad.** Net classes come from the `.kicad_pro`, and the
  `.kicad_dru` rules that mars can evaluate are used too: neck-downs inside a
  courtyard, pair gaps, clearances. The job file can override any of them.
- **Neck-down zones.** For example, 0.10 mm tracks inside a BGA courtyard and
  0.15 mm outside it.
- **Differential pairs routed as one object.** The pair's centreline is routed,
  then filleted, then offset to P and N. Both tracks therefore turn on concentric
  arcs and keep exactly the pair gap round every bend.
  - Pair vias are entered and left straight.
  - The pairs fan out square to their pads.
  - BGA balls can take vias in the ball centre.
- **Length matching.** Accordion meanders bring each group within its tolerance
  of a reference, such as a strobe pair, or of the longest member. If a member is
  longer than its reference allows, the reference is lengthened instead.
- **Arcs everywhere.** Every corner of a routed track gets the largest tangent
  arc that keeps the DRC clearances, up to the class's `rmax`.
- **Signal integrity, not just completion:**
  - A built-in 2D field solver reads the board's stackup. From it, `mars si`
    shows impedance, delay per mm and crosstalk against spacing for each layer.
  - Length groups can match **delay in ps**: per-layer velocity, via barrels
    and FPGA package pin delays (Vivado CSV) are all counted.
  - Spacing rules between classes and between length groups control
    crosstalk. Meander legs keep their own gap.
  - `mars check` estimates crosstalk at each receiver: far-end crosstalk, plus
    the near-end crosstalk that reaches it.
  - `mars check` also checks return paths: plane voids and split crossings
    under the routes, and missing return vias or decoupling capacitors where a
    signal changes reference plane.
  - `mars stitch` places those return vias and capacitors.
- **Independent check.** `mars check` measures the real copper with shapely. It
  covers connectivity, clearance (including copper-to-hole), widths, angled
  corners, group lengths, P/N skew and pair coupling. `mars.kicad_drc` runs
  KiCad's own DRC on the result.

## Quick start

```sh
make                      # builds core/marscore (needs a C compiler)
pip install numpy shapely matplotlib pytest
python3 examples/gen_demo.py          # writes examples/demo/demo.kicad_{pcb,pro,dru}
python3 -m mars route examples/demo.toml
python3 -m mars check examples/demo.toml
make test
```

`mars route` prints a summary and the check report. It exits non-zero if
anything is unrouted or a check fails.

Other commands, which also work on boards routed by hand or by another tool:

```sh
python3 -m mars si JOB                     # impedance, delay/mm, NEXT/FEXT vs spacing per layer
python3 -m mars tune JOB BOARD -o OUT      # add meanders until every length/delay group fits
python3 -m mars stitch JOB BOARD -o OUT    # return vias and decoupling caps at layer changes
python3 -m mars check JOB BOARD            # DRC-style, length, crosstalk and return-path report
```

## A job file

```toml
board  = "demo/demo.kicad_pcb"
output = "demo/demo-routed.kicad_pcb"
layers = ["F.Cu", "In2.Cu", "B.Cu"]   # layers mars may route on
grid   = 0.05                          # mm

[footprint.U1]
via_in_pad = "centre"                  # BGA: vias only in the ball centre

[class.data]
nets = ['^/D\d+$']                     # regular expressions on net names
clearance = 0.15                       # anything not given comes from KiCad

[class.pairs]
nets = ['^/DQS\d+_[PN]$', '^/CK_[PN]$']
pair_suffix = ["_P", "_N"]
layers = ["F.Cu", "B.Cu"]

[[group]]
name = "byte0"
nets = ['^/D[0-7]$']
match_to = "/DQS0"                     # a pair is named by its base name
tolerance = 2.0                        # ± mm
```

The full reference is in [docs/job-format.md](docs/job-format.md), and the
algorithm is described in [docs/design.md](docs/design.md). `mars info JOB`
shows the rules a job resolves to: the values it takes from KiCad, the zones,
and any DRU rules it could not use.

## Requirements

- Python 3.11 or later, numpy, shapely 2.x (matplotlib for `mars.render`).
- A C compiler for the core. If `core/marscore` is missing, mars builds it on
  first use with `cc`.
- KiCad 7, 8 or 9 board files. mars writes the board back in the same format
  version it read.

## Limitations (v0.1)

- **Grid router.** Memory grows with the routing area divided by the grid
  squared, times the number of routing layers. The demo (70 × 60 mm, 0.05 mm
  grid, 3 layers) peaks at about 110 MB in the core. Use `area = [...]` to route
  only part of a board.
- **No P/N swaps.** A pair must keep P on the same side at both ends. mars
  warns when the pads make that impossible.
- **No split pair escapes.** A pair stays one coupled object up to a launch
  point in front of its pads. Fine-pitch connector or BGA fields where P and N
  must thread separately between other pads, such as SO-DIMM sockets, cannot be
  routed yet. Route those pairs another way and keep them as fixed references;
  `mars tune` can still tune them.
- **`mars stitch` places capacitors without a schematic.** Add the parts to
  your schematic afterwards; the board footprints are named `CS1`, `CS2`, and so on.
- **Through vias only.** No blind, buried or micro vias.
- **Copper zones are not obstacles.** Pours of other nets are expected to be
  refilled after routing. Keep-out rule areas are respected.
- **Only a subset of DRU conditions is understood:**
  - `A.NetClass == 'x'`, `A.NetName == 'x'`
  - `A.intersectsCourtyard('REF')` and its variants
  - `A.inDiffPair('pattern')`
  - `A.Type == 'Track'`

  Other rules are listed by `mars info` and left to KiCad's DRC.
- **KiCad 7's diff-pair coupling check is not reliable here.** On the demo it
  reports most of each pair as uncoupled, even straight runs that are exactly
  parallel at the gap. `mars check` measures coupling with current KiCad's
  semantics, where concentric arcs count as coupled. Please confirm pairs with
  KiCad 8 or 9.
- **The SI models are design aids, not sign-off:**
  - lossless quasi-TEM field solver;
  - crosstalk summed as a worst case;
  - a fixed edge rate.

  Simulate critical buses with IBIS models before fabrication.
- **Tested on synthetic boards.** The tests and demo boards are synthetic; mars
  has not been tried on many real designs yet. KiCad's DRC remains the referee.

## Layout

```
core/marscore.c     the C routing core (route and tune phases)
mars/               Python: KiCad I/O, rules, grid preparation, emission and
                    arc finishing, checks, CLI
examples/           demo board generator and job
tests/              unit tests and an end-to-end route + check (+ KiCad DRC if available)
docs/               design notes and job file reference
```

## License

The contents of this repo are released under the [BSD Zero Clause License (0BSD)](LICENSE.md).

This project makes use of LLMs for code and documentation.
