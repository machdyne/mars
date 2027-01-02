# mars

mars is an auto-router for KiCad boards. It routes the nets you choose
(typically a memory bus or a parallel interface), matches their lengths in
groups, routes differential pairs as truly coupled pairs, and finishes every
corner with a tangent arc. The result is written back into the `.kicad_pcb`.

![demo](docs/img/demo.png)

*The synthetic demo board: a 1.0 mm BGA wired to a connector. There are 16 data
nets in two length groups (±2 mm, each matched to its strobe) and 3 coupled pairs.
Every corner is an arc. Red is F.Cu, yellow In2.Cu, blue B.Cu.*

mars is young. It has routed one real design so far: the DDR3 interface of
[noir](https://github.com/machdyne/noir), between two 0.8 mm BGAs. The result
passes the same checks as the board's hand routing, and the hand routing is
still the better board. See [Hand routing and mars](#hand-routing-and-mars).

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
  - Inside a BGA field, a pair can be a coupled trunk between two gates, with
    P and N routed from their balls to the gates as single tracks. The shorter
    track then gets small bumps (`mars deskew`).
- **Length matching.** Accordion meanders bring each group within its tolerance
  of a reference, such as a strobe pair, or of the longest member. If a member is
  longer than its reference allows, the reference is lengthened instead.
- **Lengths inside the negotiation.** Where there is no room for meanders, the
  length windows can shape the routes themselves: a net at the top of its
  window stays put and the others move, and a net that is too short takes a
  longer way or another layer.
- **Finishing partly routed nets,** such as the branch from a memory ball to a
  termination resistor.
- **Several seeds.** `mars route --seeds N` routes N times and keeps the best
  board by the job's own checks.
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

The demo is synthetic, small, and routes in about a minute. It is the place to
start reading: one job file, one board, every feature of the basic flow.

### A real board

[examples/noir](examples/noir) re-routes the DDR3 interface of noir (ECP5 in a
256-ball BGA, DDR3 in a 96-ball BGA, 50 nets) for JLCPCB's 6-layer stackup
JLC06161H-3313. The board is not in this repository. `run.sh` fetches it from
GitHub, removes its DDR3 routing, routes it in two jobs (the three pairs, then
the single-ended nets and the clock termination), and checks the result next
to the original hand routing moved to the same stackup.

```sh
cd examples/noir && ./run.sh          # needs git, and KiCad's pcbnew module for the last step
```

Other commands, which also work on boards routed by hand or by another tool:

```sh
python3 -m mars si JOB                     # impedance, delay/mm, NEXT/FEXT vs spacing per layer
python3 -m mars tune JOB BOARD -o OUT      # add meanders until every length/delay group fits
python3 -m mars deskew JOB BOARD -o OUT    # even out P and N of each pair with small bumps
python3 -m mars stitch JOB BOARD -o OUT    # return vias and decoupling caps at layer changes
python3 -m mars check JOB BOARD            # DRC-style, length, crosstalk and return-path report
```

## Using mars through an AI agent

mars has no GUI, and a job file takes some care to write. If you work with a
coding agent that can run commands, give it your KiCad project and paste this:

```text
Route nets on my KiCad board with mars (https://github.com/machdyne/mars).
Clone the repo and follow AGENTS.md in it.

Board: <path to the .kicad_pcb; the .kicad_pro and .kicad_dru are next to it>
Route: <which nets, between which parts, e.g. "the DDR3 nets between U1 and U2">
Fab and stackup: <e.g. JLCPCB 6-layer JLC06161H-3313>
Layers for these nets: <e.g. F.Cu, In3.Cu, B.Cu>
Widths and vias: <from the fab's impedance calculator; via size; vias in BGA pads yes/no>
Timing: <groups, what each is matched to, tolerance>

Work on a copy of the board. Before routing, ask me about anything above that
is missing. When done, show me a picture of the result, the mars check report
and KiCad's DRC result, and tell me plainly what did not pass.
```

[AGENTS.md](AGENTS.md) is the procedure the agent follows: what to ask, how to
write and verify the job, which options matter, what mars cannot do, and what
to report. The result is still yours to review in KiCad before you order
boards.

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

## Hand routing and mars

noir's DDR3 was routed by hand by its designer. `examples/noir` routes it again
with mars and runs the same checks on both boards, on the same stackup. These
are the numbers from the run made for the 0.4.0 release (seed 2 in both steps).
The 0.3.0 release run is kept for comparison.

| | hand routing | mars 0.4.0 | mars 0.3.0 |
|---|---|---|---|
| KiCad DRC, electrical items | 0 | 0 | 0 |
| data byte 0 to LDQS (limit ±25 ps) | 17.2 ps | 17.8 ps | 21.2 ps |
| data byte 1 to UDQS (limit ±25 ps) | 7.8 ps | 16.3 ps | 15.0 ps |
| address and control to CK (limit ±130 ps) | 70.3 ps | 99.2 ps | 100.3 ps |
| pair P/N skew | 0.12 mm | 0.28 mm | 0.28 mm |
| pair length not coupled, CK / LDQS / UDQS | 5.5 / 10.8 / 4.9 mm | 5.7 / 6.7 / 5.6 mm | 5.3 / 6.1 / 5.7 mm |
| worst crosstalk estimate (budget 5 %) | 3.3 % | 2.8 % | 1.6 % |
| track length over plane voids | 312 mm | 351 mm | 364 mm |
| layer changes without a return via | 65 | 71 | 67 |
| vias on the DDR3 nets | 72 | 92 | 93 |
| corners that are not arcs | 554 | 0 | 0 |
| run time | not applicable | about 1.5 hours on two cores | about 1.5 hours on two cores |

0.4.0 is not a better router for this board than 0.3.0: the numbers move with
the seed, and they are within that spread. What changed is that the pair step
no longer depends on luck (its first rounds used to be full of clearance
findings of a few microns at the gates), and that step 2 met every rule on
the second seed tried here. In the last three full runs made while preparing the
release, step 2 met every rule on one of the first three seeds each time;
other seeds left one or two nets a few ps outside, or did not settle.

**Where the hand routing is still better**

- **Timing margin.** Every length group sits closer to its reference. mars
  gets inside the windows and stops; a person keeps going.
- **Vias.** 72 against 93. mars changes layer whenever that is the cheapest
  way through, and does not go back to remove vias afterwards.
- **Reference planes.** Less track over plane voids, because fewer vias punch
  fewer holes in the planes and the person looked at the planes while routing.
- **P/N skew.** The hand-routed pairs are matched more closely. mars leaves
  0.28 mm on UDQS, where it found no room for a bump.
- **It works the first time.** Step 2 still needs a few seeds: some leave one
  or two data nets a few ps outside their window, or do not settle. The
  strobe targets in the job file were found by trial as well.

**Where mars is better**

- **Crosstalk.** A lower worst-case estimate, from spacing the nets out
  wherever there is room.
- **Corners.** Every corner is an arc.
- **LDQS coupling.** The pair is coupled over more of its length.
- **Rule changes.** Another stackup or another window is a new run, not a new layout.

Both boards pass the checks that decide whether the board can be built and
will work at 800 Mb/s. On every number that measures margin, the hand routing
is ahead except crosstalk. If the board were ours to order today, we would
order the hand-routed one.

## Limitations (v0.4)

- **Two real boards so far.** noir is the only public design mars has routed
  from start to finish. KiCad's DRC remains the referee.
- **SO-DIMM: routed, not finished.** mars grew out of routing a DDR3 SO-DIMM
  board (an FPGA with a 1.0 mm BGA, 101 single-ended nets and 10 pairs,
  six layers). 0.4 routes that interface from job files: the pairs in one
  job, the single-ended nets around them in a second, then `mars tune`. Every
  net is inside its window (data to strobe within 21 ps of a ±25 ps window)
  and KiCad's DRC finds no clearance error on those nets. Against the
  routing that was finished with board-specific steps, it has fewer vias (265
  against 287) and tighter lengths, but one net 0.1 points over the 5 %
  crosstalk budget and about twice as many layer changes without a return
  path next to them. The board is not public yet, so this cannot be checked
  from this repository.
- **Results depend on the seed.** On a tight board not every seed meets every
  length window. Use `--seeds`, and expect a real memory interface to take an
  hour or more.
- **The job file still needs an engineer.** Which layers, which targets for
  the strobes, which nets go first: mars does not plan these. On noir the
  strobe targets were found by routing the data nets once and reading where
  they landed.
- **Vias are not minimised.** mars changes layer more often than a person
  would.
- **Grid router.** Memory grows with the routing area divided by the grid
  squared, times the number of routing layers. The demo (70 × 60 mm, 0.05 mm
  grid, 3 layers) peaks at about 110 MB in the core. Use `area = [...]` to route
  only part of a board.
- **Pair ends:**
  - At a connector whose P and N pads are neighbours, the pair leaves them
    coupled, from their open side.
  - Where the pair has more pads at one end (terminations, USB-C's duplicate
    D+/D-), it ends coupled on two neighbouring ones and reaches the others with
    single tracks (taps). Where P and N are separated by other pads (RJ45 RD+/RD-
    on pins 3 and 6) and no neighbouring pair is near, it ends at a gate with
    stubs. See "Pair ends across footprints" in docs/job-format.md.
  - A pair with more than two ends (a bus with several receivers) cannot be
    routed as a pair.
  - At BGA footprints with vias in the balls, pair ends are split, or the pair
    is a trunk with stubs (`pair_escape`). The stubs are single tracks, a few
    millimetres each, and are not coupled.
  - Where P and N are on opposite sides at the two ends, the pair needs at least
    one via, which mars turns into a swap via.
- **Pairs and buses are not planned together.** Pairs are routed first, or in
  an earlier job, and take direct corridors. On a dense board those can block
  the channels a length-matched bus needs.
- **`mars stitch` places capacitors without a schematic.** Add the parts to
  your schematic afterwards; the board footprints are named `CS1`, `CS2`, and so on.
- **Through vias only.** No blind, buried or micro vias.
- **Copper zones are not obstacles.** Pours of other nets are expected to be
  refilled after routing. Keep-out rule areas are respected.
- **Only a subset of DRU conditions is understood:**
  - `A.NetClass == 'x'`, `A.NetName == 'x'`
  - `A.intersectsCourtyard('REF')` and its variants
  - `A.inDiffPair('pattern')`
  - `A.Type == 'via' && B.Type == 'track'` (clearance) and via-to-via `hole_to_hole`, as board-wide rules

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

## Layout

```
core/marscore.c     the C routing core (route and tune phases)
mars/               Python: KiCad I/O, rules, grid preparation, emission and
                    arc finishing, checks, CLI
examples/           demo board generator and job; examples/noir: a real board, fetched by script
tests/              unit tests and an end-to-end route + check (+ KiCad DRC if available)
docs/               design notes and job file reference
AGENTS.md           procedure for an AI agent asked to route a board with mars
```

## License

The contents of this repo are released under the [BSD Zero Clause License (0BSD)](LICENSE.md).

This project makes use of LLMs for code and documentation.
