# How mars works

```
job.toml + board ──► prep (Python) ──► marscore route (C) ──► emit + arcs (Python)
                                            ▲                       │
                                            └── marscore tune ◄─────┘  (length passes)
                                                                    ▼
                                                     output board ──► mars check / KiCad DRC
```

## 1. Preparation (`mars/prep.py`)

The routing area is sampled on a square grid (default 0.05 mm). For every
routing layer, plus one "any copper" layer for vias and one "holes" layer,
mars stores a **two-owner distance field**:

- `d1`: the distance to the nearest copper;
- `o1`: the owner of that copper;
- `d2`: the distance to the nearest copper owned by anyone else.

A routing object `n` sees `d1` when `o1 != n` and `d2` otherwise. One field
therefore serves every net and every clearance value: a track of half-width
`w/2` and clearance `c` fits at a cell when the distance it sees is at least
`w/2 + c`.

Owners are routing-object ids. The P and N nets of a pair share the pair's
id, so the pair centreline can sit between its own pads.

Also written:

- the distance to the board edge;
- a no-go mask per layer, plus one for vias;
- a zone map (neck-down regions);
- the rule classes per zone;
- the terminals of every object: the pad cells for a single net, the launch
  cells for a pair end.

## 2. Routing (`core/marscore.c`, `route`)

PathFinder-style negotiated congestion:

1. Objects are routed one at a time with A* on an 8-connected grid, with
   through vias between any routing layers. Pairs go first, then single nets
   by span.
2. Static legality (the distance field, edge, no-go, layer mask) is hard.
   Contact with other routed objects is soft: each object stamps keep-out
   disks into per-class occupancy maps. Disk radius = both half-widths plus
   the larger clearance, or the via radius, or the hole clearance; it depends
   on the zone. Cells under other objects cost `1 + pres * count`.
3. After each iteration, every cell still in conflict gets more history
   cost, and `pres` grows by 1.35×. Only objects in conflict are rerouted.
   The loop stops when nothing conflicts.
4. Each routed piece is **pulled tight**: octilinear shortcuts replace
   staircases wherever the cells are legal and free.

### Pairs

A pair is routed as one object: its centreline, with half-width
`(width + gap)/2 + width/2`.

- **Vias.** A pair via is one "fat via" covering two vias `pair_via_pitch`
  apart. The centreline must run straight for a via radius before and after
  it, so the emitter can set the two vias square to the run.
- **Ends.** A pair end is a *launch point* in front of its two pads, on the
  open side (the side with fewer other pads nearby). The last step may not
  turn more than 90° away from the pads' normal.
- **Orientation.** P must lie on the same side at both ends. mars does not
  swap P and N.
- **Shape.** The centreline may not double back on itself (no step against
  any of the last few).
- **Via-in-pad ends.** If the pads are BGA balls with `via_in_pad = "centre"`,
  a pair end may be reached on another layer. The two ball vias are then
  stamped as well.
- **Fan-in.** The stubs from the launch point to the pads are stamped, so
  other nets keep clear of them.

## 3. Emission and arcs (`mars/emit.py`)

All routed objects first go into a copper index in their straight form. Each
object is then finished in turn against the current state of the others.

- **Single nets.** The cell path becomes an octilinear polyline per layer.
  Every corner is filleted with the largest radius that the legs allow (each
  leg shared by its two corners) and that keeps every clearance: other
  copper, edge, holes, zone rules. The radius shrinks by 0.7× until it fits.
  The last resort is a 0.01 mm arc, which is within microns of the routed
  corner.
- **Pairs.**
  1. The centreline is extended at both ends back to the pads' edge, along
     the pads' normal.
  2. The centreline is filleted. A radius `R` is accepted only if both
     offset arcs `R ± (width+gap)/2` keep clearance.
  3. The rounded centreline is offset to P and N. The two tracks turn on
     **concentric arcs**, so the gap stays exactly constant through bends
     and the P/N length difference only comes from the net turning angle.
  4. The ends fan in to the pad centres. At pair vias the tracks step out to
     the two via centres, set perpendicular to the run.
  5. These joints are filleted per track.
- **Vias** are placed at layer changes; pair vias as a pair.

The output is KiCad `segment`, `arc` and `via` items. They are written with
`tstamp` (KiCad 7 files) or `uuid` (KiCad 8 and later).

## 4. Length matching (`marscore tune`)

After emission, lengths are measured on the real geometry, arcs included.
Each group's target and window are fixed once from these first lengths:

- the target is the reference length, or the longest member if there is no
  reference;
- if a member is longer than the reference allows, the target moves up and
  the reference is lengthened as well.

Members below their window are sent to the core with a minimum and a maximum
length to add. The core inserts **accordion meanders** on straight runs (of
pairs as well, on any octilinear run):

- tooth spacing is one track pitch;
- the tooth height is chosen to fit the need;
- every tooth cell must be legal, free of other objects, and clear of the
  object's own path.

Fillets on the new meander corners cost some length, so mars emits, measures
and repeats, up to `tune_passes` times.

## 4a. Lengths inside the negotiation (`tune_mode = "inline"`)

Between two BGAs there is often no room for meanders, and a net's length is
decided by which way it goes. With inline lengths the windows are part of the
search:

- **Budget and floor.** The search carries the length so far. Way beyond the
  top of the object's window, and arriving below its bottom, cost as much as
  crossing another object. The weight grows each pass the object ends outside
  its window, so a length problem that persists wins over history in the end.
- **Criticality.** Before the first pass every object is routed alone. An
  object with little room between its shortest way and the top of its window
  gets a higher weight on length; one whose shortest way is below its window
  gets a detour disc at the middle of that way, sized to make up the
  difference: on all layers (go round) or on the pads' layer only (go under).
- **Settle mode** (`length_clean`). Changing lengths while the board is still
  in conflict keeps the negotiation from settling. In settle mode the board is
  first routed for completion alone. From each conflict-free state one object
  has its length set and is held; the others get up to `length_clean` passes
  to make way. The trial is kept if the board is conflict-free again and the
  length score is better, otherwise the earlier state is restored.
- **Stall breaker.** When the same few objects stay in conflict for many
  passes, everything near them is taken up and routed again with the stuck
  objects first. An object that still cannot have both its window and a free
  way stops insisting on its window.
- **Polish.** On each settled state every single-ended object is routed once
  more with all others fixed, and kept if it is shorter.
- **Measured feedback.** Lengths in the core are grid lengths. After emission
  the copper is measured (fillets, fan-outs, vias, stubs of pairs) and the
  differences go back to the core for `tune_passes` correction passes.

## 4b. Pairs as trunk and stubs (`pair_escape = "stubs"`)

Where a pair's two balls are not neighbours, or lie deep in a BGA field, the
pair cannot start at its pads. mars looks for **gates**: cells near the pads
where the pair fits side by side. For each candidate, both stubs are laid
together on the empty board (one on its shortest way, the other around it, in
both orders). A gate is kept if both stubs exist and are nearly equal, and
gates are ranked by the longer stub. The coupled trunk is routed between the
kept gates, then P and N are routed from the pads to the chosen gate as single
tracks, and `deskew` adds small bumps to the shorter track.

Judging each ball's reach to a gate on its own was not enough: the first stub
often takes the only short way, and the second then needs three times the
length. Laying both is what made the pair stage repeatable on noir.

## Experimental

These exist in the code, are not covered by the tests, and may change or go:
`mars finish`, the group option `bundle`, `tune_mode = "straighten"`, and the
`MARS_*` environment variables read by the core (weights and switches used
while developing the length negotiation).

## 5. Signal integrity (`mars/fieldsolve.py`, `mars/si.py`, `mars/stitch.py`)

**Field solver.**
- The cross-section between the nearest reference planes above and below a
  layer is meshed with a graded rectilinear grid. Solder mask and air are
  included for outer layers.
- Laplace's equation is solved by finite volumes, giving the Maxwell
  capacitance matrix with the real dielectrics (C) and in vacuum (C0).
- From these: L = C0⁻¹/c², impedance √(L/C), delay √(LC), odd/even
  impedances, the backward coefficient kb = (Lm/L + Cm/C)/4 and the forward
  coefficient kf = (Cm/C − Lm/L)/(2v).
- Validated against standard microstrip and stripline formulas (within about
  3 %).

**Delay.** A net's delay is the sum of:
- each track's length × the delay per mm of its layer and width;
- each via's barrel delay between the layers it joins;
- the package delay of the pins at its ends.

Delay groups are tuned in ps. The core converts the remaining need into
meander height per layer, using `delay.txt`.

**Crosstalk at the receiver**, summed over aggressors:
- FEXT = |kf| · coupled length / t_rise.
- NEXT = kb · min(1, L / L_sat), where L_sat = t_rise / (2 t_d).
- Inside a length group, all lines are driven together from one end. Their
  NEXT goes back to the drivers, so only |Γ_driver| · NEXT reaches the
  receiver.

**Spacing rules.**
- They enter the router as extra keep-out between classes: the disk radius is
  the larger of the clearance and the spacing rule, outside zones.
- The emitter honours them when it fillets corners.
- Classes with `split_groups` get one subclass per length group, so spacing
  between groups can differ from spacing within a group.

**Return paths.**
- The board's zone fills give the reference copper.
- Each track's band (width + 2h on each side) must lie on one net of its
  reference plane. Otherwise it is flagged as a void or a split crossing.
- Each via that changes reference plane needs either a via of the common net
  nearby, or a capacitor between the two nets.
- `mars stitch` places both, with a clearance check against all copper on
  every layer they touch. Capacitors are placed greedily, each covering as
  many changes as it can.

## 6. Checks (`mars/check.py`)

`mars check` does not use the grid. It loads the output board and measures:

- **connectivity:** union-find over touching copper of each net;
- **clearance:** shapely distances with the job's rules, plus P/N at the
  pair gap, copper to holes and copper to the edge;
- **widths;**
- **angled corners:** two straight segments of a net meeting at more than 1°
  with no via there;
- **lengths:** group windows and P/N skew;
- **pair coupling:** parallel segments at the pitch and concentric arcs
  count as coupled.

`python3 -m mars.kicad_drc BOARD REGEX` runs KiCad's DRC: `kicad-cli pcb drc`
on KiCad 8+, `pcbnew` on KiCad 7.

## File formats between the stages

| file | content |
|---|---|
| `grid.txt` | `NX NY NL RES X0 Y0 NZONES` |
| `d1.bin`, `d2.bin` | uint16 µm, `[NL + 2][NY][NX]` (routing layers, any copper, holes) |
| `o1.bin` | int32 owner, same shape |
| `edge.bin` | uint16 µm to the board edge (0 outside) |
| `nogo.bin` | uint8 per cell: bit *l* = no track on layer *l*, bit 7 = no via |
| `zone.bin` | uint8 zone index per cell |
| `classes.txt` | per class: pair flag, layer mask, via radius / drill radius (fat for pairs), single via radius / drill, via cost, half-width, layer costs, then half-width and clearance per zone |
| `nets.txt` | per object: id, class, terminals. Each terminal has: direct layer mask, via-in-pad layer mask, P-pad cell, midpoint cell, cells, via positions |
| `paths.txt` | per object: id, ok, number of cells, implicit end vias, then `layer x y` per cell (`-9` separates pieces) |
| `targets.txt` | `id min_add max_add` for the tune phase |
