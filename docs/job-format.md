# Job file reference

A job is a TOML file. Relative paths are relative to the job file. All
lengths are in millimetres.

## Top level

| key | default | meaning |
|---|---|---|
| `board` | required | input `.kicad_pcb` |
| `output` | `<board>-mars.kicad_pcb` | output board |
| `project` | `<board>.kicad_pro` | net classes and board-setup limits |
| `dru` | `<board>.kicad_dru` | custom rules (subset, see below) |
| `layers` | all copper layers | layers mars may route on, e.g. `["F.Cu", "In2.Cu", "B.Cu"]` |
| `grid` | `0.05` | routing grid pitch |
| `area` | board outline bounds | `[x0, y0, x1, y1]`: only this rectangle is routed |
| `clear_existing` | `true` | remove existing tracks and vias of the routed nets first |
| `iterations` | `60` | maximum negotiation iterations |
| `tune_passes` | `4` | length-matching passes (route, measure, add meanders, repeat) |
| `seed` | `1` | tie-breaking seed |
| `exclude_refs` | `[]` | regexes of footprint references whose pads are not terminals |
| `exclude_open` | `false` | `true`: pads on `exclude_refs` footprints are left for a later job, and this job's check does not report them as unconnected |
| `tune_mode` | `"plain"` | `"plain"`: route, then add meanders. `"inline"`: length windows are part of the negotiation (see *Lengths inside the negotiation*) |
| `length_clean` | `0` | with `"inline"`: settle mode. No length work until the board is conflict-free; then one object at a time has its length set and is held while the others make way for up to this many passes. A change is kept only if the board settles again with a better length score. `30` is a good value |
| `length_margin` | `0.0` | with `"inline"`: the router works to windows narrower by this fraction, so the finished copper still lands inside |
| `length_fill` | `0.0` | with `"inline"`: members may end the negotiation up to this many tolerances *below* their window; `mars tune` adds the rest as meanders afterwards. Nets that would have to detour by a few millimetres inside a crowded fan-out do it later, in free room, instead. `1.6` was used on a 101-net SO-DIMM interface (tolerance 25 ps; the board tuner adds up to about 60 ps per net) |
| `length_start` | `"start"` | with `"inline"`: `"settled"` completes the board without length windows first and brings them in afterwards |
| `repair_iterations` | `min(reroute_iterations, 40)` | passes for the reroutes after a failed split end or a pair defect. They are undone if they leave conflicts on a board that had none. `0`: no repairs |
| `reroute_iterations` | `25` | negotiation passes of each correction pass after the first run |
| `spacing_mode` | `"hard"` | `"soft"`: spacing rules between classes and groups are a cost, kept where there is room, not a keep-out |
| `reserve_vias` | `[]` | regexes of nets that a **later** job will route: a via site is kept free in each of their pads on footprints with `via_in_pad = "centre"`, and pairs keep out of the room a track needs to leave those pads |
| `reserve_margin` | `0.1` | extra radius (mm) kept free around each reserved via site |
| `pair_skew_max` | `0.5` | P/N skew (mm) a split end may leave; with `pair_escape = "stubs"`, the two stubs of a gate may differ by 0.7 × this |
| `gate_joint` | `true` | `pair_escape = "stubs"`: judge gates with both stubs laid together (one along its shortest way, the other around it), not by each ball's reach alone |
| `clearance_margin` | `0.0` | added to every clearance between routed objects on the grid. Rounded corners cut up to about 0.01 mm off a clearance that is met exactly (the stubs of a pair leave their gate at exactly the pair gap). Not for jobs with vias in BGA pads beside routed tracks: a track between two balls has no such margin to give |

## `[round]`

| key | default | meaning |
|---|---|---|
| `rmax` | `1.0` | largest fillet radius (a class can override it with its own `rmax`) |
| `rmin` | `0.02` | smallest inner radius of a pair's concentric arcs |
| `enabled` | `true` | `false` leaves single-ended corners octilinear. Pairs are always rounded, because their offset construction needs arcs. |

Every corner gets the largest radius up to `rmax` that keeps all clearances.
Each straight leg is shared by the two corners at its ends. If no radius
passes the clearance check, a 0.01 mm arc is used: it is within microns of
the corner the router placed, so no angled corner is ever left.

## `[defaults]`

| key | default | meaning |
|---|---|---|
| `edge_clearance` | `0.3` | copper to board edge |
| `hole_to_hole` | DRU via-to-via `hole_to_hole` rule, else `.kicad_pro` `min_hole_to_hole`, else `0.25` | drill to drill |
| `hole_clearance` | `.kicad_pro` `min_hole_clearance`, else `0.25` | copper to a hole of another net |
| `via_track_clearance` | DRU rule `A.Type == 'via' && B.Type == 'track'` (`clearance`), else none | via to track clearance where it is larger than the class clearance |
| `via_clearance` | none | copper clearance between two vias wherever they are. A `zones` rule does not go below it: a neck-down rule area usually covers the routing layers only, and a via is on every layer. The two vias of one pair keep the pair's own spacing |
| `via` | from net class | `{ size = 0.45, drill = 0.2 }` for every class |

## `[footprint.REF]`

| key | default | meaning |
|---|---|---|
| `via_in_pad` | `"no"` | `"no"`: vias stay off this footprint's pads. `"centre"`: a via may sit exactly in a pad's centre (BGA balls). `"any"`: no restriction. |
| `pair_escape` | `"split"` with `via_in_pad = "centre"`, else `"coupled"` | how a pair ends at this footprint. `"coupled"`: the pair arrives square to its two pads from their open side and fans in. `"split"`: the pair may arrive from any direction within about a ball pitch, and P and N each find their own way to their pad, one around the other's ball if needed. A split end does not fix which side P is on, so it also takes the place of a P/N swap. `"stubs"`: a coupled trunk between gates, P and N routed to the gates as single tracks afterwards (see *Pairs*). |

## `[class.NAME]`

A rule class is a set of nets routed with the same rules. Every net may be in
at most one class. Nets not in any class are not routed, but their copper is
an obstacle.

| key | meaning |
|---|---|
| `nets` | regex or list of regexes matched against full net names (`re.search`) |
| `netclass` | KiCad net class to take values from. The default is the class the first member net is assigned to by the `.kicad_pro` patterns. |
| `width`, `clearance` | override the net class / DRU values |
| `via` | `{ size, drill }` |
| `layers` | subset of the routing layers this class may use |
| `layer_cost` | `{ "In2.Cu" = 1.5 }`: cost factor per layer (1.0 = neutral) |
| `via_cost` | factor on the via cost (default 1.0; a via costs about 1.5 mm of track) |
| `rmax` | largest fillet radius for this class |
| `pair_suffix` | `["_P", "_N"]` makes this a pair class: nets are grouped into pairs by their base name |
| `gap` | pair gap (edge to edge); default from DRU `diff_pair_gap` or the net class |
| `pair_via_pitch` | centre distance of a pair's two vias (default: max(via + clearance, drill + hole_to_hole)) |
| `meander_gap` | edge gap between the legs of length-tuning meanders (default: max(clearance, 3 × width)). Legs closer than this couple to each other, so a meander adds less delay than its length. |
| `split_groups` | `true`: every length group gets its own subclass (`data/byte0`, ...), so spacing rules can tell groups apart |
| `spacing_same_group`, `spacing_other_group` | extra edge spacing within one group / between groups of this class (outside neck-down zones) |
| `zones` | `{ "courtyard:U1" = { width = 0.1, clearance = 0.1 } }`: rules inside a region |
| `layer_width` | `{ "In3.Cu" = 0.115 }`: `mars check` accepts this width on that layer (the same impedance needs another width on an inner layer). The router lays the class `width` everywhere; narrow the tracks of that layer afterwards, as `examples/noir/assemble.py` does |
| `complete` | `true`: the nets of this class are partly routed already. Their copper stays, and every pad the copper does not reach yet gets one object from the nearest pad that is connected (a termination resistor behind a memory ball, for example) |

Where each value comes from, first match wins:

1. The job.
2. The `.kicad_dru`. Only `opt` sets a width or a gap; a `min` width is a limit, not a routing width. Courtyard rules become zones.
3. The `.kicad_pro` net class.

### Zones

A zone key is either `courtyard:REF` or the name of a `[zone.NAME]` section:

```toml
[zone.fanout]
rect = [80, 60, 120, 75]        # or polygon = [[x, y], ...]
```

DRU rules whose condition names a courtyard, like
`A.NetClass == 'DATA' && A.intersectsCourtyard('U1')`, create the zone
`courtyard:U1` automatically, with the rule's `min` track width and clearance.

## Pairs

Pairs are declared through a class's `pair_suffix`. For each pair, mars
matches the P and N pads by footprint: each footprint must have the same
number of P and N pads, and the two pads of an end are the nearest ones. 
If P is on one side of the pair at one end and on the other side at the
other end, the pair needs at least one via: mars makes its last via a **swap
via**. The two vias then sit on the pair's centreline, one behind the other;
on the first layer P runs past the rear via to the front one, and on the
second layer N runs from the rear via past the front one. Both tracks make the
same detour, so the swap adds no skew. The core keeps the run into and out of
every pair via straight for long enough to make any of them a swap via.

At a footprint with `pair_escape = "split"` (the default at BGA footprints
with `via_in_pad = "centre"`), the pair may end anywhere on a ring around its
two pads, and P and N each find their own way to their pad. The core only
accepts arrivals from which the two fans, taken straight, cross neither each
other nor the other track, and whose estimated P/N skew (the fans plus the
pair's concentric corners) stays within `pair_skew_max`. If the emitter still
finds no legal fan, that arrival is withdrawn and the pair is routed again.

At a footprint with `pair_escape = "stubs"`, the pair is routed as a coupled **trunk** between
two **gates**, and P and N are routed from their pads to the gate afterwards as single tracks
(the stubs). This is for BGAs where a pair's balls are not side by side, or sit deep in the
field. Gates are cells near the pads where the pair fits side by side and both stubs, laid
together, come out short and about equal. Afterwards the shorter track of each pair gets small
bumps until the P/N skew is inside `pair_skew_limit`. When the pair is in a length group with
`tune_mode = "inline"`, the trunks are routed again (up to 12 rounds) with the measured stubs
counted, and the best round is kept: fewest clearance and skew faults first, then closest to the
targets.

`mars deskew JOB BOARD -o OUT --limit 0.1` evens out the pairs of any routed board the same
way. A pair net that goes on beyond the pair's pads (to a termination) is measured and bumped
only between those pads.

### Pair ends across footprints

When the P and N pads of a pair do not match footprint by footprint (a 49.9 ohm termination
on each line, 33 ohm series resistors in two footprints, the two D+ and two D- pins of a USB-C
receptacle), mars groups them by place: pads within `pair_end_reach` of each other, chained,
make one end (the reach is closed in until there are exactly two ends). At each end the
**main** P/N pads are a P and an N pad with no other pad between them (two termination
resistors side by side, neighbouring pins), oriented like the other end, so that the pair runs
without crossing P and N; the other pads there are **taps**.

- The pair is routed coupled to the main pads. Once it is placed, each tap is reached from the
  main pad of its net by a single track (P's taps from P's pad, N's from N's), routed with
  the pair's width and its gap as clearance, on any layer of the job (so at USB-C one tap can
  hop the other).
- Where no P/N pair at an end is free of other pads between them (RJ45 RD+ on pin 3 and RD-
  on pin 6), or the footprint has `pair_escape = "stubs"`, the pair ends at a gate instead and
  P and N reach their pins and the taps with stubs. The gate is chosen by the longest stub,
  taps included, and is kept clear of all the pair's pads; P/N skew is evened out afterwards
  (bumps), so the gate does not have to balance the stubs.

Ends whose P and N pads match by footprint are routed as before.

| top-level key | default | meaning |
|---|---|---|
| `pair_end_reach` | `5.0` | pads of a pair within this distance (mm), chained, make one end, when P and N do not match by footprint |
| `pair_ends_loose` | `false` | `true`: no balance is asked of any pair end's gate (the two stubs may differ; they are evened out on the trunk afterwards). Without it this holds only for ends grouped by place. 0.3.1 did it for every end, which left the stubs of BGA ends millimetres apart |
| `pair_skew_max` | `0.5` | P/N skew (mm) a split end may leave, estimated in the core |
| `pair_skew_limit` | `1.0` | skew above which the de-skew step after `"stubs"` pairs adds bumps to the shorter track |

## `[[group]]`

| key | meaning |
|---|---|
| `name` | label |
| `nets` | regexes matched against routing-object names (net names; a pair's base name, e.g. `/DQS0`) |
| `match_to` | optional reference (net or pair base name); default: the longest member. A reference this job does not route is measured on the board's existing copper |
| `between` | `["^U1$", "^U2$"]`: a reference with more than two pads (a clock that goes on to its termination) is measured on the copper between its pads on these two footprints |
| `target`, `target_ps` | a fixed target (mm, or ps for a delay group) instead of a reference, e.g. to route a bus to lengths that a pair routed separately is tuned to afterwards |
| `tolerance` | ± window around the target |
| `offset` | target = reference length + offset |
| `tolerance_ps`, `offset_ps` | match **delay** instead of length. Each track counts at its layer's field-solved delay per mm, vias add their barrel delay, and package pin delays are included. Needs a stackup in the board. |

`match_to` may name a net or pair that the job does not route. Its existing
copper on the input board is then the reference.

Lengths are track lengths from pad to pad (arcs included, via barrels not
included). For a pair, the length is the mean of P and N.

## Lengths inside the negotiation

With `tune_mode = "inline"` the length windows shape the routes while they are negotiated:

- **Budget.** Way beyond the top of an object's window costs like crossing another object. An
  object at its limit stays in conflict, and the objects with room are the ones that move.
- **Floor.** Arriving below the bottom of the window costs the same way, so a short object takes
  a longer way (another layer, the far side of a pad) while the board is still moving. An object
  whose shortest possible way is below its window gets one detour disc on the middle of that way,
  sized on the empty board: all layers (go round), or the pads' layer only (go under).
- **Growing weight.** Each pass an object ends outside its window, its length weighs more, as
  history does for contested cells. An object that is stuck in conflict over it gives up.
- **Settle mode** (`length_clean`): see the top-level table. On each settled state every
  single-ended object is also routed again with everything else fixed and kept if shorter.
- **Correction passes** (`tune_passes`): the finished copper is measured (arcs, fan-outs, vias)
  and the differences are fed back to the router.

`mars route JOB --seeds N --parallel K` routes with N seeds and keeps the best board by the job's
own checks; it stops starting new seeds once one passes. On a tight board not every seed meets
every window.

## `[[spacing]]`

Extra edge-to-edge spacing between routed classes, for crosstalk. It applies
outside neck-down zones; inside them the zone clearance rules.

```toml
[[spacing]]
between = ["data", "addr"]      # class or subclass names ("data/byte0")
gap = 0.3
```

Pick the numbers from `mars si JOB`. It prints NEXT and FEXT against gap for
each layer, from the field solver.

## `[si]`

Signal-integrity settings, used by delay-based groups, `mars check`, `mars si`
and `mars stitch`.

| key | default | meaning |
|---|---|---|
| `planes` | auto: non-routing layers whose zones cover ≥ 30 % of the board | reference-plane copper layers |
| `rise_time_ps` | `300` | edge rate for crosstalk |
| `driver_ohm` | `40` | driver impedance. Within one length group, all lines are driven from the same end at the same time, so only the part of the near-end crosstalk that reflects off the driver reaches the receiver. |
| `xtalk_max` | `0.05` | crosstalk budget per victim (fraction of the swing), summed over aggressors |
| `same_driver` | none | list of lists of net patterns: nets that are always driven from the same end, although they are not in one length group (address, command and control lines from a memory controller). Near-end crosstalk between them is counted as within a length group: only the part the driver reflects. Do not list nets whose direction changes independently |
| `stitch_distance` | `1.0` | a layer change between two planes of the same net needs a via of that net within this distance |
| `cap_distance` | 3 × `stitch_distance` | a layer change between planes of different nets needs a decoupling capacitor between them within this distance |
| `stitch_clearance` | `0.15` | clearance used by `mars stitch` to other nets' copper (a routed class's own clearance applies if larger) |
| `via_delay_ps` | from geometry | fixed delay per via instead of the barrel estimate |
| `pin_delays` | none | `{ U1 = "u1.csv" }`: package delay per pin, added to the net's delay. Accepts Vivado's package-pin CSV (the `Min/Max Trace Delay (ps)` columns are averaged) or a plain `pin,delay_ps` file. |

The stackup comes from the board file (KiCad's Board Setup › Physical
Stackup): thicknesses, εr and solder mask.

## `[[keepout]]`

```toml
[[keepout]]
rect = [40, 20, 45, 30]
layers = ["F.Cu"]      # default: all routing layers
tracks = true
vias = true
```

Rule areas drawn in KiCad, that is zones with `(keepout ...)`, are respected
too.

## DRU support

These condition terms are understood. They can be joined with `&&`, and a
single `||` group of `inDiffPair` terms is also allowed:

- `A.NetClass == 'x'`, `A.NetName == 'x'`
- `A.Type == 'via' && B.Type == 'track'` (clearance) and `A.Type == 'via' && B.Type == 'via'` (hole_to_hole), alone: board-wide via rules
- `A.intersectsCourtyard('REF')` and `insideCourtyard`, `intersectsFrontCourtyard`, `intersectsBackCourtyard`
- `A.inDiffPair('pattern')`
- `A.Type` and `B.Type` only in the two board-wide via rules above; elsewhere the rule is listed as not used

`B.` terms are read like `A.` terms. Constraints read: `clearance`,
`track_width`, `diff_pair_gap`, `diff_pair_width`, `via_diameter`,
`hole_size`. Every other rule is listed by `mars info` as not used. KiCad's
DRC still applies it.
