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
| `hole_to_hole` | `0.25` | drill to drill |
| `hole_clearance` | `.kicad_pro` `min_hole_clearance`, else `0.25` | copper to a hole of another net |
| `via` | from net class | `{ size = 0.45, drill = 0.2 }` for every class |

## `[footprint.REF]`

| key | default | meaning |
|---|---|---|
| `via_in_pad` | `"no"` | `"no"`: vias stay off this footprint's pads. `"centre"`: a via may sit exactly in a pad's centre (BGA balls). `"any"`: no restriction. |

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
number of P and N pads, and the two pads of an end are the nearest ones. The
P pad must be on the same side of the pair at both ends, because mars does
not swap P and N.

## `[[group]]`

| key | meaning |
|---|---|
| `name` | label |
| `nets` | regexes matched against routing-object names (net names; a pair's base name, e.g. `/DQS0`) |
| `match_to` | optional reference (net or pair base name); default: the longest member |
| `tolerance` | ± window around the target |
| `offset` | target = reference length + offset |
| `tolerance_ps`, `offset_ps` | match **delay** instead of length. Each track counts at its layer's field-solved delay per mm, vias add their barrel delay, and package pin delays are included. Needs a stackup in the board. |

`match_to` may name a net or pair that the job does not route. Its existing
copper on the input board is then the reference.

Lengths are track lengths from pad to pad (arcs included, via barrels not
included). For a pair, the length is the mean of P and N.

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
- `A.intersectsCourtyard('REF')` and `insideCourtyard`, `intersectsFrontCourtyard`, `intersectsBackCourtyard`
- `A.inDiffPair('pattern')`
- `A.Type == 'Track'` (and `Via`, `Arc`, `Pad`)

`B.` terms are read like `A.` terms. Constraints read: `clearance`,
`track_width`, `diff_pair_gap`, `diff_pair_width`, `via_diameter`,
`hole_size`. Every other rule is listed by `mars info` as not used. KiCad's
DRC still applies it.
