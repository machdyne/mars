# Changelog

## 0.4.0

- **Live log and checkpoints.** The core's messages are passed on as they come and kept in
  `WORK/core.log`; every better state is saved to `WORK/checkpoint.txt`, and
  `mars route JOB --work DIR --from-checkpoint` goes on from it. Each pass reports its
  time and the number of cells searched.
- **Faster search.** The estimate of the way left was weighted 1.15; without a closed set,
  cells were then searched again and again. Weight 1.0: two to four times faster on a
  large board, and shorter routes. The static legality test is remembered per object.
- **An object without a route counts against a state** (as 2000 conflict cells), is tried
  again every five passes, and is reported in the final line. Before, a state that had
  lost an object could be taken as settled.
- **Repairs keep a settled board.** The reroutes after a failed split end or a pair defect
  are limited (`repair_iterations`, default 40; 0: none) and are undone if they do not
  settle.
- **Settle mode:** once a conflict-free state exists, short nets are no longer rerouted
  in bulk.
- **`length_start = "settled"`:** complete the board first, bring the length windows in
  afterwards.
- **`length_fill`:** members may finish the negotiation below their window by a set number
  of tolerances; `mars tune` fills the rest with meanders where there is room.
- **`via_clearance`** (`[defaults]`): copper clearance between two vias on every layer. A
  neck-down rule area in KiCad usually covers the routing layers only, so two vias at the
  zone's track clearance failed KiCad's DRC on the others.
- **A stalled negotiation** (the same few objects in conflict, pass after pass) first has
  the knot routed again in other orders with everything else fixed ("knot undone"); the
  rip-up of the neighbourhood that follows if this fails is now on probation and is taken
  back if the board is not better 40 passes later.
- **Grid rounding, two cases KiCad found on a dense fan-out:**
  - two parallel diagonal tracks an odd number of cells apart are 2.5 um closer than the
    grid distance of their cells (0.0975 mm at a 0.100 mm rule on a 0.05 mm grid). The
    emitter moves one of them sideways by the missing microns;
  - a track corner at exactly the rule distance from a via came 0.7 um closer when it was
    rounded. Tracks now keep one micron more from vias.
- A pair whose search with a length window runs into the search limit (a large board) is
  routed without the window instead of being left without a route.
- **Gates and stubs (`pair_escape = "stubs"`):**
  - the trunk's two tracks run on straight for up to three cells past the gate, and each
    stub starts on that lead. The other stub sees the lead as fixed copper; before, a stub
    turning in front of its partner's first steps came 5 to 15 um too close, and the first
    rounds of a job with stubs were full of such findings;
  - a gate whose stub finds no route is not used again in the next round; a detour disc
    that leaves a trunk without a route is made smaller; a round that ended with faults
    but inside its length windows is no longer repeated unchanged (another order);
  - the trunk ends where the stub leaves its lead, with a small arc where the stub turns
    off at an angle, so no tip of the lead is left as a spur;
  - where the stubs would have to cross on either side of the pair, the side with fewer
    crossings is taken, and such a gate is given up if the pair then ends with a fault;
  - a pair's arrival at a gate cell that is turned away (direction, side) no longer
    closes that cell for an arrival from another neighbour.
- **Fixed from 0.3.1:** every pair end was treated as "loose" (no balance asked of its
  gate), not only the ends grouped by place. On a BGA the two stubs then came out
  millimetres apart. `pair_ends_loose = true` brings the 0.3.1 behaviour back.
- **A correction pass that leaves conflicts on a settled board is undone** (inline mode,
  the passes that feed the measured copper back). One seed of the noir example ended with
  35 faults this way.
- **`mars stitch`** keeps the job's `via_track_clearance` and `via_clearance` for the vias
  it adds (it used 0.15 mm, or `stitch_clearance`).
- **Crosstalk check, `[si] same_driver`:** nets that are always driven from the same end
  without being in one length group (address, command and control lines) are counted like
  the members of a group: only the part of the near-end crosstalk the driver reflects.
- Includes 0.3.1.

## 0.3.1

Fixes found while routing a 4-layer board (Frenzy) around kept, hand-routed copper:

- **Pair ends across footprints.** A pair whose P and N pads do not match footprint by
  footprint was refused ("cannot match P and N pads by footprint"): an Ethernet pair with
  its 49.9 ohm terminations, a USB pair through two series resistors, USB-C's two D+ and
  two D- pins. mars now groups such pads into two ends by place (`pair_end_reach`,
  default 5 mm). The pair ends coupled on a neighbouring P/N pad pair there (oriented like
  the other end), and the other pads are taps, reached by single tracks once the pair is
  placed. Where P and N have other pads between them (RJ45 pins 3 and 6), the pair ends
  at a gate with stubs, as at BGAs. Pairs that matched by footprint are unchanged.
- **Gates and stubs (`pair_escape = "stubs"`):**
  - a gate is kept off all the pair's pads, and a trunk keeps off large pads of its own
    end (through-hole pins) by their size, not by a via's: P could end on N's pin;
  - after the trunks, the stub phase no longer routes the other nets again when the job
    keeps existing copper (`clear_existing = false`), which put a second copy of their
    vias on top of the first.
- **Objects of one net are not rivals.** A `complete` class splits a partly routed
  net into several objects. They were counted as conflicting with each other, so
  the negotiation never settled and, on a busy board, piled vias on top of each
  other. They now ignore each other while one of them is routed or its conflicts
  are counted.
- **Junctions survive smoothing.** On a net with three or more pads, each further
  piece starts on a cell of the pieces before it. Smoothing an earlier piece could
  cut that cell out, leaving the later piece starting next to copper that had moved
  (a track short of its via, reported as routed). Junction cells are now kept.
- **Via drill to existing copper.** A new via was held to the zone clearance only;
  inside a neck-down zone that put its drill closer than `hole_clearance` to kept
  tracks. Both rules are now applied.
- **Track ends that KiCad connects.** KiCad 10 reported pads unconnected where a
  run ended with an arc in the pad, or ended just short of it with its copper
  overlapping the pad. Now:
  - a run that ends with an arc inside a pad gets a 0.1 mm straight lead on,
    towards the pad's centre;
  - a run whose end point stops just outside a pad of its net is led 0.1 mm in;
  - a run that ends within 0.1 mm of a through-hole pad's edge is led on to the
    centre.
- **No spikes.** A run that turned straight back on itself for a cell or two (left
  by smoothing; reported as a 180 degree corner) has the spike removed before
  its corners are rounded.
- **Rounded corners keep the via-to-track rule** against routed vias, not only the
  class clearance.
- **Item-type DRU rules.** `A.Type == 'via' && B.Type == 'track'` with a
  `clearance` constraint sets the via-to-track clearance, and a via-to-via
  `hole_to_hole` rule sets hole to hole (case-insensitive type names). Before, a
  type term was accepted and then ignored, so such a rule could act as a general
  clearance rule. Type rules mixed with other conditions are listed as not used.
- **`[defaults] via_track_clearance`**: via-to-track clearance when it is larger
  than the class clearance (also from the DRU, see above). The router, the kept
  vias and `mars check` all use it.
- **`hole_to_hole`** falls back to the DRU and then to the board setup's
  `min_hole_to_hole` before 0.25 mm.
- **`mars check`**: hole to hole between every routed via and every other hole,
  of any net; via-to-track clearance; two tracks meeting on a pad are no longer
  reported as a corner (as the check's own description says).
- `mars info` prints the hole, via-to-track and edge rules it uses.
- Known, not fixed: KiCad 10 reports `track_dangling` warnings on short arcs that
  start at a via (also on 0.3.0, and in `test_kicad_drc_if_available`, which now
  runs where KiCad 10's `pcbnew` module is installed). Connectivity is not
  affected. mars still targets KiCad 7 to 9 files.

## 0.3.0

- **Length windows inside the negotiation** (`tune_mode = "inline"`):
  - way beyond the top of an object's window costs like crossing another
    object, and arriving below the bottom costs the same way;
  - an object that stays outside its window weighs its length more each pass;
  - an object whose shortest way is below its window gets a sized detour
    (round on all layers, or under on another layer);
  - settle mode (`length_clean`): length changes one object at a time from a
    conflict-free state, kept only if the board settles again;
  - a polish step shortens every single-ended object on each settled state;
  - the finished copper is measured and fed back (`tune_passes`).
- **Stall breaker:** when the same few objects stay in conflict, everything
  near the conflict is taken up and routed again, the stuck objects first.
- **Pairs as trunk and stubs** (`pair_escape = "stubs"`): a coupled trunk
  between two gates, P and N routed from their pads to the gates as single
  tracks. Gates are judged with both stubs laid together. Pair targets are
  met over several rounds with the stubs counted; the best round is kept.
- **Other pair work:** split ends at BGA footprints (`"split"`), swap vias,
  wider U-turns, straightened centrelines, a cost on every change of
  direction.
- **`mars deskew`:** evens out P and N of routed pairs with small bumps on the
  shorter track, between the pair's own pads.
- **`complete` classes:** finish nets that are partly routed (a termination
  branch behind a memory ball).
- **`mars route --seeds N --parallel K`:** route with several seeds, keep the
  best board by the job's own checks.
- **Checks:** a net with a branch is measured between the object's own pads;
  `between` names the two footprints for a reference net; `layer_width`
  accepts another width on one layer; `exclude_open` leaves pads to a later
  job; each group's report shows the range of its members.
- **Soft spacing** (`spacing_mode = "soft"`), **fixed group targets**
  (`target`, `target_ps`), `reserve_vias`, `clearance_margin`,
  `length_margin`.
- **Fixes:**
  - settle mode threw away the trial that brought the last object into its
    window (the run stopped before that state was saved);
  - once an object was emitted, its pads no longer counted as obstacles for
    the fillets of later objects;
  - existing vias and holes were only seen from within a fixed distance of
    their centre, so a new via could come too close to a large existing one;
  - a correction pass that did not settle again could leave crossing tracks:
    it now falls back to the conflict-free board it started from;
  - a stub could end a few hundredths of a millimetre short of its trunk
    (the copper overlapped, the end points did not meet);
  - `mars check` lost the way between two pads at joints like that, at vias
    placed in the middle of a track and at T junctions, and then measured the
    whole net; vias in the pads at either end of the way are now counted;
  - halos of tracks and vias near the edge of a neck-down zone use
  the rules on the other object's side; the congestion cost is capped (it
  overflowed on long runs); the search never reopens an expanded cell.
- The core writes `progress.txt` during long runs, is rebuilt when its source
  is newer than the binary, and says how many legal start cells each end had
  when an object cannot be routed.
- **Example:** `examples/noir` re-routes the DDR3 of the open-hardware noir
  board and compares the result with its hand routing.
- **AGENTS.md:** the procedure for an AI agent asked to route a board, and a
  prompt to paste in the README.
- **Licence:** 0BSD (was the Lone Dynamics Open License).

## 0.2.0

- **Signal integrity:**
  - 2D field solver (`mars si`), using the board's stackup;
  - delay-based length groups (`tolerance_ps`), with layer velocity, via
    delay and package pin delays (Vivado CSV or a plain `pin,delay_ps` file);
  - crosstalk estimate at the receiver;
  - return-path checks: plane voids, split crossings, layer changes without a
    return via or capacitor.
- **Spacing rules** between classes and between length groups (`[[spacing]]`,
  `split_groups`), and a meander leg gap (`meander_gap`).
- **`mars tune`:** length and delay matching on any routed board. Pairs stay
  coupled with concentric meanders.
- **`mars stitch`:** return vias and decoupling capacitors next to layer changes.
- **Length groups** can reference a net that the job does not route.
- **The core** keeps the best routing state, names objects in conflict, and
  skips objects that cannot be routed.

## 0.1.0

- First release: negotiated grid router, coupled pairs with concentric arcs,
  accordion length matching, arc-finished corners, `mars check`.
