# Changelog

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
