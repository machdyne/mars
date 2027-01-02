# Routing a board with mars: instructions for an AI agent

You have been asked to route nets on a KiCad board with mars. This file is the
procedure. The reference for every job-file key is `docs/job-format.md`; how
the router works is in `docs/design.md`; a complete real example is
`examples/noir`.

## Before you start

Ask the person for anything below that they have not told you. Do not guess
these.

- **Which nets**, and between which parts.
- **The fab and stackup.** Track widths for controlled impedance come from the
  fab's calculator, not from mars. mars's field solver (`mars si`) is for
  comparing layers, not for sign-off.
- **Which layers may carry these nets,** and which layers are their reference
  planes.
- **Via size,** and whether vias in BGA pads are allowed.
- **Timing rules:** which nets form a group, what each group is matched to,
  and the tolerance (mm or ps).

Work on a copy. Never write over the person's board: set `output` to a new
file.

## Procedure

1. **Build and test.** `make`, install `numpy shapely matplotlib pytest`, run
   `make test`. Run the synthetic demo once (`README.md`, Quick start) so you
   know what a passing run looks like.
2. **Read the board.** Net names, footprint references of the parts involved,
   layer names, existing tracks on the nets to route, net classes in the
   `.kicad_pro`, rules in the `.kicad_dru`.
3. **Write a job file** (TOML). Start from `examples/demo.toml` for a simple
   bus, or from `examples/noir/*.toml` for a memory interface between BGAs.
4. **`python3 -m mars info JOB`.** Read all of it. Check that every net you
   meant is in a class, that widths, clearances and via sizes are what the
   person gave you, that the groups have the members you expect, and that no
   DRU rule you rely on is listed as not used.
5. **Route.** `python3 -m mars route JOB --seeds 4 --parallel N`. One seed
   often does not meet every length window on a dense board. Expect minutes
   for a simple bus and an hour or more for a memory interface.
6. **Check.** `python3 -m mars check JOB BOARD` and read every category.
   Then run KiCad's own DRC (`python3 -m mars.kicad_drc BOARD`, or
   `kicad-cli pcb drc`). KiCad is the referee. A board is not done until
   KiCad reports no clearance, short, unconnected or hole items on it.
7. **Look at it.** Render the result (`mars.render`) and look at the picture.
   Loops, tracks hugging pads and odd vias are visible long before they are
   numbers.
8. **Report** (see the end of this file).

## Choices that decide whether it works

- **Pairs.** Declare them with `pair_suffix`. At a connector with P and N on
  neighbouring pins the default is right. Inside a BGA field where a pair's
  two balls are not side by side, use `pair_escape = "stubs"` on that
  footprint.
- **Pairs and their bus.** In one job, pairs are routed first and take the
  direct corridors. On a dense board route them in a first job with delay
  targets, and the single-ended nets in a second job that matches to the
  finished pairs (`match_to`). `reserve_vias` in the first job keeps the
  escape of the later nets free. The noir example does exactly this.
- **Strobe targets.** A strobe should sit in the middle of where its data
  nets land, and mars does not work that out. Route the data once, read the
  group ranges in the check report, set the strobe target to the middle, and
  route again.
- **Length matching.** Where there is room beside the tracks (a bus to a
  connector), the default meanders after routing work. Between two BGAs there
  is no room: use `tune_mode = "inline"` with `length_clean = 30`.
- **A bus that fans out of a fine-pitch connector** (an SO-DIMM socket): a net
  that must get longer has no room to do it inside the fan-out. Set
  `length_fill` (1 to 1.6) on the job so the negotiation may leave members
  below their window, then run `mars tune JOB BOARD -o OUT`, which adds the
  meanders where there is room, and check that board.
- **Delay or length.** If the nets use layers with different velocity (outer
  and inner layers), match in ps (`tolerance_ps`) and add an `[si]` section.
- **Neck-downs.** Tracks inside a BGA courtyard usually need a narrower width
  and clearance: `zones` on the class.
- **A net with a third pad** (a termination resistor behind a memory ball):
  leave that footprint out with `exclude_refs` and finish the branch with a
  `complete = true` class in a later job.
- **Only part of the board:** `area = [x0, y0, x1, y1]` saves memory and time.

## What mars does not do

- Blind, buried or micro vias. Through vias only.
- Treat copper pours of other nets as obstacles. Refill zones after routing
  and run DRC again.
- One width per class while routing. A different impedance width on an inner
  layer is applied afterwards (see `examples/noir/assemble.py`).
- Minimise vias, or plan reference planes. Check return paths in the report
  and use `mars stitch` if the person wants return vias.
- Routing to an SO-DIMM socket has been done on one board that is not public
  (see the README); expect to try several seeds.
- Simulation. The crosstalk and delay figures are estimates.

## When it does not pass

- **Unrouted objects:** the message says how many legal start cells each end
  had. Zero means the rules leave no way out of that pad: check width,
  clearance and via-in-pad settings for that footprint.
- **Conflicts that never settle:** too little room for the rules. Tell the
  person which nets are stuck and where. Do not loosen a clearance, a width
  or a timing window on your own to make it pass.
- **One or two nets a few ps outside their window:** try more seeds, then move
  the reference target (see Strobe targets).
- **Clearance findings between P and N of a pair at its gate:**
  `clearance_margin = 0.012` in the pair job.
- **A long run stopped or was interrupted:** every better state is in
  `WORK/checkpoint.txt`; `mars route JOB --work WORK --from-checkpoint` makes
  a board from it. `WORK/core.log` has the log so far.
- **Two vias too close in KiCad on a layer the job does not route on:** the
  rule area that narrows the clearance covers the routing layers only. Set
  `via_clearance` under `[defaults]` to the board's own clearance.
- **KiCad reports something mars check does not:** KiCad is right. Find out
  which rule mars did not know (`mars info`) and put it in the job.

## Report to the person

Say plainly:

- what was routed and what was not;
- the result of `mars check` by category, and of KiCad's DRC;
- each length group: its target, its range, how much of the window is used;
- via count, and anything in the return-path section;
- every rule you assumed, and every setting you changed after a failed run;
- that this is an auto-routed result for them to review in KiCad before
  ordering boards, and that critical buses should be simulated.

Do not describe a board as finished if any check failed, and do not leave out
a failed check because the rest looks good.
