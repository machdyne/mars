"""mars finish: bring a completely routed board into its length windows.

Routing for completion first and fixing lengths afterwards converges where length targets inside
the negotiation do not (meanders fight for the room the negotiation is clearing). Each round:

1. ``tune``: meanders in free space for members that are short (pairs included);
2. members still too long are rerouted on their own, everything else fixed: their shortest path;
3. members still too short are rerouted on their own with their target inside the route, so the
   route itself may take the longer way round where there is no room for meanders.

A round's result is kept only if it is better: fewer clearance items first, then fewer members
outside their windows, then crosstalk.
"""

import os
import re
import shutil
import tempfile

from .check import check
from .job import Job


def _score(job_path, board, log):
    rep = check(Job(job_path, board_override=board), board)
    out = rep.items.get("length", [])
    xt = rep.items.get("crosstalk", [])
    cl = len(rep.items.get("clearance", [])) + len(rep.items.get("unconnected", []))
    return (cl, len(out), len(xt)), rep


def _outside(rep):
    """[(object name, group, value, target)] of members outside their windows."""
    res = []
    for line in rep.items.get("length", []):
        m = re.match(r"(\S+) in (\S+): ([-\d.]+) \S+, target ([-\d.]+)", line)
        if m:
            res.append((m.group(1), m.group(2), float(m.group(3)), float(m.group(4))))
    return res


def finish(job_path, board, out, rounds=4, log=print, workdir=None, max_ref_shift=300.0):
    from .boardtune import tune_board
    from .route import route
    wd = workdir or tempfile.mkdtemp(prefix="mars-finish-")
    os.makedirs(wd, exist_ok=True)
    cur = os.path.join(wd, "cur.kicad_pcb")
    shutil.copy(board, cur)
    best, rep = _score(job_path, cur, log)
    log("finish: start: %d clearance, %d outside windows, %d over crosstalk budget" % best)
    for rnd in range(rounds):
        improved = False
        # 0. clearance items left by an unfinished negotiation: reroute the objects involved
        if best[0]:
            jb = Job(job_path, board_override=cur)
            names = set()
            obj_of = {n: r.name for r in jb.rnets for n in r.nets}
            for line in rep.items.get("clearance", []) + rep.items.get("unconnected", []):
                for tok in re.findall(r"/[A-Za-z0-9_+\-]+", line):
                    if tok in obj_of:
                        names.add(obj_of[tok])
            if names:
                sub = Job(job_path, board_override=cur, only=names)
                for gr in sub.groups:
                    gr.fixed_value, gr.fixed_ref, gr.ref, gr.trim = None, None, -1, False
                sub.groups = []
                sub.tune_mode = "plain"
                sub.output = os.path.join(wd, "r%d_clear.kicad_pcb" % rnd)
                try:
                    route(sub, workdir=os.path.join(wd, "w%d_clear" % rnd), log=lambda *a: None)
                    sc, rep_c = _score(job_path, sub.output, log)
                    log("  round %d reroute %d in conflict: %s" % (rnd + 1, len(names), sc))
                    if sc < best:
                        best, rep, cur, improved = sc, rep_c, sub.output, True
                except Exception as e:
                    log("  round %d clearance reroute failed (%s)" % (rnd + 1, e))
        # 1. meanders
        cand = os.path.join(wd, "r%d_tune.kicad_pcb" % rnd)
        tune_board(Job(job_path, board_override=cur), cur, cand, log=lambda *a: None, max_ref_shift=max_ref_shift)
        sc, rep_c = _score(job_path, cand, log)
        log("  round %d tune: %s" % (rnd + 1, sc))
        if sc < best:
            best, rep, cur, improved = sc, rep_c, cand, True
        outs = _outside(rep)
        targets = {g: t for _, g, _, t in outs}
        for kind in ("long", "short"):
            nets = [n for n, _, v, t in outs if (v > t) == (kind == "long")]
            if not nets:
                continue
            sub = Job(job_path, board_override=cur, only=nets)
            # groups of the subset: the full board's targets, fixed
            for gr in sub.groups:
                if gr.name in targets:
                    gr.fixed_value = targets[gr.name] - gr.offset
                    gr.fixed_ref = None
                    gr.ref = -1
                    gr.trim = False
            sub.tune_mode = "plain" if kind == "long" else "inline"
            sub.output = os.path.join(wd, "r%d_%s.kicad_pcb" % (rnd, kind))
            try:
                route(sub, workdir=os.path.join(wd, "w%d_%s" % (rnd, kind)), log=lambda *a: None)
            except Exception as e:      # a failed reroute just does not count
                log("  round %d %s: reroute failed (%s)" % (rnd + 1, kind, e))
                continue
            sc, rep_c = _score(job_path, sub.output, log)
            log("  round %d reroute %d %s: %s" % (rnd + 1, len(nets), kind, sc))
            if sc < best:
                best, rep, cur, improved = sc, rep_c, sub.output, True
                outs = _outside(rep)
                targets = {g: t for _, g, _, t in outs}
        if not improved:
            break
    shutil.copy(cur, out)
    log("finish: %d clearance, %d outside windows, %d over crosstalk budget -> %s" % (best + (out,)))
    return best
