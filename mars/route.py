"""The routing pipeline: prepare, route, emit with fillets, tune lengths, write the board."""

import math
import os
import re
import shutil
import subprocess
import tempfile
import time

from . import prep
from .emit import Emitter, read_paths

HERE = os.path.dirname(os.path.abspath(__file__))


def core_binary():
    """Path of the marscore binary; build it from core/marscore.c if needed."""
    env = os.environ.get("MARSCORE")
    if env:
        return env
    srcs = [os.path.join(HERE, "..", "core", "marscore.c"), os.path.join(HERE, "core", "marscore.c")]
    newest = max([os.path.getmtime(q) for q in srcs if os.path.exists(q)] + [0])
    for cand in (os.path.join(HERE, "_bin", "marscore"), os.path.join(HERE, "..", "core", "marscore")):
        if os.path.exists(cand) and os.path.getmtime(cand) >= newest:   # a stale build is rebuilt
            return os.path.abspath(cand)
    w = shutil.which("marscore")
    if w:
        return w
    src = os.path.join(HERE, "..", "core", "marscore.c")
    if not os.path.exists(src):
        src = os.path.join(HERE, "core", "marscore.c")
    out = os.path.join(HERE, "_bin", "marscore")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    subprocess.run(["cc", "-O3", "-o", out, src, "-lm"], check=True)
    return out


def withdraw_arrivals(wd, g, failures, radius=0.6):
    """Remove the launch cells near each failed split-end arrival from nets.txt."""
    fn = os.path.join(wd, "nets.txt")
    lines = open(fn).read().split("\n")
    bad = {}
    for name, (x, y) in failures:
        bad.setdefault(name.replace(" ", "_"), []).append((x, y))
    out = [lines[0]]
    i = 1
    while i < len(lines) and lines[i].strip():
        head = lines[i]
        out.append(head)
        rid, ci, nt, name = head.split(maxsplit=3)
        for t in range(int(nt)):
            f = lines[i + 1 + t].split()
            dm, vm, centre, mid, ncell, nvp = map(int, f[:6])
            cells = list(map(int, f[6:6 + ncell]))
            vp = f[6 + ncell:6 + ncell + nvp]
            if name in bad and dm >> 30 & 1:
                keep = []
                for c in cells:
                    cx, cy = g.x0 + (c % g.nx) * g.res, g.y0 + (c // g.nx) * g.res
                    if all(math.hypot(cx - x, cy - y) > radius for x, y in bad[name]):
                        keep.append(c)
                if keep:
                    cells = keep
            out.append("%d %d %d %d %d %d %s %s" % (dm, vm, centre, mid, len(cells), nvp,
                                                    " ".join(map(str, cells)), " ".join(vp)))
        i += 1 + int(nt)
    with open(fn, "w") as f:
        f.write("\n".join(out) + "\n")


def run_core(cmd, wd, extra=(), log=print):
    """Run the core; its messages are passed on as they come and kept in WD/core.log.
    Returns (conflict cells, objects outside their length window) of the state it ended with,
    or (None, None) if the core did not say."""
    t = time.time()
    p = subprocess.Popen([core_binary(), cmd, wd] + list(extra), stderr=subprocess.PIPE, text=True)
    state = (None, None)
    with open(os.path.join(wd, "core.log"), "a") as keep:
        keep.write("== marscore %s %s\n" % (cmd, " ".join(extra)))
        for line in p.stderr:
            line = line.rstrip("\n")
            keep.write(line + "\n")
            keep.flush()
            log("  " + line)
            m = re.match(r"\s*best state: (-?\d+) conflict cells(?:, (\d+) outside[a-z ]*)?(?:, (\d+) without a route)?", line)
            if m:      # an object without a route counts as a conflict: the board is not settled
                state = (max(int(m.group(1)), 0) + 2000 * int(m.group(3) or 0), int(m.group(2) or 0))
    if p.wait() != 0:
        raise RuntimeError("marscore %s failed (exit %d)" % (cmd, p.returncode))
    log("  marscore %s: %.1f s" % (cmd, time.time() - t))
    return state


def add_delays(job, info, tracks, vias, si=None):
    """Put each routed object's delay (ps) into info, if the job has delay-based groups or [si]."""
    if not any(g.unit == "ps" for g in job.groups) and "si" not in job.raw:
        return None
    from .si import SI
    si = si or SI(job, job.board)
    T, V = {}, {}
    for t in tracks:
        T.setdefault(t.net, []).append(t)
    for v in vias:
        V.setdefault(v.net, []).append(v)
    for r in job.rnets:
        if not info.get(r.id, {}).get("ok"):
            continue
        ds = {}
        for k, n in enumerate(r.nets):
            pads = [e[k] for e in r.pads] if r.is_pair else r.pads
            ds[n] = si.net_delay(n, T.get(n, []), V.get(n, []), pads)
        info[r.id]["delays"] = ds
        info[r.id]["delay"] = sum(ds.values()) / len(ds)
    return si


_FIXED = {}


def fixed_metric(job, gr):
    """Length or delay of a group's fixed (not routed) reference, from the input board's copper."""
    if gr.fixed_value is not None:
        return gr.fixed_value
    key = (id(job), gr.name)
    if key not in _FIXED:
        b = job.board
        vals = []
        si = None
        if gr.unit == "ps":
            from .si import SI
            si = SI(job, b)
        for n in gr.fixed_ref:
            ts = [t for t in b.tracks if t.net == n]
            way = None
            if gr.between:
                from .check import _ref_way
                way = _ref_way(b, n, gr.between)
            if way is not None:
                ts = [t for t in ts if id(t) in way[0]]
            if gr.unit == "ps":
                vs = [v for v in b.vias if v.net == n and (way is None or id(v) in way[1])]
                pads = [p for p in b.pads if p.net == n]
                vals.append(si.net_delay(n, ts, vs, pads))
            else:
                vals.append(sum(t.length() for t in ts))
        _FIXED[key] = sum(vals) / len(vals)
    return _FIXED[key]


def metric(gr):
    return "delay" if gr.unit == "ps" else "length"


def trim_target(values, tol):
    """The longest value that is not a long outlier (more than 2 tolerances above the median):
    outliers are to be rerouted shorter, the others lengthened to this."""
    vals = sorted(values)
    med = vals[len(vals) // 2]
    return max(v for v in vals if v <= med + 2 * tol)


def group_targets(job, info):
    """Per routing object: (target, lo, hi, group name, unit) window."""
    out = {}
    for gr in job.groups:
        lens = {m: info[m][metric(gr)] for m in gr.members if info.get(m, {}).get("ok")}
        if not lens:
            continue
        longest = max(lens.values())
        if gr.fixed_ref or gr.fixed_value is not None:
            tgt = fixed_metric(job, gr) + gr.offset
            for m in lens:
                out[m] = (tgt, tgt - gr.tolerance, tgt + gr.tolerance, gr.name, gr.unit)
            continue
        if gr.ref >= 0 and gr.ref in lens:
            tgt = lens[gr.ref] + gr.offset
            others = [l for m, l in lens.items() if m != gr.ref]
            if others and max(others) > tgt + 0.8 * gr.tolerance:
                # a member is longer than its reference allows: lengthen the reference (and the rest) instead
                tgt = max(others) - 0.5 * gr.tolerance
                out[gr.ref] = (tgt - gr.offset, tgt - gr.offset - 0.25 * gr.tolerance,
                               tgt - gr.offset + 0.25 * gr.tolerance, gr.name, gr.unit)
        elif gr.trim:
            tgt = trim_target(lens.values(), gr.tolerance)
        else:
            tgt = longest
        for m in lens:
            if m == gr.ref:
                continue
            out[m] = (tgt, tgt - gr.tolerance, tgt + gr.tolerance, gr.name, gr.unit)
    return out


def write_groups(job, wd, info=None):
    """Length/delay groups for the core (inline mode). A "trim" group gets its current target
    (from ``info``, the emitted lengths) as a fixed value."""
    lines = []
    via_ps = 0.0
    if any(g.unit == "ps" for g in job.groups):
        from .si import SI
        si = SI(job, job.board)
        via_ps = si.lines.via_delay(job.layers[0], job.layers[-1]) * 0.6
    for gr in job.groups:
        fixed = fixed_metric(job, gr) if (gr.fixed_ref or gr.fixed_value is not None) else -1e9
        if gr.trim and info:
            tg = group_targets(job, info)
            t_ = [tg[m][0] for m in gr.members if m in tg]
            if t_:
                fixed = t_[0] - gr.offset
        lines.append("%d %.6f %.6f %d %.6f %d %s" % (int(gr.unit == "ps"), gr.tolerance * (1.0 - job.length_margin), gr.offset,
                                                    gr.ref if gr.ref >= 0 else -1, fixed, len(gr.members),
                                                    " ".join(map(str, gr.members))))
    with open(os.path.join(wd, "groups.txt"), "w") as f:
        f.write("%d %.6f\n" % (len(lines), via_ps) + "\n".join(lines) + "\n")


def _write_corr(job, wd, info):
    """corr.txt: emitted metric minus the core's grid estimate, per object. False if nothing is out of window."""
    est = {}
    fn = os.path.join(wd, "report_route.txt")
    for line in (open(fn) if os.path.exists(fn) else ()):     # none yet when continuing from a checkpoint
        parts = line.split()
        kv = dict(p.split("=", 1) for p in parts[2:] if "=" in p)
        if "est" in kv:
            a, b = kv["est"].split(",")
            est[int(parts[0])] = (float(a), float(b))
    with open(os.path.join(wd, "corr.txt"), "w") as f:
        for r in job.rnets:
            i = info.get(r.id, {})
            if not i.get("ok") or r.id not in est:
                continue
            cmm = i["length"] - est[r.id][0]
            cps = i.get("delay", 0.0) - est[r.id][1] if "delay" in i else 0.0
            f.write("%d %.4f %.4f\n" % (r.id, cmm, cps))
    tg = group_targets(job, info)
    return any(not (lo <= info[m]["delay" if u == "ps" else "length"] <= hi) for m, (t, lo, hi, gname, u) in tg.items())


def route(job, workdir=None, log=print, keep=False, checkpoint=False):
    wd = workdir or tempfile.mkdtemp(prefix="mars-")
    os.makedirs(wd, exist_ok=True)
    log("mars: %s -> %s" % (os.path.basename(job.board_path), os.path.basename(job.output)))
    for name, why in job.dru_ignored:
        log("  note: DRU rule %r not used (%s)" % (name, why))
    g = prep.build(job, wd, log)
    if any(getattr(gr, "bundle", False) for gr in job.groups):
        from . import bundles
        bundles.plan(job, g, wd, log)
    # "straighten": as inline, but the negotiation only shortens members that are too long (others
    # make way); meanders for the short ones come after routing (mars finish / mars tune)
    straighten = job.tune_mode == "straighten" and job.groups
    inline = (job.tune_mode == "inline" or straighten) and job.groups
    # length_start = "settled": the first run only completes the board (several times faster on a
    # large one); the length windows come in afterwards, one object at a time from the settled board
    late = bool(inline) and str(job.raw.get("length_start", "first")) == "settled"
    first = inline and not late
    # length_fill: how far below its window (in tolerances) a member may end in routing, because
    # meanders after routing (mars tune) will fill that in. Where there is room for meanders, this
    # keeps the router from sending short nets the long way round.
    fill = ["-fill", str(float(job.raw.get("length_fill", 0.0)))] if float(job.raw.get("length_fill", 0.0)) > 0 else []
    if first:
        write_groups(job, wd)
        if getattr(job, "stub_corr", None):
            # trunks of pairs routed as trunk + stubs: the stubs of the last run count towards the target
            with open(os.path.join(wd, "corr.txt"), "w") as f:
                for rid, (mm, ps) in sorted(job.stub_corr.items()):
                    f.write("%d %.6f %.6f\n" % (rid, mm, ps))
        elif getattr(job, "kept", None):
            # kept escapes add length the grid estimate cannot see: start from it
            si0 = None
            if any(gr.unit == "ps" for gr in job.groups):
                from .si import SI
                si0 = SI(job, job.board)
            with open(os.path.join(wd, "corr.txt"), "w") as f:
                for r in job.rnets:
                    kts, kvs = job.kept.get(r.nets[0], ([], [])) if not r.is_pair else ([], [])
                    if not kts and not kvs:
                        continue
                    mm = sum(t.length() for t in kts)
                    ps = si0.net_delay(r.nets[0], kts, kvs, []) if si0 else 0.0
                    f.write("%d %.6f %.6f\n" % (r.id, mm, ps))
    rec = {"iterations": ["-rec"], "objects": ["-recall"]}.get(str(job.raw.get("record", "")), [])
    pfile = os.path.join(wd, "paths.txt")
    if checkpoint:
        # a run that was stopped: go on from the last state it saved
        shutil.copyfile(os.path.join(wd, "checkpoint.txt"), pfile)
        log("continuing from %s" % os.path.join(wd, "checkpoint.txt"))
        settled = True
    else:
        # (pair rounds: after a round that ended with faults but inside its windows, another order;
        # it would be repeated as it was. Otherwise the same, so the length corrections converge)
        st = run_core("route", wd, ["-i", str(job.iterations), "-s", str(job.seed + 7 * getattr(job, "seed_bump", 0))] + rec +
                      (["-soft", str(job.soft_cells)] if first else []) + (["-nomeander"] if straighten and first else []) + (["-lclean", str(job.length_clean)] if job.length_clean and first else []) + (fill if first else []), log)
        settled = st[0] == 0
    repair_it = int(job.raw.get("repair_iterations", min(job.reroute_iterations, 40)))

    mutable = [os.path.join(wd, n_) for n_ in ("paths.txt", "nets.txt", "avoid.txt")]

    def snapshot():
        for fn in mutable:
            if os.path.exists(fn):
                shutil.copyfile(fn, fn + ".before")

    def repair(seed):
        """Reroute after a pair end or a pair's copper was found wanting (call snapshot() before
        changing what the core may use). A board that was settled stays so: if the repair leaves
        conflicts or loses an object, the board and the restrictions from before it are put back."""
        st = run_core("route", wd, ["-r", "-i", str(repair_it), "-s", str(seed)], log)
        if settled and st[0]:
            for fn in mutable:
                if os.path.exists(fn + ".before"):
                    shutil.copyfile(fn + ".before", fn)
                elif os.path.exists(fn):
                    os.remove(fn)
            log("  the repair did not settle: kept the board from before it")
            return False
        return True

    em = Emitter(job, g, log)
    paths = read_paths(os.path.join(wd, "paths.txt"))
    tracks, vias, info = em.emit_all(paths)
    # split pair ends the emitter could not fan out: withdraw that arrival and route those pairs again
    for k in range(4):
        if not em.fan_failures or repair_it <= 0:
            break
        log("split ends to route again (no fan, or too much skew): %s" % ", ".join(n for n, _ in em.fan_failures))
        snapshot()
        withdraw_arrivals(wd, g, em.fan_failures)
        done = repair(job.seed + 100 + k)
        em = Emitter(job, g, log)
        paths = read_paths(os.path.join(wd, "paths.txt"))
        tracks, vias, info = em.emit_all(paths)
        if not done:
            break
    # pairs whose finished copper breaks a rule the centreline model cannot see (a turn too tight
    # for the offset tracks, a track too close to fixed copper beside a via): route them again,
    # keeping out of that spot
    for k in range(6):
        if not em.pair_defects or repair_it <= 0:
            break
        log("pairs to route again: %s" % ", ".join("%s (%s at %.2f, %.2f)" % (n_, w_, x_, y_) for _, n_, x_, y_, w_ in em.pair_defects))
        snapshot()
        with open(os.path.join(wd, "avoid.txt"), "a") as f:
            for rid, _, x_, y_, _ in em.pair_defects:
                i_, j_ = g.ij(x_, y_)
                f.write("%d %d %d %d\n" % (rid, i_, j_, int(round(0.8 / g.res))))
        with open(os.path.join(wd, "redo.txt"), "w") as f:
            f.write("\n".join(str(rid) for rid in sorted({d[0] for d in em.pair_defects})) + "\n")
        done = repair(job.seed + 200 + k)
        os.remove(os.path.join(wd, "redo.txt"))
        em = Emitter(job, g, log)
        paths = read_paths(os.path.join(wd, "paths.txt"))
        tracks, vias, info = em.emit_all(paths)
        if not done:
            break
    si = add_delays(job, info, tracks, vias)
    if inline:
        # lengths were planned inside the negotiation on the grid; correct for fillets, stubs and pin
        # delays measured on the emitted copper, and let the core settle the remainder
        if late:
            write_groups(job, wd, info)
        for p in range(job.tune_passes):
            if not _write_corr(job, wd, info):
                break
            log("inline length pass %d" % (p + 1))
            snapshot()
            st2 = run_core("route", wd, ["-r", "-i", str(job.reroute_iterations), "-s", str(job.seed + p + 1),
                                    "-soft", str(job.soft_cells)] + (["-nomeander"] if straighten else []) + (["-lclean", str(job.length_clean)] if job.length_clean else []) + fill, log)
            if settled and st2[0]:
                # a correction that leaves conflicts on a board that had none is not worth its lengths
                for fn in mutable:
                    if os.path.exists(fn + ".before"):
                        shutil.copyfile(fn + ".before", fn)
                log("  the correction did not settle: kept the board from before it")
            em = Emitter(job, g, log)
            paths = read_paths(os.path.join(wd, "paths.txt"))
            tracks, vias, info = em.emit_all(paths)
            add_delays(job, info, tracks, vias, si)
            if settled and st2[0]:
                break
        job.tune_passes = 0
    frozen = None
    locked = []
    for p in range(job.tune_passes):
        # targets are set once, from the routed lengths, so later passes do not chase a moving reference
        tg = frozen = frozen or group_targets(job, info)
        lines = []
        for m, (tgt, lo, hi, gname, unit) in tg.items():
            L = info[m]["delay" if unit == "ps" else "length"]
            if L < lo + 0.3 * (hi - lo) / 2:
                # aim a little above the window floor; the fillets of the new meanders cost some length
                want_lo = (lo + 0.35 * (tgt - lo)) - L
                want_hi = (tgt + 0.5 * (hi - tgt)) - L
                eps = 0.3 if unit == "ps" else 0.05
                lines.append("%d %.4f %.4f %d" % (m, max(want_lo, eps), max(want_hi, want_lo + eps), int(unit == "ps")))
        if not lines:
            break
        with open(os.path.join(wd, "targets.txt"), "w") as f:
            f.write("\n".join(lines) + "\n")
        log("length pass %d: %d objects below their window" % (p + 1, len(lines)))
        if job.tune_mode == "negotiate":
            # meanders may take room from other objects; those are then rerouted around them
            locked = sorted(set(locked) | {int(l.split()[0]) for l in lines})
            with open(os.path.join(wd, "locked.txt"), "w") as f:
                f.write("\n".join(map(str, locked)) + "\n")
            run_core("tune", wd, ["-soft", str(job.soft_cells)], log)
            run_core("route", wd, ["-r", "-i", str(job.reroute_iterations), "-s", str(job.seed + p + 1)], log)
        else:
            run_core("tune", wd, [], log)
        em = Emitter(job, g, log)
        paths = read_paths(os.path.join(wd, "paths.txt"))
        tracks, vias, info = em.emit_all(paths)
        add_delays(job, info, tracks, vias, si)
    b = job.board
    routed_nets = [n for r in job.rnets for n in r.nets if n not in job.keep_nets]
    if job.clear_existing:
        b.remove_tracks(routed_nets)
    if job.keep_nets:
        # a branch added to a net that keeps its copper may start along a track that is already
        # there: copper laid twice. Tracks that lie wholly on an existing one are left out; the
        # first one kept then starts on the old track's centreline. The old tracks count without
        # their end caps, so a track that arrives at an old track's end still joins it there.
        from shapely.ops import unary_union
        from .board import Track
        old_cu = {}
        for t in b.tracks:
            if t.net in job.keep_nets:
                old_cu.setdefault((t.net, t.layer), []).append(t.geom().buffer(t.width / 2 * 0.9, 8, cap_style="flat"))
        old_cu = {k: unary_union(v) for k, v in old_cu.items()}
        old_cl = {}
        for t in b.tracks:
            if t.net in job.keep_nets:
                old_cl.setdefault((t.net, t.layer), []).append(t.geom().buffer(3e-4, 4))
        old_cl = {k: unary_union(v) for k, v in old_cl.items()}
        kept_new = []
        kept_ends = set()                              # end points of the new tracks kept so far
        ek = lambda t_: ((t_.net, t_.layer, round(t_.a[0], 4), round(t_.a[1], 4)), (t_.net, t_.layer, round(t_.b[0], 4), round(t_.b[1], 4)))
        for t in tracks:
            cu = old_cu.get((t.net, t.layer))
            if cu is None or not t.geom().intersects(cu):
                kept_new.append(t)
                kept_ends.update(ek(t))
                continue
            if not cu.contains(t.geom()):
                kept_new.append(t)
                kept_ends.update(ek(t))
            elif not getattr(job, "stub_phase", False) and (ek(t)[0] in kept_ends or ek(t)[1] in kept_ends):
                # a piece inside old copper in the middle of a branch: it joins what came before
                # it to what follows (left out, the two were joined by overlap only)
                kept_new.append(t)
                kept_ends.update(ek(t))
            elif getattr(job, "stub_phase", False) and not old_cl[(t.net, t.layer)].contains(t.geom()):
                # inside the trunk's copper but not along its centreline (a stub's first step,
                # turning off within the track's width): it stays, or the stub would start beside
                # the trunk's line, joined to it by overlap only
                kept_new.append(t)
        tracks = kept_new
        if getattr(job, "stub_phase", False):
            tracks = _join_leads(b, tracks, vias)
    for t in tracks:
        b.add_track(t)
    have = {(v.net, round(v.x, 3), round(v.y, 3)) for v in b.vias}
    for v in vias:
        # a branch that starts at a pad its net already has a via in does not need a second one there
        if (v.net, round(v.x, 3), round(v.y, 3)) in have:
            continue
        have.add((v.net, round(v.x, 3), round(v.y, 3)))
        b.add_via(v)
    b.save(job.output)
    # pairs whose coupled ends have taps (terminations, USB-C's second D+/D-): reached by single
    # tracks once the pair is placed
    gated_ids = {rn.id for rn, *_ in em.gates}
    tapped = [r for r in job.rnets if r.is_pair and r.taps and info.get(r.id, {}).get("ok")
              and any(t for e, t in enumerate(r.taps) if not (r.id in gated_ids and _end_gated(em.gates, r, e)))]
    if (em.gates or tapped) and not getattr(job, "stub_phase", False):
        # pairs routed as trunks: now their P and N stubs, as single nets, together with all
        # other single nets (the trunks stay as they are)
        failed = {r.name for r in job.rnets if not info.get(r.id, {}).get("ok")}
        job2 = stub_job(job, em.gates, log, tapped=tapped, failed=failed)
        wd2 = os.path.join(wd, "stubs")
        summary = route(job2, workdir=wd2, log=log, keep=True)
        # a gate whose stub found no route (the trunk arrived with P and N the other way round
        # than the balls lie, so the stubs would have to cross): the trunk may not end there again
        bad_gates = []
        gate_at = {}
        for rn_, _e, _ly, _p, _o, _b, _k, at_ in em.gates:
            gate_at.setdefault(rn_.id, []).append(at_)
        for rn_, e_, _ly, pts_, _out, balls_, _kl, _at in em.gates:
            if any("%s@%s" % (net_, balls_[net_].ref) in summary.get("unrouted", []) for net_ in pts_):
                xs_ = [q[0] for q in pts_.values()]; ys_ = [q[1] for q in pts_.values()]
                bad_gates.append((rn_.id, sum(xs_) / len(xs_), sum(ys_) / len(ys_), rn_.name, balls_[next(iter(pts_))].ref))
        crossed_gates = list(em.crossed_gates)
        # the stubs of a pair are rarely the same length: even P and N out on the trunk
        from .boardtune import deskew_board
        from .job import Job
        skews = deskew_board(Job(job.path, board_override=job.output, only=job.only), job.output, job.output,
                     limit=job.pair_skew_limit, log=log)
        gated = {rn.id for rn, *_ in em.gates}
        in_groups = {m for gr in job.groups for m in gr.members} | {gr.ref for gr in job.groups}
        if inline and gated & in_groups and getattr(job, "stub_round", 0) < ROUNDS:
            # the trunks were routed to the group targets without their stubs: measure the stubs
            # and route again with them counted, if a pair then misses its window
            from .check import check as _check
            jc = Job(job.path, board_override=job.output, only=job.only)
            sic = None
            if any(gr.unit == "ps" for gr in job.groups):
                from .si import SI
                sic = SI(jc, jc.board)
            corr, est = {}, {}
            for line in open(os.path.join(wd, "report_route.txt")):
                parts = line.split()
                kv = dict(q.split("=", 1) for q in parts[2:] if "=" in q)
                if "est" in kv:
                    est[int(parts[0])] = tuple(float(v) for v in kv["est"].split(","))
            for r in job.rnets:
                if r.id not in gated or not info.get(r.id, {}).get("ok"):
                    continue
                tot_mm = sum(t.length() for t in jc.board.tracks if t.net in r.nets) / len(r.nets)
                tot_ps = 0.0
                if sic:
                    tot_ps = sum(sic.net_delay(n, [t for t in jc.board.tracks if t.net == n],
                                               [v for v in jc.board.vias if v.net == n], []) for n in r.nets) / len(r.nets)
                e_mm, e_ps = est.get(r.id, (info[r.id]["length"], info[r.id].get("delay", 0.0)))
                corr[r.id] = (tot_mm - e_mm, tot_ps - e_ps if sic else 0.0)
                info[r.id]["length"], info[r.id]["delay"] = tot_mm, tot_ps
            tg = group_targets(job, info)
            miss = [m for m, (t, lo, hi, gname, u) in tg.items() if m in gated and not (lo <= info[m]["delay" if u == "ps" else "length"] <= hi)]
            # the rounds do not improve monotonically (gates and stubs change with the trunks):
            # remember the round closest to the targets and end on that one
            off = sum(abs(info[m]["delay" if u == "ps" else "length"] - t) / max(hi - t, 1e-9)
                      for m, (t, lo, hi, gname, u) in tg.items() if m in gated)
            # (a round with clearance or skew faults is worse than any round without)
            rep_ = _check(jc, job.output, skew_max=job.pair_skew_limit)
            faults = len(rep_.items.get("clearance", [])) + len(rep_.items.get("skew", [])) + len(rep_.items.get("unconnected", []))
            score = (faults, len(miss), off)
            log("pair round %d: %d faults, %d outside, offsets sum %.2f tolerances" % ((getattr(job, "stub_round", 0) + 1,) + score))
            prev = getattr(job, "best_round", None)
            best_copy = os.path.join(wd, "best_pairs.kicad_pcb")
            if prev is None or score < prev:
                shutil.copyfile(job.output, best_copy)
                prev = score
            last = getattr(job, "stub_round", 0) >= ROUNDS - 1
            if (miss or faults) and last:
                shutil.copyfile(best_copy, job.output)
                log("pair targets: ended on the best of %d rounds (%d faults, %d outside, offsets sum %.2f tolerances)" % ((ROUNDS,) + tuple(prev)))
            if (miss or faults) and not last:
                log("pairs outside their windows with stubs counted (%s): routing the trunks again" %
                    ", ".join(r.name for r in job.rnets if r.id in miss))
                job3 = Job(job.path, board_override=job.board_path, only=job.only)
                job3.output, job3.seed = job.output, job.seed        # command-line overrides carry over
                job3.stub_corr = corr
                job3.stub_round = getattr(job, "stub_round", 0) + 1
                job3.best_round = prev
                job3.detours = list(getattr(job, "detours", []))
                job3.seed_bump = getattr(job, "seed_bump", 0) + (1 if faults and not miss else 0)
                # a pair with a fault whose stubs had to cross at a gate: not that gate again
                for rid_, name_, at_ in crossed_gates:
                    if any(name_ in it_ for k_ in ("skew", "unconnected", "clearance") for it_ in rep_.items.get(k_, [])) \
                            and not any(b_[0] == rid_ and math.dist((b_[1], b_[2]), at_) < 0.3 for b_ in bad_gates):
                        bad_gates.append((rid_, at_[0], at_[1], name_, "stubs cross"))
                for rid_, x_, y_, name_, ref_ in bad_gates:
                    job3.detours.append((-rid_, x_, y_, 2.0 * job.classes[next(r.cls.name for r in job.rnets if r.id == rid_)].pitch))
                    log("  %s: gate at (%.2f, %.2f) not used again (%s)" % (name_, x_, y_, ref_ if " " in ref_ else "no route for a stub at " + ref_))
                if job3.stub_round >= 2:
                    # with the stubs counted the meanders still did not fit (or overshot): send the
                    # trunk around a disc in the most open part of its way, sized by what is missing
                    import math as _m
                    from shapely.geometry import Point as _P
                    from shapely.strtree import STRtree as _T
                    pads_ = [q.geom for q in job.board.pads]
                    tree = _T(pads_)
                    for r in job.rnets:
                        if r.id in gated and not info.get(r.id, {}).get("ok"):
                            # no route around its detour disc: the disc was too large for the place
                            for d in [d for d in job3.detours if d[0] == r.id]:
                                job3.detours.remove(d)
                                if d[3] * 0.6 >= 0.3:
                                    job3.detours.append((r.id, d[1], d[2], d[3] * 0.6))
                            continue
                        if r.id not in miss:
                            continue
                        t_, lo_, hi_, _, u_ = tg[r.id]
                        have = info[r.id]["delay" if u_ == "ps" else "length"]
                        per = (info[r.id]["delay"] / max(info[r.id]["length"], 1e-6)) if u_ == "ps" else 1.0
                        need = (t_ - have) / per                      # mm, signed
                        old = [d for d in job3.detours if d[0] == r.id]
                        if old:
                            d = old[-1]
                            job3.detours.remove(d)
                            rad = d[3] + 0.7 * need / 1.14
                            if rad >= 0.3:
                                job3.detours.append((r.id, d[1], d[2], rad))
                            continue
                        if need <= 0:
                            continue
                        pts = paths[r.id][1]
                        best = None
                        for k_ in range(len(pts)):
                            if pts[k_][0] < 0:
                                continue
                            x_, y_ = g.xy(pts[k_][1], pts[k_][2])
                            dist = pads_[tree.nearest(_P(x_, y_))].distance(_P(x_, y_))
                            if best is None or dist > best[0]:
                                best = (dist, x_, y_)
                        if best:
                            job3.detours.append((r.id, best[1], best[2], max(0.5, need / 1.14)))
                    for d in job3.detours:
                        if d[0] > 0:
                            log("  detour for object %d: disc of %.2f mm at (%.2f, %.2f)" % (d[0], d[3], d[1], d[2]))
                return route(job3, workdir=wd, log=log, keep=True)
        return summary
    summary = summarize(job, info)
    for line in summary["lines"]:
        log(line)
    if not keep and workdir is None:
        shutil.rmtree(wd, ignore_errors=True)
    return summary


ROUNDS = 12      # pair-target rounds (trunks routed again with stubs counted, detours sized)


def _same_pad(job2, q):
    """The pad of job2's board at the place of pad q (of another reading of the board)."""
    return next(p for p in job2.board.pads if p.net == q.net and p.ref == q.ref and p.number == q.number
                and abs(p.x - q.x) < 1e-6 and abs(p.y - q.y) < 1e-6)


def _stub_class(job2, rn):
    """The single-net class of a pair's stubs and taps: the pair's width, its gap as clearance."""
    import copy
    sc_name = rn.cls.name + "/stub"
    if sc_name not in job2.classes:
        base = job2.classes[rn.cls.name]
        sc = copy.copy(base)
        sc.name = sc_name
        sc.pair = False
        # P and N stubs of a pair meet at the pair gap; in neck-down zones the zone's rule
        sc.clearance = min(base.clearance, base.gap)
        # in a neck-down zone a stub is as narrow as the other single nets there
        def zw(z, w):
            ws = [o.zones[z][0] for o in job2.classes.values() if not o.pair and z in o.zones]
            return min([w] + ws)
        sc.zones = {z: (zw(z, w), min(c, sc.clearance)) for z, (w, c) in base.zones.items()}
        sc.gap = 0.0
        sc.pair_via_pitch = 0.0
        sc.layers = list(base.layers)
        job2.classes[sc_name] = sc
    return job2.classes[sc_name]


def _join_leads(b, tracks, vias):
    """A stub starts on its trunk's lead, a little before the lead's end: a few microns before
    it, where its first arc leaves the line, or a cell before it, turning off at an angle. The
    trunk's tip beyond that point would be a spur (KiCad: "track has unconnected end"). The
    trunk is ended where the stub leaves it; where the stub turns off at an angle, a small arc
    joins the two. Changes the board's kept tracks in place; returns the new tracks."""
    from .board import Track
    from .sexpr import get as _get
    cand = {}                                       # (id(node), key) -> (d, node, key, okey, P0, track, which end)
    for t in tracks:
        for wh, P0 in (("a", t.a), ("b", t.b)):
            for node in b.tree:
                if not (isinstance(node, list) and node and node[0] == "segment" and b.net_of(node) == t.net
                        and _get(node, "layer")[1] == t.layer):
                    continue
                for key, okey in (("start", "end"), ("end", "start")):
                    en, on = _get(node, key), _get(node, okey)
                    E, O = (float(en[1]), float(en[2])), (float(on[1]), float(on[2]))
                    d = math.dist(E, P0)
                    L_ = math.dist(E, O)
                    if not (1e-6 < d < 0.16) or d > L_ - 1e-6 or math.dist(O, P0) > L_:
                        continue
                    if abs((E[0] - O[0]) * (P0[1] - O[1]) - (E[1] - O[1]) * (P0[0] - O[0])) / max(L_, 1e-9) > 2e-4:
                        continue                               # not on this track's line
                    if any(tt is not t and tt.net == t.net and tt.layer == t.layer and min(math.dist(tt.a, E), math.dist(tt.b, E)) < 1e-4
                           and not (min(math.dist(tt.a, O), math.dist(tt.b, O)) < 1e-5 and tt.mid is None)
                           for tt in list(b.tracks) + tracks) \
                            or any(v_.net == t.net and math.dist((v_.x, v_.y), E) < 1e-4 for v_ in list(b.vias) + vias):
                        continue                               # something joins at that end: leave it
                    k = (id(node), key)
                    if k not in cand or d < cand[k][0]:        # the point nearest the end is where the stub's copper starts
                        cand[k] = (d, node, key, okey, P0, t, wh)
    out = list(tracks)
    for d, node, key, okey, P0, t, wh in cand.values():
        en, on = _get(node, key), _get(node, okey)
        E, O = (float(en[1]), float(en[2])), (float(on[1]), float(on[2]))
        u = ((E[0] - O[0]) / math.dist(E, O), (E[1] - O[1]) / math.dist(E, O))
        new_end = P0
        if t.mid is None and d > 0.02:
            # the stub turns off at an angle: trunk and stub each give a little, an arc joins them
            Q = t.b if wh == "a" else t.a
            lt = math.dist(P0, Q)
            w = ((Q[0] - P0[0]) / lt, (Q[1] - P0[1]) / lt)
            cosang = max(-1.0, min(1.0, u[0] * w[0] + u[1] * w[1]))
            th = math.acos(cosang)                              # turning angle
            if math.radians(3) < th <= math.radians(150):       # (a hairpin gets no arc: the trunk just ends where the stub turns back)
                tl = min(0.03, 0.45 * lt, 0.45 * math.dist(P0, O))
                A = (P0[0] - u[0] * tl, P0[1] - u[1] * tl)
                B = (P0[0] + w[0] * tl, P0[1] + w[1] * tl)
                r = tl / math.tan(th / 2)
                bis = (w[0] - u[0], w[1] - u[1])
                lb = math.hypot(*bis)
                m_ = r * (1 / math.cos(th / 2) - 1)
                M = (P0[0] + bis[0] / lb * m_, P0[1] + bis[1] / lb * m_)
                out.append(Track(t.net, t.layer, t.width, A, B, M))
                if wh == "a":
                    t.a = B
                else:
                    t.b = B
                new_end = A
        for tt in b.tracks:
            if tt.net == t.net and tt.layer == t.layer and tt.mid is None:
                if math.dist(tt.a, E) < 1e-5 and math.dist(tt.b, O) < 1e-5:
                    tt.a = new_end
                elif math.dist(tt.b, E) < 1e-5 and math.dist(tt.a, O) < 1e-5:
                    tt.b = new_end
        en[1], en[2] = round(new_end[0], 6), round(new_end[1], 6)
    return out


def _end_gated(gates, rn, e):
    return any(g[0].id == rn.id and g[1] == e for g in gates)


def stub_job(job, gates, log=print, tapped=(), failed=None):
    """The second phase of trunk + stubs: the same job on the board with the trunks, where every
    pair with gates is replaced by single-net stub objects from its balls to the gates, and every
    pair with taps at a coupled end by single-net objects from its pads there to the taps."""
    import copy
    from .job import Job, RNet
    job2 = Job(job.path, board_override=job.output, only=job.only)
    job2.seed = job.seed + 7 * getattr(job, "seed_bump", 0)       # (see route(): another order after a round with faults only)
    job2.output = job.output
    job2.stub_phase = True
    job2.tune_mode = "plain"
    job2.tune_passes = 0
    gated = {rn.id for rn, *_ in gates}
    names = {r.name for r in job.rnets if r.id in gated} | {r.name for r in tapped}
    keep = [r for r in job2.rnets if r.name not in names]
    if not job2.clear_existing and failed is not None:
        # existing copper stays: what the first phase routed is on the board already; route
        # only the stubs, the taps and what the first phase could not route
        keep = [r for r in keep if r.name in failed]
    nid = max(r.id for r in job2.rnets) + 1
    owner = {}
    for rn, e, layer, pts, out, balls, klead, _at in gates:
        sc = _stub_class(job2, rn)
        for net in pts:
            # a stub may also run on its ball's layer, where the trunk may not
            for ly in balls[net].layers:
                if ly in job2.layers and job2.layers.index(ly) not in sc.layers:
                    sc.layers = sorted(sc.layers + [job2.layers.index(ly)])
        if rn.taps and e < len(rn.taps) and rn.taps[e]:
            # stubs with taps join several pads of one net (USB-C's two D+ pins): they may cross the
            # other stub, so they may use every layer of the job
            sc.layers = sorted(set(sc.layers) | set(range(len(job2.layers))))
        for net, pt in pts.items():
            pad = next(p for p in job2.board.pads if p.net == net and p.ref == balls[net].ref
                       and abs(p.x - balls[net].x) < 1e-6 and abs(p.y - balls[net].y) < 1e-6)
            # the pair's other pads at this end (terminations, duplicate pins) hang off the stub
            taps = [q for t in ((rn.taps or [])[e] if rn.taps and e < len(rn.taps) else []) if t.net == net
                    for q in job2.board.pads if q.net == net and q.ref == t.ref and q.number == t.number
                    and abs(q.x - t.x) < 1e-6 and abs(q.y - t.y) < 1e-6]
            r = RNet(nid, "%s@%s" % (net, pad.ref), sc, (net,), [pad] + taps)
            r.gate = (layer, pt[0], pt[1], out, klead)
            r.own_id = owner.setdefault(net, nid)
            keep.append(r)
            job2.keep_nets.add(net)
            nid += 1
    for rn in tapped:
        sc = _stub_class(job2, rn)
        for e, tp in enumerate(rn.taps):
            if not tp or _end_gated(gates, rn, e):
                continue
            sc.layers = sorted(set(sc.layers) | set(range(len(job2.layers))))
            for k, net in enumerate(rn.nets):
                ts = [t for t in tp if t.net == net]
                if not ts:
                    continue
                pads2 = [_same_pad(job2, q) for q in [rn.pads[e][k]] + ts]
                r = RNet(nid, "%s@%s" % (net, pads2[0].ref), sc, (net,), pads2)
                r.own_id = owner.setdefault(net, nid)
                keep.append(r)
                job2.keep_nets.add(net)
                nid += 1
    job2.rnets = keep
    job2.by_name = {r.name: r for r in keep}
    ids = {r.id for r in keep}
    groups = []
    for gr in job2.groups:
        gr.members = [m for m in gr.members if m in ids]
        if gr.ref not in ids:
            gr.ref = -1
        if gr.members:
            groups.append(gr)
    job2.groups = groups
    log("trunks placed; routing %d pair stubs with the single nets" % (nid - max(r.id for r in job.rnets) - 1))
    return job2


def summarize(job, info):
    lines = []
    unrouted = [r.name for r in job.rnets if not info.get(r.id, {}).get("ok")]
    tg = group_targets(job, info)
    bad = []
    for r in job.rnets:
        if r.id in tg and info[r.id].get("ok"):
            tgt, lo, hi, gname, unit = tg[r.id]
            L = info[r.id]["delay" if unit == "ps" else "length"]
            if not (lo - 1e-6 <= L <= hi + 1e-6):
                bad.append((r.name, gname, L, lo, hi))
    skews = []
    for r in job.rnets:
        if r.is_pair and info.get(r.id, {}).get("ok"):
            l = info[r.id]["lengths"]
            skews.append((r.name, abs(l[r.nets[0]] - l[r.nets[1]])))
    lines.append("routed %d of %d objects" % (len(job.rnets) - len(unrouted), len(job.rnets)))
    if unrouted:
        lines.append("unrouted: " + ", ".join(unrouted))
    for gr in job.groups:
        mem = [m for m in gr.members if info.get(m, {}).get("ok")]
        if mem:
            ls = [info[m][metric(gr)] for m in mem]
            lines.append("group %s: %d members, %.2f .. %.2f %s (tolerance +/-%.2f)" % (gr.name, len(mem), min(ls), max(ls), gr.unit, gr.tolerance))
    for b_ in bad:
        lines.append("  out of window: %s in %s: %.2f, window %.2f .. %.2f" % b_)
    if skews:
        lines.append("pair P/N skew: max %.3f mm" % max(s for _, s in skews))
    return dict(unrouted=unrouted, out_of_window=bad, skews=skews, lines=lines, info=info)
