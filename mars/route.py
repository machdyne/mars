"""The routing pipeline: prepare, route, emit with fillets, tune lengths, write the board."""

import math
import os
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
    t = time.time()
    p = subprocess.run([core_binary(), cmd, wd] + list(extra), capture_output=True, text=True)
    for line in p.stderr.splitlines():
        log("  " + line)
    if p.returncode != 0:
        raise RuntimeError("marscore %s failed (exit %d)" % (cmd, p.returncode))
    log("  marscore %s: %.1f s" % (cmd, time.time() - t))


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
    for line in open(fn):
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


def route(job, workdir=None, log=print, keep=False):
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
    if inline:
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
    run_core("route", wd, ["-i", str(job.iterations), "-s", str(job.seed)] + rec +
             (["-soft", str(job.soft_cells)] if inline else []) + (["-nomeander"] if straighten else []) + (["-lclean", str(job.length_clean)] if job.length_clean else []), log)
    em = Emitter(job, g, log)
    paths = read_paths(os.path.join(wd, "paths.txt"))
    tracks, vias, info = em.emit_all(paths)
    # split pair ends the emitter could not fan out: withdraw that arrival and route those pairs again
    for k in range(4):
        if not em.fan_failures:
            break
        log("split ends to route again (no fan, or too much skew): %s" % ", ".join(n for n, _ in em.fan_failures))
        withdraw_arrivals(wd, g, em.fan_failures)
        run_core("route", wd, ["-r", "-i", str(job.reroute_iterations), "-s", str(job.seed + 100 + k)], log)
        em = Emitter(job, g, log)
        paths = read_paths(os.path.join(wd, "paths.txt"))
        tracks, vias, info = em.emit_all(paths)
    # pairs whose finished copper breaks a rule the centreline model cannot see (a turn too tight
    # for the offset tracks, a track too close to fixed copper beside a via): route them again,
    # keeping out of that spot
    for k in range(6):
        if not em.pair_defects:
            break
        log("pairs to route again: %s" % ", ".join("%s (%s at %.2f, %.2f)" % (n_, w_, x_, y_) for _, n_, x_, y_, w_ in em.pair_defects))
        with open(os.path.join(wd, "avoid.txt"), "a") as f:
            for rid, _, x_, y_, _ in em.pair_defects:
                i_, j_ = g.ij(x_, y_)
                f.write("%d %d %d %d\n" % (rid, i_, j_, int(round(0.8 / g.res))))
        with open(os.path.join(wd, "redo.txt"), "w") as f:
            f.write("\n".join(str(rid) for rid in sorted({d[0] for d in em.pair_defects})) + "\n")
        run_core("route", wd, ["-r", "-i", str(job.reroute_iterations), "-s", str(job.seed + 200 + k)], log)
        os.remove(os.path.join(wd, "redo.txt"))
        em = Emitter(job, g, log)
        paths = read_paths(os.path.join(wd, "paths.txt"))
        tracks, vias, info = em.emit_all(paths)
    si = add_delays(job, info, tracks, vias)
    if inline:
        # lengths were planned inside the negotiation on the grid; correct for fillets, stubs and pin
        # delays measured on the emitted copper, and let the core settle the remainder
        for p in range(job.tune_passes):
            if not _write_corr(job, wd, info):
                break
            log("inline length pass %d" % (p + 1))
            run_core("route", wd, ["-r", "-i", str(job.reroute_iterations), "-s", str(job.seed + p + 1),
                                   "-soft", str(job.soft_cells)] + (["-nomeander"] if straighten else []) + (["-lclean", str(job.length_clean)] if job.length_clean else []), log)
            em = Emitter(job, g, log)
            paths = read_paths(os.path.join(wd, "paths.txt"))
            tracks, vias, info = em.emit_all(paths)
            add_delays(job, info, tracks, vias, si)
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
        kept_new = []
        for t in tracks:
            cu = old_cu.get((t.net, t.layer))
            if cu is None or not t.geom().intersects(cu):
                kept_new.append(t)
                continue
            if not cu.contains(t.geom()):
                kept_new.append(t)
        tracks = kept_new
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
    if em.gates and not getattr(job, "stub_phase", False):
        # pairs routed as trunks: now their P and N stubs, as single nets, together with all
        # other single nets (the trunks stay as they are)
        job2 = stub_job(job, em.gates, log)
        wd2 = os.path.join(wd, "stubs")
        summary = route(job2, workdir=wd2, log=log, keep=True)
        # the stubs of a pair are rarely the same length: even P and N out on the trunk
        from .boardtune import deskew_board
        from .job import Job
        deskew_board(Job(job.path, board_override=job.output, only=job.only), job.output, job.output,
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
                if job3.stub_round >= 2:
                    # with the stubs counted the meanders still did not fit (or overshot): send the
                    # trunk around a disc in the most open part of its way, sized by what is missing
                    import math as _m
                    from shapely.geometry import Point as _P
                    from shapely.strtree import STRtree as _T
                    pads_ = [q.geom for q in job.board.pads]
                    tree = _T(pads_)
                    for r in job.rnets:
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


def stub_job(job, gates, log=print):
    """The second phase of trunk + stubs: the same job on the board with the trunks, where every
    pair with gates is replaced by single-net stub objects from its balls to the gates."""
    import copy
    from .job import Job, RNet
    job2 = Job(job.path, board_override=job.output, only=job.only)
    job2.seed = job.seed
    job2.output = job.output
    job2.stub_phase = True
    job2.tune_mode = "plain"
    job2.tune_passes = 0
    gated = {rn.id for rn, *_ in gates}
    names = {r.name for r in job.rnets if r.id in gated}
    keep = [r for r in job2.rnets if r.name not in names]
    nid = max(r.id for r in job2.rnets) + 1
    owner = {}
    for rn, e, layer, pts, out, balls in gates:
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
            job2.classes[sc_name] = sc
        sc = job2.classes[sc_name]
        for net in pts:
            # a stub may also run on its ball's layer, where the trunk may not
            for ly in balls[net].layers:
                if ly in job2.layers and job2.layers.index(ly) not in sc.layers:
                    sc.layers = sorted(sc.layers + [job2.layers.index(ly)])
        for net, pt in pts.items():
            pad = next(p for p in job2.board.pads if p.net == net and p.ref == balls[net].ref
                       and abs(p.x - balls[net].x) < 1e-6 and abs(p.y - balls[net].y) < 1e-6)
            r = RNet(nid, "%s@%s" % (net, pad.ref), sc, (net,), [pad])
            r.gate = (layer, pt[0], pt[1], out)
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
